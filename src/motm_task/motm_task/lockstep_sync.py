"""lockstep_sync: couples the Gazebo simulation to a controller (Simulink or a Python dummy) through the v1 interface.

lockstep=true (default):  Gazebo starts PAUSED. After a warm-up (the node itself steps the sim at real-time pace until the
  controllers are active), every control period the node
      publishes state k -> waits for cmd k -> applies it (/cmd_vel, arm velocity commands) -> steps Gazebo exactly
      `control_period` (default 0.02 s = 20 physics steps) -> waits until joint_states, odom and the ground-truth poses
      carry the new sim time -> publishes state k+1.
lockstep=false (free running): Gazebo runs normally; the state is published at `state_rate_hz` (50 Hz) on sim time and
  commands are forwarded as they arrive.

Everything the controller sees is defined in config/interface_layout.yaml (docs/interface.md). Clamps (URDF joint velocity
limits, base limits) are applied on the ROS side and every clamp event is counted and logged -- they are a metric.
"""
import json
import math
import threading
import time
from collections import deque

import numpy as np
import rclpy
import rclpy.duration
from controller_manager_msgs.srv import ConfigureController, ListControllers, LoadController, SwitchController
from rcl_interfaces.msg import Parameter as ParamMsg, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rcl_interfaces.msg import ParameterDescriptor
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from motm_task import interface as I
from motm_task.perception import Perception, T_from_xyz_yaw, wrap, yaw_of

ARM = [f'tm_joint_{i}' for i in range(1, 7)]
WANT_ACTIVE = {'joint_state_broadcaster', 'diff_drive_controller', 'arm_velocity_controller', 'gripper_controller'}


def quat_T(msg_pose):
    p, q = msg_pose.position, msg_pose.orientation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = (p.x, p.y, p.z)
    return T


def stamp_ns(h):
    return h.stamp.sec * 1_000_000_000 + h.stamp.nanosec


class LockstepSync(Node):
    def __init__(self):
        super().__init__('lockstep_sync')
        d = self.declare_parameter
        d('lockstep', True)
        d('world_name', 'motm_task')
        d('control_period', 0.02)            # s
        d('physics_step', 0.001)             # s (must match the world's max_step_size)
        d('state_rate_hz', 50.0)             # free-running mode only
        d('settle_time', 2.0)                # s of sim time stepped after the controllers were activated, before k = 0
        d('bringup_controllers', True)       # lockstep_sync loads/activates the controllers itself (deterministic: sim paused)
        d('connect_timeout', 600.0)          # wall s to wait for a controller to subscribe to the state topic
        d('trace_stamps', False)             # debug: record per-step data-stamp offsets in the stats
        d('wait_timeout', 30.0)              # wall s to wait for a matching command / fresh data before aborting the episode
        d('max_steps', 0)                    # 0 = unlimited; otherwise stop stepping after this many control steps (tests)
        d('cmd_delay_steps', 0)              # test T4: the command applied at step k is the one computed for step k - d
        d('perception_delay_steps', 0)       # test T4: extra whole control steps of delay on the object/target measurement
        d('perception_rate_hz', 30.0)
        d('perception_noise_pos_std', 0.0)
        d('perception_noise_yaw_std', 0.0)
        d('perception_delay_s', 0.0)
        d('perception_seed', 0)
        d('expect_task_status', False)       # a task manager is running: wait for /task/status of step k before stepping, IDLE defaults at k=0
        d('publish_task_input', False)       # publish /motm/task_input (state + ground truth + gripper result) for the referee nodes
        d('expect_gripper_ack', False)       # a stepped grasp manager runs: wait for /gripper/step_ack of step k, apply its finger command
        d('controller_lost_s', 10.0)         # mid-episode: no command for this long (wall s) -> abort with 'controller lost' (the FIRST command may take connect_timeout)
        d('stop_after_end_steps', 0)         # >0: after the state carries DONE/FAIL, step this many more times, then stop (sim stays paused)
        d('default_vF', 0.3)                 # used until a task manager publishes /task/status
        d('joint_vel_limits', [3.665, 3.665, 3.665, 3.927, 3.927, 7.854])   # rad/s, TM5S URDF limits (210/210/210/225/225/450 deg/s)
        d('wheel_radius', 0.0975)            # m (platform_params.yaml ld_wheel_radius; set by the launch file)
        d('wheel_separation', 0.40)          # m (platform_params.yaml ld_wheel_separation)
        d('base_v_max', 0.9)                 # m/s, LD-90x
        d('base_omega_max', 1.5)             # rad/s, TODO placeholder (not from the manual)
        d('cmd_delivery_wall_s', 0.005)      # wall pause after publishing the commands, before stepping (message delivery)
        d('fresh_tolerance_s', 0.0115)       # joint_states may lag the sim time by up to one 100 Hz controller update (+-1 ms jitter)
        d('controller_update_rate_hz', 100.0)  # controller_manager update_rate (controllers.yaml)
        d('republish_s', 2.0)                # re-send the current state if no command arrived for this long (wall)
        d('sentinel_wait_s', 2.0)            # wall s to wait for the ground-truth pose stamped exactly at the new sim time
        d('settle_wall_s', 0.004)            # wall pause after the sentinel poses arrived (late joint_states/odom delivery)
        g = lambda n: self.get_parameter(n).value
        self.lockstep = bool(g('lockstep'))
        self.world = g('world_name')
        self.period = float(g('control_period'))
        self.n_sub = int(round(self.period / float(g('physics_step'))))
        self.settle_time = float(g('settle_time'))
        self.bringup = bool(g('bringup_controllers'))
        self.timeout = float(g('wait_timeout'))
        self.connect_timeout = float(g('connect_timeout'))
        self.trace = bool(g('trace_stamps'))
        self.max_steps = int(g('max_steps'))
        self.cmd_delay = int(g('cmd_delay_steps'))
        self.perc_delay_steps = int(g('perception_delay_steps'))
        self.default_vF = float(g('default_vF'))
        self.expect_status = bool(g('expect_task_status'))
        self.stop_after_end = int(g('stop_after_end_steps'))
        self.lost_s = float(g('controller_lost_s'))
        self._prog_wall, self._prog_k = time.monotonic(), 0
        self._end_k = None
        self.pub_ti = bool(g('publish_task_input'))
        self.expect_ack = bool(g('expect_gripper_ack'))
        self.ack_k, self.ack = -1, None
        self.gripper_event, self.gripper_err = 0.0, 0.0
        self._extras = None
        self.status_k = -1
        self.announced = False
        self.qd_lim = np.array(g('joint_vel_limits'), float)
        self.v_max, self.w_max = float(g('base_v_max')), float(g('base_omega_max'))
        self.wr, self.ws = float(g('wheel_radius')), float(g('wheel_separation'))
        self.deliver = float(g('cmd_delivery_wall_s'))
        self.settle = float(g('settle_wall_s'))
        self.sentinel_wait = float(g('sentinel_wait_s'))
        self.repub = float(g('republish_s'))
        self.n_upd = int(round(self.period * float(g('controller_update_rate_hz'))))
        self.fresh_ns = int(float(g('fresh_tolerance_s')) * 1e9)
        pk = dict(noise_pos_std=g('perception_noise_pos_std'), noise_yaw_std=g('perception_noise_yaw_std'),
                  rate_hz=g('perception_rate_hz'), delay_s=g('perception_delay_s'))
        seed = int(g('perception_seed'))
        self.perc_obj = Perception(seed=seed, delay_steps=self.perc_delay_steps, **pk)
        self.perc_tgt = Perception(seed=seed + 1, delay_steps=self.perc_delay_steps, **pk)
        self.perc_q = {'obj': deque(), 'tgt': deque()}
        self._last_tgt = None

        self.cond = threading.Condition()
        self.js = self.odom = self.base = self.obj = self.tcp = None
        self.js_ns = self.odom_ns = self.base_ns = self.obj_ns = self.tcp_ns = -1
        self.clock_ns = -1
        self.status = None
        self.hist = {n: deque(maxlen=12) for n in ('js', 'odom', 'base', 'obj', 'tcp')}   # (stamp_ns, payload) per topic
        self.cmd_q = deque()
        self._wall_t = []
        self.stats = {'steps': 0, 'aborted': False, 'reason': '', 'stale_cmds': 0, 'bad_cmds': 0, 'clamps_total': 0,
                      'clamps': {}, 'sentinel_lost': 0, 'state_republished': 0, 'wall_step_ms_mean': 0.0, 'wall_step_ms_max': 0.0, 'last_state': None, 'last_truth': None,
                      'T0_sim_s': None}
        self.state_pub = self.create_publisher(Float64MultiArray, I.LAYOUT['state_topic'], 10)
        self.cmd_vel_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.arm_pub = self.create_publisher(Float64MultiArray, '/arm_velocity_controller/commands', 10)
        self.stats_pub = self.create_publisher(String, '/lockstep/stats', 10)
        self.status_pub = self.create_publisher(String, '/lockstep/status', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.ti_pub = self.create_publisher(Float64MultiArray, I.LAYOUT['task_input_topic'], 10)
        self.finger_pub = self.create_publisher(Float64MultiArray, '/gripper_controller/commands', 10)
        self.create_subscription(Float64MultiArray, '/gripper/step_ack', self._on_ack, 10)
        self.create_subscription(Clock, '/clock', self._on_clock, 10)
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(PoseStamped, '/base_pose', self._on_base, 10)
        self.create_subscription(PoseStamped, '/object_pose', self._on_obj, 10)
        self.create_subscription(PoseStamped, '/tcp_pose', self._on_tcp, 10)
        self.create_subscription(Float64MultiArray, '/task/status', self._on_status, 10)
        self.create_subscription(Float64MultiArray, I.LAYOUT['cmd_topic'], self._on_cmd, 10)
        self.list_cli = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.load_cli = self.create_client(LoadController, '/controller_manager/load_controller')
        self.conf_cli = self.create_client(ConfigureController, '/controller_manager/configure_controller')
        self.switch_cli = self.create_client(SwitchController, '/controller_manager/switch_controller')
        self.cmparam_cli = self.create_client(SetParameters, '/controller_manager/set_parameters')
        self.gz = None
        self.t0_ns = None
        self.k = 0
        self._stop = False
        self.get_logger().info(f'lockstep_sync: mode={"LOCKSTEP" if self.lockstep else "free-running"} period={self.period}s '
                               f'({self.n_sub} physics steps) world={self.world}')
        if self.lockstep:
            self._set_status('starting')
            self.thread = threading.Thread(target=self._lockstep_main, daemon=True)
            self.thread.start()
        else:
            self.k_free = 0
            self.create_timer(1.0 / float(g('state_rate_hz')), self._free_tick)

    # ---- subscriptions (notify the waiting loop) ------------------------------------------------------------------
    def _on_clock(self, m):
        with self.cond:
            self.clock_ns = m.clock.sec * 1_000_000_000 + m.clock.nanosec
            self.cond.notify_all()

    def _on_js(self, m):
        with self.cond:
            self.js, self.js_ns = dict(zip(m.name, zip(m.position, m.velocity))), stamp_ns(m.header)
            self.hist['js'].append((self.js_ns, self.js))
            self.cond.notify_all()

    def _on_odom(self, m):
        with self.cond:
            self.odom, self.odom_ns = m, stamp_ns(m.header)
            self.hist['odom'].append((self.odom_ns, m))
            self.cond.notify_all()

    def _on_base(self, m):
        with self.cond:
            self.base, self.base_ns = m, stamp_ns(m.header)
            self.hist['base'].append((self.base_ns, m))
            self.cond.notify_all()

    def _on_obj(self, m):
        with self.cond:
            self.obj, self.obj_ns = m, stamp_ns(m.header)
            self.hist['obj'].append((self.obj_ns, m))
            self.cond.notify_all()

    def _on_tcp(self, m):
        with self.cond:
            self.tcp, self.tcp_ns = m, stamp_ns(m.header)
            self.hist['tcp'].append((self.tcp_ns, m))
            self.cond.notify_all()

    def _on_status(self, m):
        # /task/status = [k, phase, target_x, target_y, target_z, target_yaw (WORLD frame), vF, gripper_state]; computed from state k,
        # used in state k+1 (one control step of latency, deterministic)
        with self.cond:
            self.status_k = int(m.data[0])
            self.status = list(m.data[1:])
            self.cond.notify_all()

    def _on_ack(self, m):
        # /gripper/step_ack = [k, finger_left, finger_right (NaN = no command), gripper_event, err_mm]
        with self.cond:
            self.ack_k, self.ack = int(m.data[0]), list(m.data[1:])
            self.cond.notify_all()

    def _on_cmd(self, m):
        if not self.lockstep:
            self._apply_free(list(m.data))
            return
        with self.cond:
            self.cmd_q.append(list(m.data))
            self.cond.notify_all()

    # ---- gz world control -------------------------------------------------------------------------------------------
    def _world_control(self, **fields):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.world_control_pb2 import WorldControl
        from gz.transport13 import Node as GzNode
        if self.gz is None:
            self.gz = GzNode()
        req = WorldControl()
        for k, v in fields.items():
            setattr(req, k, v)
        ok, rep = self.gz.request(f'/world/{self.world}/control', req, WorldControl, Boolean, 5000)
        if not (ok and rep.data):
            raise RuntimeError(f'world control {fields} failed')

    def _step(self, n):
        self._world_control(pause=True, multi_step=n)

    def _wait(self, pred, timeout, what):
        end = time.monotonic() + timeout
        with self.cond:
            while not pred():
                left = end - time.monotonic()
                if left <= 0:
                    raise TimeoutError(what)
                self.cond.wait(min(left, 0.5))

    # ---- state construction ------------------------------------------------------------------------------------------
    def _controllers_active(self):
        if not self.list_cli.service_is_ready():
            return False
        fut = self.list_cli.call_async(ListControllers.Request())
        end = time.monotonic() + 3.0
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.01)
        if not fut.done():
            return False
        act = {c.name for c in fut.result().controller if c.state == 'active'}
        return WANT_ACTIVE <= act

    def _select(self, name, t_ns):
        """Latest message of the topic whose stamp is <= t_ns (independent of the arrival order/timing)."""
        best = None
        for st, payload in self.hist[name]:
            if st <= t_ns and (best is None or st > best[0]):
                best = (st, payload)
        return best

    def _snapshot_truth(self):
        with self.cond:
            self.stats['last_truth'] = {n: [repr(x) for x in (m.pose.position.x, m.pose.position.y, m.pose.position.z,
                                                              m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z,
                                                              m.pose.orientation.w)]
                                        for n, m in ((n, self._select(n, self.clock_ns)[1]) for n in ('base', 'obj', 'tcp'))}

    def _build_state(self, k, t_sim_ns):
        t_ep = (t_sim_ns - self.t0_ns) * 1e-9
        with self.cond:
            sel = {n: self._select(n, t_sim_ns) for n in ('js', 'odom', 'base', 'obj')}
            status = self.status
        js, odom, base, obj = (sel[n][1] for n in ('js', 'odom', 'base', 'obj'))
        o = odom.pose.pose
        T_ob = quat_T(o)
        yaw = yaw_of(T_ob)
        T_wb = quat_T(base.pose)
        T_wo = quat_T(obj.pose)
        obj_w = (T_wo[0, 3], T_wo[1, 3], T_wo[2, 3], yaw_of(T_wo))
        if status is not None:
            st = status
        elif self.expect_status:
            st = [0.0, obj_w[0], obj_w[1], obj_w[2], obj_w[3], 0.0, 0.0]       # IDLE: not moving yet
        else:
            st = [0.0, obj_w[0], obj_w[1], obj_w[2], obj_w[3], self.default_vF, 0.0]
        tgt_w = (st[1], st[2], st[3], st[4])
        p_obj = self.perc_obj.update(t_ep, T_ob, T_wb, obj_w)
        # the target is commanded by the task, not sensed: when it jumps (e.g. object -> drop pose) take a fresh sample immediately
        if self._last_tgt is not None and math.dist(self._last_tgt[:3], tgt_w[:3]) > 0.05:
            self.perc_tgt.resample_now()
        self._last_tgt = tgt_w
        p_tgt = self.perc_tgt.update(t_ep, T_ob, T_wb, tgt_w)
        z4 = (0.0, 0.0, 0.0, 0.0)
        p_obj = p_obj if p_obj is not None else z4
        p_tgt = p_tgt if p_tgt is not None else z4
        # measured twist from the wheel joint velocities (the odom twist is divided by the controller manager's jittery update
        # period, which makes it differ between otherwise identical runs; the wheel velocities are deterministic)
        wl, wrr = js['left_wheel_joint'][1], js['right_wheel_joint'][1]
        vals = dict(k=k, t=t_ep, base_x=o.position.x, base_y=o.position.y, base_theta=wrap(yaw),
                    base_v=0.5 * self.wr * (wl + wrr), base_omega=self.wr / self.ws * (wrr - wl),
                    obj_x=p_obj[0], obj_y=p_obj[1], obj_z=p_obj[2], obj_yaw=p_obj[3], phase=st[0],
                    target_x=p_tgt[0], target_y=p_tgt[1], target_z=p_tgt[2], target_yaw=p_tgt[3], vF=st[5], gripper_state=st[6])
        for i, n in enumerate(ARM, 1):
            vals[f'q{i}'], vals[f'qd{i}'] = js[n]
        tcp = self._select('tcp', t_sim_ns)[1].pose.position
        self._extras = [T_wb[0, 3], T_wb[1, 3], yaw_of(T_wb), obj_w[0], obj_w[1], obj_w[2], obj_w[3], tcp.x, tcp.y, tcp.z,
                        self.gripper_event, self.gripper_err]
        return I.pack_state(**vals)

    def _publish_state(self, s):
        self.state_pub.publish(Float64MultiArray(data=s))
        if self.pub_ti and self._extras is not None:
            self.ti_pub.publish(Float64MultiArray(data=[float(x) for x in list(s) + self._extras]))

    # ---- command application -------------------------------------------------------------------------------------------
    def _clamp(self, cmd):
        """cmd: dict from unpack_cmd. Returns clamped (v, omega, qd[6]); counts + logs every clamp."""
        ev = []
        v, w = cmd['v'], cmd['omega']
        qd = np.array([cmd[f'qd{i}'] for i in range(1, 7)], float)
        if abs(v) > self.v_max:
            ev.append(('v', v, math.copysign(self.v_max, v)))
            v = math.copysign(self.v_max, v)
        if abs(w) > self.w_max:
            ev.append(('omega', w, math.copysign(self.w_max, w)))
            w = math.copysign(self.w_max, w)
        for i in range(6):
            if abs(qd[i]) > self.qd_lim[i]:
                ev.append((f'qd{i + 1}', qd[i], math.copysign(self.qd_lim[i], qd[i])))
                qd[i] = math.copysign(self.qd_lim[i], qd[i])
        for name, a, b in ev:
            self.stats['clamps_total'] += 1
            self.stats['clamps'][name] = self.stats['clamps'].get(name, 0) + 1
            self.get_logger().warn(f'CLAMP k={self.k}: {name} {a:.4f} -> {b:.4f}')
        return v, w, qd

    def _publish_cmds(self, v, w, qd, stamp):
        m = TwistStamped()
        m.header.stamp = stamp
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.cmd_vel_pub.publish(m)
        a = Float64MultiArray()
        a.data = [float(x) for x in qd]
        self.arm_pub.publish(a)

    def _apply_free(self, data):
        try:
            c = I.unpack_cmd(data)
        except ValueError:
            self.stats['bad_cmds'] += 1
            return
        if int(c['version']) != I.VERSION:
            self.stats['bad_cmds'] += 1
            return
        v, w, qd = self._clamp(c)
        self._publish_cmds(v, w, qd, self.get_clock().now().to_msg())

    def _free_tick(self):
        if None in (self.js, self.odom, self.base, self.obj):
            return
        if self.t0_ns is None:
            self.t0_ns = self.get_clock().now().nanoseconds
        s = self._build_state(self.k_free, self.get_clock().now().nanoseconds)
        self._publish_state(s)
        self._wall_t = []
        self._announce_end(s, self.k_free)
        self.k_free += 1
        self.k = self.k_free

    # ---- lockstep main loop ------------------------------------------------------------------------------------------
    def _count(self, name, lo_ns, hi_ns):
        return sum(1 for st, _ in self.hist[name] if lo_ns < st <= hi_ns)

    def _fresh(self, t_ns, t_prev_ns=None, relaxed=False):
        """True when the data of the step that ended at sim time t_ns is complete:
        - the ground-truth poses stamped exactly t_ns (published last, through the bridge and the relay) arrived;
        - joint_states and odom delivered ALL controller updates of the step (the CM runs at controller_update_rate_hz, i.e.
          exactly period*rate updates per step, stamped at +10/+20 ms +-1 ms jitter), so that 'latest stamp <= t_ns' is the
          same message every run, independent of arrival timing."""
        if min(self.base_ns, self.obj_ns, self.tcp_ns) < t_ns - (self.fresh_ns if relaxed else 0):
            return False
        n = self.n_upd if t_prev_ns is not None else 1
        lo = t_prev_ns if t_prev_ns is not None else t_ns - self.fresh_ns
        return self._count('js', lo, t_ns) >= n and self._count('odom', lo, t_ns) >= n

    def _step_and_wait(self, n):
        prev = self.clock_ns
        target = self.clock_ns + n * int(round(self.period / self.n_sub * 1e9))
        self._step(n)
        self._wait(lambda: self.clock_ns >= target, self.timeout, f'/clock did not reach {target * 1e-9:.3f}')
        try:
            self._wait(lambda: self._fresh(target, prev), self.sentinel_wait, 'sentinel')
        except TimeoutError:
            # a ground-truth pose message was lost (gz transport is lossy under load): accept the previous one, loudly. The
            # selection is then no longer guaranteed deterministic for this step -> counted as a metric.
            self.stats['sentinel_lost'] = self.stats.get('sentinel_lost', 0) + 1
            self.get_logger().warn(f'k={self.k}: ground-truth pose stamped {target * 1e-9:.3f} s not received within '
                                   f'{self.sentinel_wait} s; using the previous pose (sentinel_lost={self.stats["sentinel_lost"]})')
            try:
                self._wait(lambda: self._fresh(target, prev, relaxed=True), self.timeout, 'data')
            except TimeoutError:
                d = lambda ns: round((target - ns) * 1e-6, 2)
                raise TimeoutError('joint_states/odom/ground-truth poses not updated to the new sim time: ms behind the target: '
                                   f'js {d(self.js_ns)} odom {d(self.odom_ns)} base {d(self.base_ns)} obj {d(self.obj_ns)} tcp {d(self.tcp_ns)}; '
                                   f'updates in the step: js {self._count("js", prev, target)} odom {self._count("odom", prev, target)} '
                                   f'(expected {self.n_upd}); clock {(target - self.clock_ns) * 1e-6:.2f} ms behind')
        time.sleep(self.settle)
        return target

    def _announce_end(self, s, k):
        """When the state carries phase DONE/FAIL, publish the counters once so that the task manager can put them in /task/result."""
        if not self.announced and int(s[I.S['phase']]) in (I.PHASE['DONE'], I.PHASE['FAIL']):
            self.announced = True
            names = {v: n for n, v in I.PHASE.items()}
            self.get_logger().info(f'=== EPISODE ENDED: {names[int(s[I.S["phase"]])]} at t={s[I.S["t"]]:.2f} s (k={k}) ===')
            self.stats['episode_end'] = True
            self.stats['end_k'] = k
            self.stats['steps'] = k
            if self.stats['wall_step_ms_mean'] == 0.0 and self._wall_t:
                self.stats['wall_step_ms_mean'] = float(np.mean(self._wall_t))
                self.stats['wall_step_ms_max'] = float(np.max(self._wall_t))
            self._publish_stats()

    def _set_status(self, state, reason=''):
        """/lockstep/status (transient local): starting | waiting (state 0 sent, no controller yet) | running | finished | aborted."""
        self.status_pub.publish(String(data=json.dumps({'state': state, 'k': self.k, 'reason': reason})))

    def _progress(self, s, k):
        """A compact status line about once per second of wall time."""
        now = time.monotonic()
        if now - self._prog_wall >= 1.0:
            ms = (now - self._prog_wall) * 1e3 / max(1, k - self._prog_k)
            names = {v: n for n, v in I.PHASE.items()}
            self.get_logger().info(f'[progress] k={k:4d}  t={s[I.S["t"]]:6.2f} s  phase={names.get(int(s[I.S["phase"]]), "?"):8s}  {ms:5.1f} ms/step wall')
            self._prog_wall, self._prog_k = now, k
            self.k = k
            if k > 0:                       # k=0 is still 'waiting': no command has been received yet
                self._set_status('running')

    def _publish_stats(self):
        self.stats_pub.publish(String(data=json.dumps(self.stats)))

    def _lockstep_main(self):
        try:
            self._warmup()
            self._episode()
        except Exception as e:       # TimeoutError and everything else abort the episode, loudly
            if isinstance(e, TimeoutError) and self.announced:      # the task ended and the controller disconnected: normal end of the episode
                self.get_logger().info('task ended and the controller disconnected: lockstep stopped, sim left paused. For a new episode: Ctrl-C this terminal and launch again.')
                self._set_status('finished')
                self._publish_stats()
                return
            lost = isinstance(e, TimeoutError) and str(e).startswith('controller lost')
            self.stats['aborted'], self.stats['reason'] = True, f'{type(e).__name__}: {e}'
            self.get_logger().error(f'=== EPISODE ABORTED at k={self.k}: {self.stats["reason"]} ===')
            if lost:
                self.get_logger().error('=== CONTROLLER LOST -- restart Terminal 1 (Ctrl-C, launch again), then run the controller (Terminal 3) ===')
            self._set_status('aborted', self.stats['reason'])
        self._publish_stats()

    def _call(self, cli, req, timeout=90.0):
        fut = cli.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done():
            if time.monotonic() > end:
                raise TimeoutError(f'service {cli.srv_name} did not answer within {timeout} s')
            time.sleep(0.005)
        return fut.result()

    def _step_quiet(self, n_iter):
        """Step n_iter physics iterations and wait for the clock only (no controller data needed)."""
        target = self.clock_ns + n_iter * int(round(self.period / self.n_sub * 1e9))
        self._world_control(pause=True, multi_step=n_iter)
        self._wait(lambda: self.clock_ns >= target, self.timeout, f'/clock did not reach {target * 1e-9:.3f}')

    def _warmup(self):
        """Deterministic start-up. The sim is paused; the controllers are loaded, configured and activated by this node
        (service calls; the activation takes effect at the first controller update of ONE explicit step), then
        `settle_time` is stepped. Nothing depends on wall-clock timing, so every run starts from the same state."""
        self.get_logger().info('waiting for the controller manager (the robot spawns while the sim is paused) ...')
        end = time.monotonic() + 180.0
        while not (self.load_cli.service_is_ready() and self.switch_cli.service_is_ready() and self.cmparam_cli.service_is_ready()):
            if time.monotonic() > end:
                raise TimeoutError('controller manager services never appeared')
            time.sleep(0.2)
        self._wait(lambda: self.clock_ns >= 0 or True, 0.1, '')
        self._world_control(pause=True)                      # make sure we are paused
        if self.bringup:
            names = ['joint_state_broadcaster', 'diff_drive_controller', 'arm_velocity_controller', 'gripper_controller']
            p = ParamMsg()
            p.name = 'diff_drive_controller.node_options_args'
            p.value = ParameterValue(type=ParameterType.PARAMETER_STRING_ARRAY, string_array_value=[
                '-r', '/diff_drive_controller/cmd_vel:=/cmd_vel', '-r', '/diff_drive_controller/odom:=/odom'])
            r = self._call(self.cmparam_cli, SetParameters.Request(parameters=[p]))
            if not r.results[0].successful:
                raise RuntimeError('could not set diff_drive_controller.node_options_args')
            for n in names:
                if not self._call(self.load_cli, LoadController.Request(name=n)).ok:
                    raise RuntimeError(f'load_controller {n} failed')
                if not self._call(self.conf_cli, ConfigureController.Request(name=n)).ok:
                    raise RuntimeError(f'configure_controller {n} failed')
            req = SwitchController.Request()
            req.activate_controllers = names
            req.strictness = SwitchController.Request.STRICT
            req.activate_asap = False
            req.timeout = rclpy.duration.Duration(seconds=60.0).to_msg()       # wall-clock wait inside the CM for the first update
            fut = self.switch_cli.call_async(req)
            time.sleep(0.3)                                   # the request is registered before the first iteration of the step
            self._step_quiet(self.n_sub)
            end = time.monotonic() + 5.0
            while not fut.done() and time.monotonic() < end:   # the response is asynchronous: wait for it WITHOUT stepping again
                time.sleep(0.01)
            while not fut.done():
                self.get_logger().warn('switch_controller not completed after one step; stepping once more (non-deterministic start!)')
                self._step_quiet(self.n_sub)
                time.sleep(1.0)
                if time.monotonic() > end + 30:
                    raise TimeoutError('switch_controller did not complete')
            if not fut.result().ok:
                raise RuntimeError('activation of the controllers failed')
        else:
            self.get_logger().info('bringup_controllers=false: expecting externally started controllers')
        left = int(round(self.settle_time / self.period)) * self.n_sub
        while left > 0:
            n = min(left, 200)
            self._step_quiet(n)
            left -= n
        if self.bringup:
            end = time.monotonic() + 20.0
            while not self._controllers_active():          # (outside the condition lock: needs the executor thread)
                if time.monotonic() > end:
                    raise TimeoutError('controllers not active after bring-up')
                time.sleep(0.2)
        self._wait(lambda: self.clock_ns > 0 and self._fresh(self.clock_ns), self.timeout, 'data not fresh after the settle steps')
        time.sleep(self.settle)
        self.get_logger().info(f'bring-up done, sim t={self.clock_ns * 1e-9:.3f} s')

    def _wait_controller(self):
        """The sim is paused and the state is published once per step, so wait until somebody subscribes to it."""
        t0, last = time.monotonic(), 0.0
        self._set_status('waiting')                 # bring-up done: the sim is ready for a controller
        while self.state_pub.get_subscription_count() == 0:
            if time.monotonic() - t0 > self.connect_timeout:
                raise TimeoutError(f'no controller subscribed to {I.LAYOUT["state_topic"]} within {self.connect_timeout} s')
            if time.monotonic() - last > 10.0:
                self.get_logger().info(f'waiting for a controller to subscribe to {I.LAYOUT["state_topic"]} (sim paused) ...')
                last = time.monotonic()
            time.sleep(0.1)
        time.sleep(0.3)          # let the DDS match settle before the first (and only) copy of state 0 is sent

    def _episode(self):
        self._wait_controller()
        self.t0_ns = self.clock_ns
        self.stats['T0_sim_s'] = self.t0_ns * 1e-9
        delayed = deque([[0.0] * 6] * self.cmd_delay) if self.cmd_delay else None
        zero_cmd = None
        wall_t = self._wall_t = []
        k = 0
        while not self._stop and (self.max_steps == 0 or k < self.max_steps):
            t0w = time.monotonic()
            self.k = k
            s = self._build_state(k, self.clock_ns)
            self.stats['last_state'] = [repr(x) for x in s]
            if k == 0:
                self.stats['first_state'] = list(self.stats['last_state'])
                self._snapshot_truth()
                self.stats['first_truth'] = self.stats['last_truth']
            if self.trace:
                self.stats.setdefault('stamp_trace', []).append([k, self.clock_ns - self.js_ns, self.clock_ns - self.odom_ns,
                                                                  self.clock_ns - self.base_ns, self.clock_ns - self.obj_ns,
                                                                  self.clock_ns - self.tcp_ns, s[I.S['base_v']], s[I.S['base_omega']]])
            self._snapshot_truth()
            self.cmd_q.clear()
            self._publish_state(s)
            self._announce_end(s, k)
            self._progress(s, k)
            t_pub = time.monotonic()
            # wait for the command that echoes k
            cmd = None
            end = time.monotonic() + (self.connect_timeout if k == 0 else (min(self.lost_s, 2.0) if self.announced else self.lost_s))    # the first command may come late (demo); later ones must not
            with self.cond:
                while cmd is None:
                    while self.cmd_q:
                        data = self.cmd_q.popleft()
                        try:
                            c = I.unpack_cmd(data)
                        except ValueError:
                            self.stats['bad_cmds'] += 1
                            continue
                        if int(c['version']) != I.VERSION:
                            self.stats['bad_cmds'] += 1
                            self.get_logger().warn(f'cmd with version {c["version"]} ignored')
                        elif int(c['k']) != k:
                            self.stats['stale_cmds'] += 1
                        else:
                            cmd = c
                            if k == 0:
                                self.get_logger().info('=== EPISODE STARTED (controller connected) ===')
                                self._set_status('running')
                            break
                    if cmd is None:
                        left = end - time.monotonic()
                        if left <= 0:
                            raise TimeoutError(f'no command for k={k} within {self.connect_timeout if k == 0 else self.lost_s:.0f} s' if k == 0 else f'controller lost: no command for k={k} within {self.lost_s:.0f} s')
                        if time.monotonic() - t_pub > self.repub:      # a late-joining/slow subscriber may have missed it
                            self._publish_state(s)
                            self.stats['state_republished'] = self.stats.get('state_republished', 0) + 1
                            t_pub = time.monotonic()
                        self.cond.wait(min(left, 0.5))
            if self.expect_status:                  # the task manager's answer to state k (phase/target for state k+1)
                self._wait(lambda: self.status_k >= k, self.timeout, f'no /task/status for k={k}')
            if self.expect_ack:                      # the grasp manager's answer: finger command + result for the next task_input
                self._wait(lambda: self.ack_k >= k, self.timeout, f'no /gripper/step_ack for k={k}')
                f_l, f_r, self.gripper_event, self.gripper_err = self.ack
                if f_l == f_l:                       # not NaN
                    self.finger_pub.publish(Float64MultiArray(data=[f_l, f_r]))
            # optional command delay (test T4): apply the command computed `cmd_delay` steps ago
            if self.cmd_delay:
                q = deque(getattr(self, '_dq', []))
                q.append(cmd)
                self._dq = q
                if len(q) <= self.cmd_delay:
                    cmd = {n: 0.0 for n in I.CMD_NAMES}
                else:
                    cmd = q.popleft()
            v, w, qd = self._clamp(cmd)
            self._publish_cmds(v, w, qd, rclpy.time.Time(nanoseconds=self.clock_ns).to_msg())
            time.sleep(self.deliver)
            t_prev = self.clock_ns
            self._step_and_wait(self.n_sub)
            if self.trace:
                time.sleep(0.03)
                with self.cond:
                    tr = {n: sorted((st - t_prev) // 1000 for st, _ in self.hist[n] if t_prev < st <= self.clock_ns) for n in ('js', 'odom')}
                self.stats.setdefault('sched_trace', []).append(tr)
            k += 1
            if self.announced and self.stop_after_end > 0:
                self._end_k = self._end_k if self._end_k is not None else k
                if k - self._end_k >= self.stop_after_end:
                    self.get_logger().info('task ended: lockstep stopped, sim left paused. For a new episode: Ctrl-C this terminal and launch again.')
                    self._set_status('finished')
                    break
            self.stats['steps'] = k
            if k > 1:                       # (step 0 includes the wait for the controller to connect)
                wall_t.append((time.monotonic() - t0w) * 1e3)
            if k % 100 == 0:
                self.stats['wall_step_ms_mean'] = float(np.mean(wall_t))
                self.stats['wall_step_ms_max'] = float(np.max(wall_t))
                self._publish_stats()
        self._set_status('finished')
        # final state after the last step (the one the controller never answers)
        self.k = k
        s = self._build_state(k, self.clock_ns)
        self.stats['last_state'] = [repr(x) for x in s]
        self._snapshot_truth()
        self._publish_state(s)
        self.stats['wall_step_ms_mean'] = float(np.mean(wall_t)) if wall_t else 0.0
        self.stats['wall_step_ms_max'] = float(np.max(wall_t)) if wall_t else 0.0
        self.get_logger().info(f'episode finished after {k} steps; stats: ' + json.dumps({a: b for a, b in self.stats.items() if a not in ("last_state", "last_truth")}))
        self._publish_stats()


def main():
    rclpy.init()
    node = LockstepSync()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node._stop = True
    node.destroy_node()
    rclpy.shutdown()
