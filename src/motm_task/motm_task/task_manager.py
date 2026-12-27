"""task_manager: the pick-and-place state machine, identical for every controller (K1-K5 only see phase/target/vF in the state).

Runs on the controller state /motm/control_state (one decision per state k, answered by /task/status for k, which lockstep_sync puts into
state k+1). Phases: 0 IDLE, 1 APPROACH, 2 REACH, 3 GRASP, 4 CARRY, 5 PLACE, 6 DONE, 7 FAIL.

  APPROACH -> REACH   horizontal distance arm base -> target (perceived object) < reach_radius
  REACH    -> GRASP   TCP-object distance (TCP from FK on the state's q and odom pose, object = PERCEIVED pose) < grasp_trigger -> /gripper/grasp
  GRASP    -> CARRY   grasp success ;  -> FAIL on failure (one attempt per pass)
  CARRY    -> PLACE   TCP within place_tol_xy (horizontal) and place_tol_z (vertical) of the drop pose above the tray -> /gripper/release
  PLACE    -> DONE    cube (ground truth) inside the tray bounds and settled ; else FAIL
  FAIL also if the robot passes the object by pass_margin without triggering, or on episode_timeout.
Times are the state's t (episode time, 0 at the first state). The grasp/release services are called asynchronously: the episode keeps stepping.
One JSON line per episode on /task/result (QoS transient local).
"""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger

from motm_task import interface as I
from motm_task.kinematics import Kin, T_base_armbase, platform_params
from motm_task.perception import Perception, T_from_xyz_yaw, wrap, yaw_of

PHASE_NAME = {v: k for k, v in I.PHASE.items()}


class TaskManager(Node):
    def __init__(self):
        super().__init__('task_manager')
        d = self.declare_parameter
        d('test_offset_x', 0.0)           # TEST ONLY: read by the scripted test controller (rejected-grasp demo); the manager ignores it
        d('vF', 0.3)                      # m/s forward speed during the task
        d('reach_radius', 1.0)            # m, TODO placeholder: arm base -> target horizontal distance for APPROACH -> REACH
        d('grasp_trigger', 0.02)          # m
        d('pass_margin', 0.5)             # m, TODO placeholder: object behind the arm base by more than this -> FAIL
        d('episode_timeout', 60.0)        # s of episode time
        d('place_tol_xy', 0.05)           # m
        d('place_tol_z', 0.05)            # m
        d('release_height', 0.05)         # m above the tray floor (TCP height of the drop pose)
        d('tray_center', [4.0, -1.0])     # m, world
        d('tray_floor_z', 0.703)          # m, world (top of the tray floor)
        d('tray_half_inner', 0.145)       # m, inner half width of the tray
        d('tray_wall_height', 0.03)       # m
        d('place_settle_time', 0.5)       # s after the release finished before the cube is checked
        d('settle_speed', 0.002)          # m/s, the cube counts as settled below this speed
        d('gripper_mode', 'stepped')      # 'stepped' (lockstep: command in /task/status, result in task_input) or 'services' (free running)
        d('perception_rate_hz', 30.0)     # the drop pose goes through the same perception pipeline as the object (same parameters as lockstep_sync)
        d('perception_noise_pos_std', 0.0)
        d('perception_noise_yaw_std', 0.0)
        d('perception_delay_s', 0.0)
        d('perception_delay_steps', 0)
        d('perception_seed', 0)
        d('grasp_tolerance_mm', 10.0)     # only for the fail_reason text (the decision itself is made by the grasp manager)
        d('result_wait_s', 3.0)           # wall s to wait for the lockstep counters before publishing /task/result without them
        g = lambda n: self.get_parameter(n).value
        self.vF = float(g('vF'))
        self.reach_radius, self.grasp_trigger, self.pass_margin = float(g('reach_radius')), float(g('grasp_trigger')), float(g('pass_margin'))
        self.timeout = float(g('episode_timeout'))
        self.tol_xy, self.tol_z = float(g('place_tol_xy')), float(g('place_tol_z'))
        self.tray_c = list(g('tray_center'))
        self.tray_floor = float(g('tray_floor_z'))
        self.drop_world = (self.tray_c[0], self.tray_c[1], self.tray_floor + float(g('release_height')))
        self.tray_half, self.tray_wall = float(g('tray_half_inner')), float(g('tray_wall_height'))
        self.settle_t, self.settle_v = float(g('place_settle_time')), float(g('settle_speed'))
        self.result_wait = float(g('result_wait_s'))
        self.stepped = g('gripper_mode') == 'stepped'
        self.perc_drop = Perception(noise_pos_std=g('perception_noise_pos_std'), noise_yaw_std=g('perception_noise_yaw_std'),
                                    rate_hz=g('perception_rate_hz'), delay_s=g('perception_delay_s'), seed=int(g('perception_seed')) + 2,
                                    delay_steps=int(g('perception_delay_steps')))
        self.gripper_cmd = 0

        self.kin = Kin()
        self.T_ab = T_base_armbase(platform_params())
        self.phase = I.PHASE['IDLE']
        self.gripper = 0
        self.t_start = None
        self.phase_times = {}
        self.obj_gt = None
        self.base_gt = None
        self.events = []
        self.stats = None
        self.grasp_result = self.release_result = None
        self.grasp_called = self.release_called = False
        self.t_release_done = None
        self.cube_hist = []
        self.pending = None               # result dict waiting for the lockstep counters
        self.pending_wall = None
        self.fail_reason = ''
        self.result_sent = False
        self.last_state = None
        self.pub_status = self.create_publisher(Float64MultiArray, '/task/status', 10)
        self.pub_result = self.create_publisher(String, '/task/result', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Float64MultiArray, I.LAYOUT['task_input_topic'], self.on_task_input, 10)
        self.create_subscription(String, '/grasp_events', lambda m: self.events.append(json.loads(m.data)), 10)
        self.create_subscription(String, '/lockstep/stats', self.on_stats, 10)
        if not self.stepped:
            self.grasp_cli = self.create_client(Trigger, '/gripper/grasp')
            self.release_cli = self.create_client(Trigger, '/gripper/release')
        self.create_timer(0.5, self.on_timer)
        self.get_logger().info('task_manager ready (waiting for the first state)')

    # ---- helpers ------------------------------------------------------------------------------------------------------
    def set_phase(self, ph, t):
        if ph != self.phase:
            self.get_logger().info(f't={t:.2f} s: {PHASE_NAME[self.phase]} -> {PHASE_NAME[ph]}')
        self.phase = ph
        self.phase_times.setdefault(PHASE_NAME[ph], round(t, 4))

    def tcp_odom(self, s):
        T_ob = T_from_xyz_yaw(s['base_x'], s['base_y'], 0.0, s['base_theta'])
        T = T_ob @ self.T_ab @ self.kin.fk([s[f'q{i}'] for i in range(1, 7)])
        return T[:3, 3]

    def target_world(self):
        if self.phase in (I.PHASE['CARRY'], I.PHASE['PLACE']):
            return self.drop_world
        if self.obj_gt is not None:
            return self.obj_gt
        return (0.0, 0.0, 0.0)

    def publish_status(self, k, s=None):
        tx, ty, tz = self.target_world()
        vF = self.vF if self.phase in (I.PHASE['APPROACH'], I.PHASE['REACH'], I.PHASE['GRASP'], I.PHASE['CARRY'], I.PHASE['PLACE']) else 0.0
        self.pub_status.publish(Float64MultiArray(data=[float(k), float(self.phase), tx, ty, tz, 0.0, vF, float(self.gripper), float(self.gripper_cmd)]))
        self.gripper_cmd = 0

    def finish(self, ok, t, reason=''):
        reached = PHASE_NAME[self.phase]
        self.fail_reason = reason
        self.set_phase(I.PHASE['DONE'] if ok else I.PHASE['FAIL'], t)
        self.pending = {'success': bool(ok), 'fail_reason': reason, 'phase_reached': 'DONE' if ok else reached,
                        'episode_time_s': round(t - self.t_start, 4), 'phase_times_s': dict(self.phase_times)}
        self.pending_wall = time.monotonic()

    # ---- the state machine ----------------------------------------------------------------------------------------------
    def on_task_input(self, m):
        s, x = I.unpack_task_input(list(m.data))
        self.obj_gt = (x['truth_obj_x'], x['truth_obj_y'], x['truth_obj_z'])
        self.base_gt = (x['truth_base_x'], x['truth_base_y'], x['truth_base_yaw'])
        self.ev, self.ev_err = int(x['gripper_event']), x['gripper_err_mm']
        self.on_state_vec(s)

    def on_state_vec(self, s):
        if int(s['version']) != I.VERSION:
            self.get_logger().error(f'state version {s["version"]} != {I.VERSION}')
            return
        k, t = int(s['k']), s['t']
        self.last_state = s
        if self.t_start is None:
            self.t_start = t
        P = I.PHASE
        if self.phase in (P['DONE'], P['FAIL']):
            self.publish_status(k, s)
            return
        if self.phase == P['IDLE']:
            self.set_phase(P['APPROACH'], t)
        # global timeout
        if t - self.t_start > self.timeout:
            self.finish(False, t, f'episode timeout ({self.timeout:.0f} s)')
            self.publish_status(k, s)
            return
        arm_xy = (T_from_xyz_yaw(s['base_x'], s['base_y'], 0, s['base_theta']) @ self.T_ab)[:2, 3]
        obj = np.array([s['obj_x'], s['obj_y'], s['obj_z']])
        if self.phase in (P['APPROACH'], P['REACH']):
            # the robot has passed the object: it is behind the arm base (in the base frame) by more than pass_margin
            c, sn = math.cos(s['base_theta']), math.sin(s['base_theta'])
            rel = obj[:2] - arm_xy
            ahead = c * rel[0] + sn * rel[1]
            if ahead < -self.pass_margin:
                self.finish(False, t, f'passed the object by {-ahead:.2f} m without triggering the grasp')
        if self.phase == P['APPROACH'] and math.dist(arm_xy, obj[:2]) < self.reach_radius:
            self.set_phase(P['REACH'], t)
        if self.phase == P['REACH']:
            e = float(np.linalg.norm(self.tcp_odom(s) - obj))
            if e < self.grasp_trigger and not self.grasp_called:
                self.grasp_called = True
                self.gripper = 1
                self.set_phase(P['GRASP'], t)
                if self.stepped:
                    self.gripper_cmd = 1
                else:
                    self.grasp_cli.call_async(Trigger.Request()).add_done_callback(lambda f: setattr(self, 'grasp_result', f.result()))
        if self.phase == P['GRASP']:
            ok = bad = None
            if self.stepped:
                if self.ev == I.GRIPPER_EVENT['grasp_ok']:
                    ok = True
                elif self.ev == I.GRIPPER_EVENT['grasp_rejected']:
                    bad = f'grasp rejected: decision error {self.ev_err:.1f} mm > tolerance {self.get_parameter('grasp_tolerance_mm').value:.1f} mm (cube not attached)'
            elif self.grasp_result is not None:
                ok, bad = self.grasp_result.success, 'grasp failed: ' + self.grasp_result.message
                ok = ok or None
                bad = None if ok else bad
            if ok:
                self.gripper = 2
                self.set_phase(P['CARRY'], t)
                self.perc_drop.resample_now()          # the drop pose becomes the target: take a fresh perception sample now
            elif bad:
                self.gripper = 0
                self.finish(False, t, bad)
        if self.phase == P['CARRY']:
            # PERCEIVED drop pose: same pipeline as the object (robot-relative measurement through the odometry, rate/noise/delay hooks),
            # computed here independently of the target field of the state
            tgt = self.drop_odom(s)
            if tgt is not None:
                tcp = self.tcp_odom(s)
                dxy, dz = math.dist(tcp[:2], tgt[:2]), abs(tcp[2] - tgt[2])
                if dxy < self.tol_xy and dz < self.tol_z and not self.release_called:
                    self.release_called = True
                    self.set_phase(P['PLACE'], t)
                    if self.stepped:
                        self.gripper_cmd = 2
                    else:
                        self.release_cli.call_async(Trigger.Request()).add_done_callback(lambda f: setattr(self, 'release_result', f.result()))
        if self.phase == P['PLACE']:
            done = (self.ev == I.GRIPPER_EVENT['release_done']) if self.stepped else (self.release_result is not None)
            if done and self.t_release_done is None:
                self.t_release_done = t
                self.gripper = 0
            if self.t_release_done is not None:
                self.check_placed(t)
        self.publish_status(k, s)

    def drop_odom(self, s):
        T_wb = T_from_xyz_yaw(self.base_gt[0], self.base_gt[1], 0.0, self.base_gt[2])
        T_ob = T_from_xyz_yaw(s['base_x'], s['base_y'], 0.0, s['base_theta'])
        p = self.perc_drop.update(s['t'], T_ob, T_wb, (*self.drop_world, 0.0))
        return None if p is None else np.array(p[:3])

    def check_placed(self, t):
        if self.obj_gt is None:
            return
        p = type('P', (), {'x': self.obj_gt[0], 'y': self.obj_gt[1], 'z': self.obj_gt[2]})
        self.cube_hist.append((t, p.x, p.y, p.z))
        self.cube_hist = [h for h in self.cube_hist if t - h[0] <= 0.3]
        if t - self.t_release_done < self.settle_t:
            return
        first, last = self.cube_hist[0], self.cube_hist[-1]
        speed = math.dist(first[1:], last[1:]) / max(last[0] - first[0], 1e-6) if last[0] > first[0] else 0.0
        if speed > self.settle_v:
            return
        inside = (abs(p.x - self.tray_c[0]) < self.tray_half and abs(p.y - self.tray_c[1]) < self.tray_half
                  and self.tray_floor - 0.002 < p.z < self.tray_floor + self.tray_wall + 0.02)
        self.finish(inside, t, '' if inside else f'cube not in the tray: world ({p.x:.3f}, {p.y:.3f}, {p.z:.3f})')

    # ---- result -----------------------------------------------------------------------------------------------------------
    def on_stats(self, m):
        d = json.loads(m.data)
        if d.get('episode_end') and self.stats is None:      # the first announcement (the periodic 100-step ones may follow)
            self.stats = d

    def on_timer(self):
        if self.pending is None or self.result_sent:
            return
        if self.stats is None and time.monotonic() - self.pending_wall < self.result_wait:
            return
        r = dict(self.pending)
        g = [e for e in self.events if e['event'] == 'grasp']
        rl = [e for e in self.events if e['event'] == 'release']
        r['grasp'] = g[-1] if g else None
        r['release'] = rl[-1] if rl else None
        if self.stats is not None:
            st = self.stats
            r['lockstep'] = {k: st.get(k) for k in ('steps', 'end_k', 'clamps_total', 'clamps', 'stale_cmds', 'bad_cmds', 'sentinel_lost',
                                                     'state_republished', 'wall_step_ms_mean', 'wall_step_ms_max', 'aborted', 'reason')}
        else:
            r['lockstep'] = None
        r['version'] = I.VERSION
        self.pub_result.publish(String(data=json.dumps(r, separators=(',', ':'))))
        self.get_logger().info(f"=== RESULT: {'SUCCESS' if r['success'] else 'FAIL'}  phase reached {r['phase_reached']}  episode time {r['episode_time_s']} s"
                               + (f"  reason: {r['fail_reason']}" if r['fail_reason'] else '') + ' ===')
        self.get_logger().info('RESULT ' + json.dumps(r, separators=(',', ':')))
        self.result_sent = True


def main():
    rclpy.init()
    node = TaskManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
