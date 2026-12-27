"""grasp_manager: simulated grasp/release with Gazebo's DetachableJoint (no friction grasp).

Services (std_srvs/Trigger):
  /gripper/grasp    record call time + TCP-object error, ramp the fingers closed over `gripper_close_time`;
                    at the END of the ramp measure the error again and attach only if error <= `grasp_tolerance`.
  /gripper/release  detach at the START of the open ramp, then ramp the fingers open.
The service returns after the decision (grasp) / after the fingers are open (release) without blocking the executor.
Every event is also published as one JSON line on /grasp_events (std_msgs/String).

DetachableJoint: the plugin attaches the moment it is created, so it is added to the robot model through
/world/<world_name>/entity/system/add only when the first grasp of an object succeeds (one plugin per object, unique
topics /motm/grasp/<object>/{attach,detach,state}); later grasps of that object use its attach topic.
The topics are bridged to ROS by sim.launch.py (std_msgs/Empty attach/detach, std_msgs/String state).
"""
import json
import threading

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.task import Future
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray, String
from std_srvs.srv import Trigger

from motm_task.grasp_logic import grasp_event, grasp_ok, release_event, tcp_object_error

FINGERS = ('gripper_finger_left_joint', 'gripper_finger_right_joint')


class GraspManager(Node):
    def __init__(self):
        super().__init__('grasp_manager')
        self.declare_parameter('world_name', 'motm_task')
        self.declare_parameter('robot_model', 'motm')
        self.declare_parameter('parent_link', 'tm_link_6')
        self.declare_parameter('objects', ['cube'])
        self.declare_parameter('object_pose_topics', ['/object_pose'])
        self.declare_parameter('grasp_tolerance', 0.01)       # m
        self.declare_parameter('gripper_close_time', 0.4)      # s, finger ramp duration (never step the fingers)
        self.declare_parameter('gripper_open_time', 0.0)       # s, 0 -> same as close time
        self.declare_parameter('finger_open', 0.04)            # m per finger
        self.declare_parameter('finger_closed', 0.016)         # m per finger (cube half-width + 1 mm)
        self.declare_parameter('ramp_rate', 50.0)              # Hz
        self.declare_parameter('attach_timeout', 2.0)          # s

        gp = self.get_parameter
        self.world = gp('world_name').value
        self.model = gp('robot_model').value
        self.parent_link = gp('parent_link').value
        self.tol = float(gp('grasp_tolerance').value)
        self.t_close = float(gp('gripper_close_time').value)
        self.t_open = float(gp('gripper_open_time').value) or self.t_close
        self.f_open = float(gp('finger_open').value)
        self.f_closed = float(gp('finger_closed').value)
        self.dt = 1.0 / float(gp('ramp_rate').value)
        self.attach_timeout = float(gp('attach_timeout').value)
        names = list(gp('objects').value)
        topics = list(gp('object_pose_topics').value)
        if len(topics) != len(names):
            raise ValueError('objects and object_pose_topics must have the same length')

        self.cb = ReentrantCallbackGroup()
        self.tcp = None
        self.obj_pose = {n: None for n in names}
        self.fingers = None
        self.busy = False
        self.holding = None                      # name of the held object
        self.plugin_added = set()
        self.state = {n: None for n in names}    # last DetachableJoint state string per object
        self.pub_cmd = self.create_publisher(Float64MultiArray, '/gripper_controller/commands', 10)
        self.pub_ev = self.create_publisher(String, '/grasp_events', 10)
        self.pub_attach, self.pub_detach = {}, {}
        for n, t in zip(names, topics):
            self.create_subscription(PoseStamped, t, lambda m, n=n: self._on_obj(n, m), 10, callback_group=self.cb)
            self.pub_attach[n] = self.create_publisher(Empty, f'/motm/grasp/{n}/attach', 10)
            self.pub_detach[n] = self.create_publisher(Empty, f'/motm/grasp/{n}/detach', 10)
            self.create_subscription(String, f'/motm/grasp/{n}/state', lambda m, n=n: self._on_state(n, m), 10,
                                     callback_group=self.cb)
        self.create_subscription(PoseStamped, '/tcp_pose', self._on_tcp, 10, callback_group=self.cb)
        self.create_subscription(JointState, '/joint_states', self._on_js, 10, callback_group=self.cb)
        self.create_service(Trigger, '/gripper/grasp', self.grasp_cb, callback_group=self.cb)
        self.create_service(Trigger, '/gripper/release', self.release_cb, callback_group=self.cb)
        self._gz = None
        self._gz_lock = threading.Lock()
        self.get_logger().info(f'grasp_manager ready: world={self.world} objects={names} tol={self.tol * 1e3:.1f} mm '
                               f'close_time={self.t_close} s')

    # ---- subscriptions ----------------------------------------------------------------------------------------------
    def _on_tcp(self, m):
        self.tcp = m

    def _on_obj(self, n, m):
        self.obj_pose[n] = m

    def _on_state(self, n, m):
        self.state[n] = m.data
        self.get_logger().info(f'{n}: DetachableJoint state "{m.data}"')

    def _on_js(self, m):
        d = dict(zip(m.name, m.position))
        if all(f in d for f in FINGERS):
            self.fingers = [d[f] for f in FINGERS]

    # ---- helpers ------------------------------------------------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def _dist(a, b):
        return tcp_object_error((a.pose.position.x, a.pose.position.y, a.pose.position.z),
                                (b.pose.position.x, b.pose.position.y, b.pose.position.z))

    def _errors(self):
        """{object: |TCP - object centre|} from Gazebo ground truth."""
        if self.tcp is None:
            return {}
        return {n: self._dist(self.tcp, p) for n, p in self.obj_pose.items() if p is not None}

    async def _sleep(self, dur):
        fut = Future()
        holder = {}

        def done():
            holder['t'].cancel()
            self.destroy_timer(holder['t'])
            fut.set_result(None)
        holder['t'] = self.create_timer(dur, done, callback_group=self.cb)
        await fut

    async def _ramp(self, target, duration):
        """Linear finger ramp from the current finger positions to `target` (both fingers); returns at the end.
        Ticks are scheduled against absolute sim time so the ramp ends at t0 + duration (no accumulating latency)."""
        start = list(self.fingers) if self.fingers else [self.f_open, self.f_open]
        t0 = self.now()
        k = 0
        while True:
            s = min((self.now() - t0) / duration, 1.0) if duration > 0 else 1.0
            msg = Float64MultiArray()
            msg.data = [a + (target - a) * s for a in start]
            self.pub_cmd.publish(msg)
            if s >= 1.0:
                return self.now()
            k += 1
            await self._sleep(max(0.001, min(t0 + k * self.dt, t0 + duration) - self.now()))

    def _event(self, d):
        self.pub_ev.publish(String(data=json.dumps(d, separators=(',', ':'))))
        self.get_logger().info('event ' + json.dumps(d, separators=(',', ':')))
        return d

    # ---- gz plugin handling (blocking gz-transport calls run in a worker thread) -------------------------------------
    def _gz_add_plugin(self, obj):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.empty_pb2 import Empty as GzEmpty
        from gz.msgs10.entity_plugin_v_pb2 import EntityPlugin_V
        from gz.msgs10.scene_pb2 import Scene
        from gz.transport13 import Node as GzNode
        with self._gz_lock:
            if self._gz is None:
                self._gz = GzNode()
            ok, scene = self._gz.request(f'/world/{self.world}/scene/info', GzEmpty(), GzEmpty, Scene, 5000)
            ids = [m.id for m in scene.model if m.name == self.model] if ok else []
            if not ids:
                return False, f'model {self.model} not found in /world/{self.world}/scene/info'
            req = EntityPlugin_V()
            req.entity.id = ids[0]
            p = req.plugins.add()
            p.name = 'gz::sim::systems::DetachableJoint'
            p.filename = 'gz-sim-detachable-joint-system'
            p.innerxml = (f'<parent_link>{self.parent_link}</parent_link><child_model>{obj}</child_model>'
                          f'<child_link>link</child_link>'
                          f'<detach_topic>/motm/grasp/{obj}/detach</detach_topic>'
                          f'<attach_topic>/motm/grasp/{obj}/attach</attach_topic>'
                          f'<output_topic>/motm/grasp/{obj}/state</output_topic>')
            ok, rep = self._gz.request(f'/world/{self.world}/entity/system/add', req, EntityPlugin_V, Boolean, 5000)
            return bool(ok and rep.data), 'ok' if ok and rep.data else 'entity/system/add failed'

    async def _attach(self, obj):
        """Create/enable the joint now. Returns (ok, note)."""
        self.state[obj] = None
        if obj not in self.plugin_added:
            box = {}
            th = threading.Thread(target=lambda: box.update(r=self._gz_add_plugin(obj)), daemon=True)
            th.start()
            while th.is_alive():
                await self._sleep(0.02)
            ok, note = box.get('r', (False, 'thread failed'))
            if not ok:
                return False, note
            self.plugin_added.add(obj)
        else:
            self.pub_attach[obj].publish(Empty())
        t0 = self.now()
        while self.state[obj] != 'attached' and self.now() - t0 < self.attach_timeout:
            await self._sleep(0.02)
        if self.state[obj] == 'attached':
            return True, 'attached'
        return True, 'no attached-state message seen (joint assumed attached)'

    # ---- services -----------------------------------------------------------------------------------------------------
    async def grasp_cb(self, request, response):
        t_call = self.now()
        errs = self._errors()
        if self.busy or self.holding:
            response.success = False
            response.message = json.dumps({'event': 'grasp', 'success': False,
                                           'note': 'busy' if self.busy else f'already holding {self.holding}'})
            return response
        if not errs:
            response.success = False
            response.message = json.dumps({'event': 'grasp', 'success': False,
                                           'note': 'no TCP/object ground-truth pose received yet'})
            return response
        self.busy = True
        try:
            obj = min(errs, key=errs.get)
            err_call = errs[obj]
            await self._ramp(self.f_closed, self.t_close)
            t_dec = self.now()
            err_dec = self._errors().get(obj, float('inf'))
            ok = grasp_ok(err_dec, self.tol)
            note = ''
            if ok:
                ok, note = await self._attach(obj)
                if ok:
                    self.holding = obj
            ev = self._event(grasp_event(obj, t_call, err_call, t_dec, err_dec, self.tol, self.t_close, ok, self.holding == obj, note))
            response.success = bool(ok)
            response.message = json.dumps(ev, separators=(',', ':'))
        finally:
            self.busy = False
        return response

    async def release_cb(self, request, response):
        t_call = self.now()
        if self.busy:
            response.success = False
            response.message = json.dumps({'event': 'release', 'success': False, 'note': 'busy'})
            return response
        self.busy = True
        try:
            errs = self._errors()
            obj = self.holding
            was_holding = obj is not None
            err_call = errs.get(obj, float('nan')) if obj else float('nan')
            t_dec = self.now()
            if was_holding:                                   # detach at the START of the open ramp
                self.pub_detach[obj].publish(Empty())
                self.holding = None
            err_dec = self._errors().get(obj, float('nan')) if obj else float('nan')
            t_done = await self._ramp(self.f_open, self.t_open)
            ev = self._event(release_event(obj, t_call, err_call, t_dec, was_holding, err_dec,
                                           open_time_s=self.t_open, t_open_done=round(t_done, 4), success=True))
            response.success = True
            response.message = json.dumps(ev, separators=(',', ':'))
        finally:
            self.busy = False
        return response


def main():
    rclpy.init()
    node = GraspManager()
    # Single-threaded on purpose: everything is non-blocking (coroutines + a worker thread for the gz call), and a
    # multi-threaded executor starves the sim-time timers (GIL contention with the 1 kHz /clock + 100 Hz pose topics).
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
