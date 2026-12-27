"""Python dummy controller for the lockstep tests: drives straight at vF, optional small deterministic arm motion.

  ros2 run motm_task dummy_controller --ros-args -p steps:=500 -p arm_motion:=true
Echoes k of every state. After `steps` commands it stops answering (lockstep_sync's max_steps should match)."""
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from motm_task import interface as I


class Dummy(Node):
    def __init__(self):
        super().__init__('dummy_controller')
        self.declare_parameter('steps', 500)
        self.declare_parameter('arm_motion', False)
        self.declare_parameter('v_scale', 1.0)
        self.declare_parameter('arm_scale', 1.0)
        self.steps = int(self.get_parameter('steps').value)
        self.arm = bool(self.get_parameter('arm_motion').value)
        self.vs = float(self.get_parameter('v_scale').value)
        self.arm_scale = float(self.get_parameter('arm_scale').value)
        self.n = 0
        self.last_k = -1
        self.pub = self.create_publisher(Float64MultiArray, I.LAYOUT['cmd_topic'], 10)
        self.create_subscription(Float64MultiArray, I.LAYOUT['state_topic'], self.cb, 10)

    def cb(self, m):
        s = I.unpack_state(list(m.data))
        if int(s['version']) != I.VERSION:
            self.get_logger().error(f'state version {s["version"]} != {I.VERSION}')
            return
        if int(s['k']) >= self.steps:
            return
        if int(s['k']) != self.last_k:        # a state may be re-sent (late subscriber / lost reply): answer EVERY copy, count once
            self.last_k = int(s['k'])
            self.n += 1
        t = s['t']
        qd = [0.0] * 6
        if self.arm:
            qd = [self.arm_scale * x for x in (0.15 * math.sin(0.8 * t), 0.1 * math.sin(0.5 * t + 1.0), 0.0, 0.0, 0.1 * math.cos(0.6 * t), 0.0)]
        cmd = {'version': I.VERSION, 'k': s['k'], 'v': s['vF'] * self.vs, 'omega': 0.0}
        for i in range(6):
            cmd[f'qd{i + 1}'] = qd[i]
        self.pub.publish(Float64MultiArray(data=[float(cmd[n]) for n in I.CMD_NAMES]))
        if self.n % 100 == 0:
            self.get_logger().info(f'k={int(s["k"])} t={t:.2f} base=({s["base_x"]:.3f},{s["base_y"]:.3f}) phase={int(s["phase"])}')


def main():
    rclpy.init()
    rclpy.spin(Dummy())
