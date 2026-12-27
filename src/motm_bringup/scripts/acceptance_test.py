#!/usr/bin/env python3
"""Acceptance tests 3-5 for the sim (run while `ros2 launch motm_bringup sim.launch.py` is up).

  python3 acceptance_test.py drive     # TwistStamped 0.3 m/s for 3 s @ 50 Hz, check /odom, arm hold
  python3 acceptance_test.py arm       # 0.2 rad/s on tm_joint_1 for 2 s, then zero: hold under gravity
  python3 acceptance_test.py rates     # /joint_states and /odom rates over 10 s
All timing uses sim time (use_sim_time), so results are independent of the real-time factor.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class T(Node):
    def __init__(self):
        super().__init__('acceptance_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.js = None
        self.odom = None
        self.n_js = self.n_odom = 0
        self.create_subscription(JointState, '/joint_states', self._js, 10)
        self.create_subscription(Odometry, '/odom', self._od, 10)
        self.cmd = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.arm = self.create_publisher(Float64MultiArray, '/arm_velocity_controller/commands', 10)

    def _js(self, m):
        self.js = dict(zip(m.name, m.position))
        self.n_js += 1

    def _od(self, m):
        self.odom = m
        self.n_odom += 1

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, dur, cb=None, period=None):
        t0 = self.now()
        nxt = t0
        while self.now() - t0 < dur:
            rclpy.spin_once(self, timeout_sec=0.002)
            if cb and period and self.now() >= nxt:
                cb()
                nxt += period

    def wait_data(self):
        while self.js is None or self.odom is None or self.now() == 0:
            rclpy.spin_once(self, timeout_sec=0.1)


def arm_pos(n):
    return [n.js[f'tm_joint_{i}'] for i in range(1, 7)]


def main():
    mode = sys.argv[1]
    rclpy.init()
    n = T()
    n.wait_data()
    if mode == 'drive':
        p0 = n.odom.pose.pose.position
        a0 = arm_pos(n)
        n.spin_for(0.5)

        def pub():
            m = TwistStamped()
            m.header.stamp = n.get_clock().now().to_msg()
            m.header.frame_id = 'base_footprint'
            m.twist.linear.x = 0.3
            n.cmd.publish(m)
        t_start = n.now()
        n.spin_for(3.0, pub, 0.02)
        t_cmd = n.now() - t_start
        p_end = n.odom.pose.pose.position
        # let it brake and settle
        n.spin_for(1.5)
        p1 = n.odom.pose.pose.position
        a1 = arm_pos(n)
        yaw = 2 * math.atan2(n.odom.pose.pose.orientation.z, n.odom.pose.pose.orientation.w)
        print(f'cmd duration (sim) {t_cmd:.2f}s')
        print(f'odom dx at end of 3 s command = {p_end.x - p0.x:.4f} m (expected ~0.9 +-10%)')
        print(f'odom dx after cmd_vel_timeout brake (+1.5 s) = {p1.x - p0.x:.4f} m  [0.5 s timeout tail adds ~0.15 m]')
        print(f'odom dx={p1.x - p0.x:.4f} dy={p1.y - p0.y:.4f} yaw={yaw:.4f}  (expected dx ~0.9 +-10%)')
        print('arm drift per joint (rad):', [f'{b - a:+.5f}' for a, b in zip(a0, a1)])
    elif mode == 'arm':
        a0 = arm_pos(n)
        n.spin_for(1.0)
        a1 = arm_pos(n)
        print('hold before cmd, drift over 1 s:', [f'{b - a:+.6f}' for a, b in zip(a0, a1)])
        m = Float64MultiArray()
        m.data = [0.2, 0.0, 0.0, 0.0, 0.0, 0.0]

        def pub():
            n.arm.publish(m)
        n.spin_for(2.0, pub, 0.02)
        z = Float64MultiArray()
        z.data = [0.0] * 6
        n.arm.publish(z)
        n.spin_for(0.2)
        b0 = arm_pos(n)
        print('j1 moved by', f'{b0[0] - a1[0]:+.4f} rad (expected ~0.4)', '| others:', [f'{y - x:+.5f}' for x, y in zip(a1[1:], b0[1:])])
        n.arm.publish(z)
        n.spin_for(10.0, lambda: n.arm.publish(z), 0.05)
        b1 = arm_pos(n)
        print('zero cmd, drift over 10 s:', [f'{y - x:+.6f}' for x, y in zip(b0, b1)])
    elif mode == 'rates':
        j0, o0, t0, w0 = n.n_js, n.n_odom, n.now(), time.time()
        n.spin_for(10.0)
        dt = n.now() - t0
        print(f'/joint_states {(n.n_js - j0) / dt:.1f} Hz, /odom {(n.n_odom - o0) / dt:.1f} Hz (sim time {dt:.1f}s, wall {time.time() - w0:.1f}s)')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
