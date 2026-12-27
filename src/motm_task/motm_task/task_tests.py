#!/usr/bin/env python3
"""Phase 2 Step 4 acceptance tests (test-only helper, NOT one of the project controllers).

Run against a running sim started with the task world, robot spawned beside the pick table:
  ros2 launch motm_bringup sim.launch.py headless:=true world:=<share>/motm_bringup/worlds/motm_task.sdf x:=2.0 y:=0.0
  ros2 run motm_task task_tests            # all tests (1-5, 7, 6)   (or: task_tests 1 2 3 ...; 7 = re-grasp)
The arm is moved with a joint-space P-loop to numerically computed IK solutions (scipy), straight lines in joint space.
"""
import json
import math
import os
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger

from motm_task.kinematics import ARM, Kin, pose_T, quat_R, rotvec, rpy_T  # noqa: F401

FING = ['gripper_finger_left_joint', 'gripper_finger_right_joint']
TABLE_TOP = 0.70
CUBE_H = 0.03
TRAY_FLOOR_TOP = 0.703


class Tester(Node):
    def __init__(self):
        super().__init__('task_tests', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.js, self.tcp, self.cube, self.odom = {}, None, None, None
        self.events = []
        self.create_subscription(JointState, '/joint_states', self._js, 10)
        self.create_subscription(PoseStamped, '/tcp_pose', lambda m: setattr(self, 'tcp', m), 10)
        self.create_subscription(PoseStamped, '/object_pose', lambda m: setattr(self, 'cube', m), 10)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(String, '/grasp_events', lambda m: self.events.append(json.loads(m.data)), 10)
        self.arm_pub = self.create_publisher(Float64MultiArray, '/arm_velocity_controller/commands', 10)
        self.grip_pub = self.create_publisher(Float64MultiArray, '/gripper_controller/commands', 10)
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.grasp_cli = self.create_client(Trigger, '/gripper/grasp')
        self.release_cli = self.create_client(Trigger, '/gripper/release')
        self.kin = Kin()

    def _js(self, m):
        self.js = dict(zip(m.name, m.position))

    # ---- basics -----------------------------------------------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, dur):
        t0 = self.now()
        while self.now() - t0 < dur:
            time.sleep(0.005)

    def q(self):
        return np.array([self.js[n] for n in ARM])

    def p(self, m):
        return np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z])

    def ready(self):
        while not (self.js and self.tcp and self.cube and self.odom and self.now() > 0):
            time.sleep(0.1)

    # ---- arm ----------------------------------------------------------------------------------------------------------
    def arm_stop(self):
        m = Float64MultiArray()
        m.data = [0.0] * 6
        self.arm_pub.publish(m)

    def move_q(self, goal, vmax=0.6, kp=3.0, tol=1.5e-3, timeout=40.0):
        """Joint-space P-loop: straight line in joint space, speed-limited, ends with an explicit zero command."""
        t0 = self.now()
        while self.now() - t0 < timeout:
            e = goal - self.q()
            if np.max(np.abs(e)) < tol:
                break
            v = kp * e
            s = max(1.0, np.max(np.abs(v)) / vmax)
            m = Float64MultiArray()
            m.data = list(v / s)
            self.arm_pub.publish(m)
            time.sleep(0.02)
        for _ in range(5):
            self.arm_stop()
            time.sleep(0.02)
        return np.max(np.abs(goal - self.q()))

    def base_T(self):
        """World pose of tm_base from ground truth: T_w_tcp * inv(FK(q))."""
        return pose_T(self.tcp) @ np.linalg.inv(self.kin.fk(self.q()))

    def tcp_to(self, world_xyz, label=''):
        """IK for the TCP at world_xyz, gripper pointing down, finger-opening axis along world +y."""
        Tb = self.base_T()
        Rt = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]], float).T   # columns: x=(0,1,0) y=(1,0,0) z=(0,0,-1)
        Rt = np.column_stack(([0, 1, 0], [1, 0, 0], [0, 0, -1]))
        T_w = np.eye(4)
        T_w[:3, :3] = Rt
        T_w[:3, 3] = world_xyz
        qg = self.kin.ik(np.linalg.inv(Tb) @ T_w, self.q())
        err = self.move_q(qg)
        e = np.linalg.norm(self.p(self.tcp) - np.asarray(world_xyz)) * 1e3
        self.get_logger().info(f'arm -> {label} {np.round(world_xyz, 3)}: joint err {err:.4f} rad, TCP err {e:.1f} mm')
        return e

    # ---- base ---------------------------------------------------------------------------------------------------------
    def drive(self, dist, speed=0.3):
        """Drive `dist` metres along the robot x axis using odom (sim-time stamped TwistStamped at 50 Hz), then stop."""
        x0, y0 = self.odom.pose.pose.position.x, self.odom.pose.pose.position.y
        sgn = 1.0 if dist >= 0 else -1.0
        msg = TwistStamped()
        msg.header.frame_id = 'base_footprint'
        t0 = self.now()
        while math.hypot(self.odom.pose.pose.position.x - x0, self.odom.pose.pose.position.y - y0) < abs(dist) - 0.02 \
                and self.now() - t0 < 30:
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.twist.linear.x = sgn * speed
            self.cmd_pub.publish(msg)
            time.sleep(0.02)
        t1 = self.now()
        while self.now() - t1 < 1.0:                       # zero commands; wheels brake
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.twist.linear.x = 0.0
            self.cmd_pub.publish(msg)
            time.sleep(0.02)

    # ---- gripper ------------------------------------------------------------------------------------------------------
    def fingers_ramp(self, a, b, dur=0.6):
        t0 = self.now()
        while True:
            s = min((self.now() - t0) / dur, 1.0)
            m = Float64MultiArray()
            m.data = [a + (b - a) * s] * 2
            self.grip_pub.publish(m)
            if s >= 1.0:
                break
            time.sleep(0.02)
        self.wait(1.2)
        return [self.js[f] for f in FING]

    def call(self, cli):
        fut = cli.call_async(Trigger.Request())
        while not fut.done():
            time.sleep(0.01)
        r = fut.result()
        return r.success, json.loads(r.message)


def check(name, ok, detail=''):
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)
    return bool(ok)


def run_tests(t, which):
    results = []
    cube0 = t.p(t.cube).copy()
    grip_dz = 0.12
    if 1 in which:
        out = subprocess.run(['ros2', 'control', 'list_controllers'], capture_output=True, text=True).stdout
        act = [l.split()[0] for l in out.splitlines() if 'active' in l]
        want = {'joint_state_broadcaster', 'diff_drive_controller', 'arm_velocity_controller', 'gripper_controller'}
        results.append(check('1a controllers active', want <= set(act), str(sorted(act))))
        results.append(check('1b cube on pick table', np.linalg.norm(cube0 - [2.0, -1.0, 0.715]) < 0.005, str(np.round(cube0, 4))))
        results.append(check('1c robot at spawn, TCP ground truth present', t.tcp is not None, str(np.round(t.p(t.tcp), 3))))
    if 2 in which:
        closed = t.fingers_ramp(0.04, 0.016)
        opened = t.fingers_ramp(0.016, 0.04)
        results.append(check('2 gripper close/open', all(abs(c - 0.016) < 1e-3 for c in closed) and all(abs(o - 0.04) < 1e-3 for o in opened),
                             f'closed={np.round(closed, 4)} open={np.round(opened, 4)}'))
    if 3 in which:
        q_ready = t.q().copy()
        t.tcp_to(cube0 + [0, 0, grip_dz], 'pre-grasp')
        e = t.tcp_to(cube0, 'grasp pose')
        ok, ev = t.call(t.grasp_cli)
        results.append(check('3a grasp succeeds', ok, f"err_call={ev.get('err_call_mm')} mm err_decision={ev.get('err_decision_mm')} mm "
                                                     f"decision-call={ev['t_decision'] - ev['t_call']:.3f} s" if 't_decision' in ev else str(ev)))
        t.tcp_to(cube0 + [0, 0, grip_dz], 'lift')
        zlift = t.p(t.cube)[2] - cube0[2]
        results.append(check('3b cube lifted with the gripper', zlift > 0.10, f'dz={zlift * 1e3:.0f} mm'))
        rel0 = t.p(t.cube) - t.p(t.tcp)
        c_before = t.p(t.cube).copy()
        t.drive(1.0)
        moved = t.p(t.cube) - c_before
        rel1 = t.p(t.cube) - t.p(t.tcp)
        results.append(check('3c base drives 1 m, cube moves with the gripper', abs(moved[0] - 1.0) < 0.1 and np.linalg.norm(rel1 - rel0) < 0.01,
                             f'cube moved {np.round(moved, 3)}, TCP-cube offset change {np.linalg.norm(rel1 - rel0) * 1e3:.1f} mm'))
    if 4 in which:
        t.drive(1.0)
        tray = np.array([4.0, -1.0, TRAY_FLOOR_TOP + CUBE_H / 2 + 0.005])
        t.tcp_to(tray + [0, 0, grip_dz], 'above tray')
        t.tcp_to(tray, 'lowered into tray')
        ok, ev = t.call(t.release_cli)
        t.wait(1.5)
        c = t.p(t.cube)
        in_tray = abs(c[0] - 4.0) < 0.14 and abs(c[1] + 1.0) < 0.14 and TRAY_FLOOR_TOP < c[2] < TRAY_FLOOR_TOP + 0.03
        results.append(check('4 release -> cube in the tray', ok and in_tray, f'cube={np.round(c, 4)} detached={ev.get("detached")}'))
        t.tcp_to(tray + [0, 0, grip_dz], 'retract')
    if 5 in which:
        # put the cube back on the pick table, return to the pick position, aim 3 cm off
        subprocess.run([sys.executable, '-c',
                        "from gz.transport13 import Node;from gz.msgs10.pose_pb2 import Pose;from gz.msgs10.boolean_pb2 import Boolean;"
                        "n=Node();p=Pose();p.name='cube';p.position.x,p.position.y,p.position.z=2.0,-1.0,0.7155;p.orientation.w=1.0;"
                        "print(n.request('/world/motm_task/set_pose',p,Pose,Boolean,3000))"], capture_output=True)
        t.wait(1.0)
        t.drive(-2.0)
        cube1 = t.p(t.cube).copy()
        t.tcp_to(cube1 + [0.03, 0, grip_dz], 'pre-grasp (3 cm off)')
        t.tcp_to(cube1 + [0.03, 0, 0], 'grasp pose (3 cm off)')
        ok, ev = t.call(t.grasp_cli)
        t.wait(0.5)
        t.tcp_to(cube1 + [0.03, 0, grip_dz], 'lift')
        moved = np.linalg.norm(t.p(t.cube) - cube1)
        results.append(check('5 negative: TCP 3 cm off -> grasp fails, cube stays', (not ok) and moved < 0.003,
                             f"err_decision={ev.get('err_decision_mm')} mm success={ok} cube moved {moved * 1e3:.1f} mm"))
        ok2, ev2 = t.call(t.release_cli)
        t.wait(1.5)                                        # the service returns at the end of the ramp; the servo lags ~0.2 s
        results.append(check('5b release after failed grasp reopens the fingers', ok2 and all(abs(t.js[f] - 0.04) < 2e-3 for f in FING),
                             f"fingers={[round(t.js[f], 4) for f in FING]}"))
    if 7 in which:
        # second grasp of the same object: the DetachableJoint plugin already exists -> its attach topic is used
        cube1 = t.p(t.cube).copy()
        t.tcp_to(cube1 + [0, 0, grip_dz], 'pre-grasp')
        t.tcp_to(cube1, 'grasp pose')
        n_ev = len(t.events)
        ok, ev = t.call(t.grasp_cli)
        results.append(check('7a re-grasp of the same object succeeds', ok, f"err_decision={ev.get('err_decision_mm')} mm note={ev.get('note')}"))
        t.tcp_to(cube1 + [0, 0, grip_dz], 'lift')
        results.append(check('7b cube follows the gripper after re-attach', t.p(t.cube)[2] - cube1[2] > 0.10, f'dz={(t.p(t.cube)[2] - cube1[2]) * 1e3:.0f} mm'))
        t.tcp_to(cube1, 'lower')
        ok2, ev2 = t.call(t.release_cli)
        t.wait(1.0)
        results.append(check('7c release puts the cube back down', ok2 and np.linalg.norm(t.p(t.cube) - cube1) < 0.01, f'cube={np.round(t.p(t.cube), 4)}'))
        t.tcp_to(cube1 + [0, 0, grip_dz], 'retract')
    if 6 in which:
        print('--- /grasp_events:')
        for e in t.events:
            print('   ', json.dumps(e))
        g = [e for e in t.events if e['event'] == 'grasp']
        r = [e for e in t.events if e['event'] == 'release']
        keys_g = {'t_call', 'err_call_mm', 't_decision', 'err_decision_mm', 'success'}
        keys_r = {'t_call', 't_decision', 'success'}
        results.append(check('6 events logged with all fields', len(g) >= 1 and len(r) >= 1 and all(keys_g <= set(e) for e in g) and all(keys_r <= set(e) for e in r),
                             f'{len(g)} grasp + {len(r)} release events'))
        if len(g) >= 2:
            results.append(check('6b success flag follows the decision-time error',
                                 all(e['success'] == (e['err_decision_mm'] <= e['tolerance_mm']) for e in g), ''))
    print(f"\nSUMMARY: {sum(results)}/{len(results)} checks passed")
    return all(results)


def main():
    which = [int(a) for a in sys.argv[1:]] or [1, 2, 3, 4, 5, 7, 6]
    rclpy.init()
    t = Tester()
    th = threading.Thread(target=rclpy.spin, args=(t,), daemon=True)
    th.start()
    t.ready()
    t.grasp_cli.wait_for_service(10.0)
    ok = run_tests(t, which)
    t.arm_stop()
    sys.stdout.flush()
    os._exit(0 if ok else 1)        # avoid the rclpy spin-thread teardown abort


if __name__ == '__main__':
    main()
