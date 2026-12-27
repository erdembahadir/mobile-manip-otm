"""Scripted TEST controller (not one of K1-K5): an on-the-move pick and place through the real interface.

The base drives along the straight line y = y_path at v = vF (written unchanged from the state, never stopping); omega is a simple P law on the
lateral and heading error. The arm uses resolved-rate control with a damped least-squares inverse of the numerical Jacobian, position + gripper
pointing down, with a base-velocity feed-forward: the TCP velocity caused by the moving base (v, omega) is subtracted, so a static object/drop
pose is tracked in the odom frame. The target sequence is the task manager's: perceived object (descending onto it when aligned), then the
perceived drop pose above the tray (held lifted relative to the arm base until the drop pose is within reach).
"""
import json
import os

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):     # single-threaded BLAS: reproducible numerics
    os.environ[_v] = "1"

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rcl_interfaces.srv import GetParameters  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402

from motm_task import interface as I  # noqa: E402
from motm_task.kinematics import Kin, T_base_armbase, platform_params, rotvec  # noqa: E402
from motm_task.perception import T_from_xyz_yaw  # noqa: E402

P = I.PHASE
R_DOWN = np.column_stack(([0, 1, 0], [1, 0, 0], [0, 0, -1]))      # gripper pointing down, finger-opening axis along +y


class Ctl(Node):
    def __init__(self):
        super().__init__('task_test_controller')
        d = self.declare_parameter
        d('y_path', 0.0)             # m (odom): the line the base follows
        d('lift', 0.12)              # m above the object / drop pose before descending
        d('kp_pos', 4.0)
        d('kp_rot', 3.0)
        d('lam', 0.06)               # DLS damping
        d('vmax', 0.9)               # rad/s joint rate limit of this controller
        d('reach_switch', 0.85)      # m: CARRY switches from the lifted hold to the drop pose when it is this close (horizontal, arm base)
        d('k_y', 1.0)
        d('k_h', 2.0)
        d('theta_max', 0.25)
        d('stats_file', '')
        d('offset_x', float('nan'))  # TEST ONLY; NaN = ask the task manager (launch arg test_offset_x)
        g = lambda n: self.get_parameter(n).value
        self.y_path, self.lift, self.kp, self.kr, self.lam, self.vmax = (float(g(n)) for n in ('y_path', 'lift', 'kp_pos', 'kp_rot', 'lam', 'vmax'))
        self.reach_switch, self.k_y, self.k_h, self.th_max = (float(g(n)) for n in ('reach_switch', 'k_y', 'k_h', 'theta_max'))
        self.stats_file = g('stats_file')
        self.kin = Kin()
        self.T_ab = T_base_armbase(platform_params())
        self.q_ready = np.array(platform_params()['arm_ready_pose'], float)
        off = float(g('offset_x'))
        self.off_x = off if off == off else self.fetch_offset()
        self.hold_ab = None
        self.stats = {'min_manipulability': 1e9, 'joint_limit_clamps': 0, 'rate_clamps': 0, 'steps': 0, 'offset_x': self.off_x,
                      'max_tcp_err_reach_mm': 0.0}
        self.pub = self.create_publisher(Float64MultiArray, I.LAYOUT['cmd_topic'], 10)
        self.create_subscription(Float64MultiArray, I.LAYOUT['state_topic'], self.cb, 10)

    def fetch_offset(self):
        cli = self.create_client(GetParameters, '/task_manager/get_parameters')
        if not cli.wait_for_service(timeout_sec=5.0):
            return 0.0
        req = GetParameters.Request(names=['test_offset_x'])
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        try:
            return float(fut.result().values[0].double_value)
        except Exception:
            return 0.0

    # ---- kinematics ----------------------------------------------------------------------------------------------------
    def jac(self, q):
        """6x6 spatial Jacobian of the TCP in the arm-base frame (numerical)."""
        T0 = self.kin.fk(q)
        J = np.zeros((6, 6))
        eps = 1e-6
        for i in range(6):
            dq = np.array(q, float)
            dq[i] += eps
            T1 = self.kin.fk(dq)
            J[:3, i] = (T1[:3, 3] - T0[:3, 3]) / eps
            J[3:, i] = rotvec(T1[:3, :3] @ T0[:3, :3].T) / eps
        return J, T0

    def line_following(self, s):
        e_y = self.y_path - s['base_y']
        th_d = float(np.clip(self.k_y * e_y, -self.th_max, self.th_max))
        return self.k_h * (th_d - s['base_theta'])

    def cb(self, m):
        s = I.unpack_state(list(m.data))
        k, ph = int(s['k']), int(s['phase'])
        q = np.array([s[f'q{i}'] for i in range(1, 7)])
        T_ob = T_from_xyz_yaw(s['base_x'], s['base_y'], 0.0, s['base_theta'])
        T_oa = T_ob @ self.T_ab
        R_oa = T_oa[:3, :3]
        J, T_tcp = self.jac(q)
        p_ab, R_ab = T_tcp[:3, 3], T_tcp[:3, :3]
        tcp_o = (T_oa @ T_tcp)[:3, 3]
        obj = np.array([s['obj_x'], s['obj_y'], s['obj_z']])
        tgt = np.array([s['target_x'], s['target_y'], s['target_z']])
        v_cmd, omega = float(s['vF']), self.line_following(s)
        if ph in (P['DONE'], P['FAIL']):
            v_cmd, omega = 0.0, 0.0
        # ---- target in the arm-base frame, and whether it is static in odom (-> base-motion feed-forward) ----
        target_o, hold = None, False
        if ph in (P['REACH'], P['GRASP']):
            p = obj + np.array([self.off_x, 0.0, 0.0])
            dxy = np.linalg.norm(p[:2] - tcp_o[:2])
            target_o = p + np.array([0.0, 0.0, self.lift * np.clip((dxy - 0.012) / 0.06, 0.0, 1.0)])
            self.hold_ab = None
            self.stats['max_tcp_err_reach_mm'] = max(self.stats['max_tcp_err_reach_mm'], float(np.linalg.norm(tcp_o - obj)) * 1e3) if ph == P['GRASP'] else self.stats['max_tcp_err_reach_mm']
        elif ph == P['CARRY'] or ph == P['PLACE']:
            if self.hold_ab is None:
                self.hold_ab = p_ab + np.array([0.0, 0.0, self.lift])
            dist = np.linalg.norm(tgt[:2] - T_oa[:2, 3])
            if ph == P['CARRY'] and dist > self.reach_switch:
                hold = True                                                      # carry the object lifted, fixed relative to the arm base
            else:
                dxy = np.linalg.norm(tgt[:2] - tcp_o[:2])
                zoff = self.lift * np.clip((dxy - 0.02) / 0.08, 0.0, 1.0) if ph == P['CARRY'] else 0.0
                target_o = tgt + np.array([0.0, 0.0, zoff])
        qd = np.zeros(6)
        if ph in (P['IDLE'], P['APPROACH']):
            qd = 3.0 * (self.q_ready - q)
        elif ph not in (P['DONE'], P['FAIL']):
            if hold:
                p_t = self.hold_ab
                v_ff, w_ff = np.zeros(3), np.zeros(3)
            else:
                p_t = np.linalg.inv(T_oa) @ np.append(target_o, 1.0)
                p_t = p_t[:3]
                # TCP velocity caused by the moving base (odom frame), to be cancelled
                v_base = s['base_v'] * np.array([np.cos(s['base_theta']), np.sin(s['base_theta']), 0.0])
                v_base = v_base + s['base_omega'] * np.cross([0, 0, 1.0], tcp_o - np.array([s['base_x'], s['base_y'], 0.0]))
                v_ff = R_oa.T @ (-v_base)
                w_ff = R_oa.T @ np.array([0.0, 0.0, -s['base_omega']])
            R_t = R_oa.T @ R_DOWN
            e_p = p_t - p_ab
            e_r = rotvec(R_t @ R_ab.T)
            twist = np.r_[self.kp * e_p + v_ff, self.kr * e_r + w_ff]
            qd = J.T @ np.linalg.solve(J @ J.T + self.lam ** 2 * np.eye(6), twist)
            self.stats['min_manipulability'] = min(self.stats['min_manipulability'], float(np.sqrt(abs(np.linalg.det(J @ J.T)))))
        # joint limits and rate limit (counted)
        lo, hi = self.kin.lo, self.kin.hi
        for i in range(6):
            if (q[i] <= lo[i] + 0.01 and qd[i] < 0) or (q[i] >= hi[i] - 0.01 and qd[i] > 0):
                qd[i] = 0.0
                self.stats['joint_limit_clamps'] += 1
        mx = np.max(np.abs(qd))
        if mx > self.vmax:
            qd = qd * self.vmax / mx
            self.stats['rate_clamps'] += 1
        cmd = {'version': I.VERSION, 'k': k, 'v': v_cmd, 'omega': omega}
        for i in range(6):
            cmd[f'qd{i + 1}'] = qd[i]
        self.pub.publish(Float64MultiArray(data=[float(cmd[n]) for n in I.CMD_NAMES]))
        self.stats['steps'] = k
        if self.stats_file and (k % 10 == 0 or ph in (P['DONE'], P['FAIL'])):
            json.dump(self.stats, open(self.stats_file, 'w'))


def main():
    rclpy.init()
    rclpy.spin(Ctl())
