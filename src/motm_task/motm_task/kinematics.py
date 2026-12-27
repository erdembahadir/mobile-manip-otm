"""Rotation/pose helpers and the TM5S + platform kinematics (FK/IK) from the xacro-expanded URDF."""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from scipy.optimize import least_squares

ARM = [f'tm_joint_{i}' for i in range(1, 7)]


def rpy_T(xyz, rpy):
    x, y, z = xyz
    a, b, c = rpy
    Rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    Ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    Rz = np.array([[np.cos(c), -np.sin(c), 0], [np.sin(c), np.cos(c), 0], [0, 0, 1]])
    M = np.eye(4)
    M[:3, :3] = Rz @ Ry @ Rx
    M[:3, 3] = xyz
    return M


def quat_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose_T(p):
    T = np.eye(4)
    T[:3, :3] = quat_R((p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w))
    T[:3, 3] = (p.pose.position.x, p.pose.position.y, p.pose.position.z)
    return T


def rotvec(R):
    c = (np.trace(R) - 1) / 2
    ang = math.acos(max(-1.0, min(1.0, c)))
    if ang < 1e-9:
        return np.zeros(3)
    ax = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * math.sin(ang))
    return ax * ang


class Kin:
    """tm_base -> tcp forward kinematics + numeric IK, from the xacro-expanded URDF."""
    def __init__(self):
        path = get_package_share_directory('motm_description') + '/urdf/motm.urdf.xacro'
        root = ET.fromstring(xacro.process_file(path).toxml())
        J = {j.find('child').get('link'): j for j in root.findall('joint')}
        chain, link = [], 'tcp'
        while link != 'tm_base':
            chain.append(J[link])
            link = J[link].find('parent').get('link')
        self.chain = chain[::-1]
        self.fixed, self.names, self.lim = [], [], []
        for j in self.chain:
            o = j.find('origin')
            self.fixed.append(rpy_T([float(v) for v in o.get('xyz').split()], [float(v) for v in o.get('rpy').split()]))
            if j.get('type') == 'revolute':
                l = j.find('limit')
                self.names.append(j.get('name'))
                self.lim.append((float(l.get('lower')), float(l.get('upper'))))
        assert self.names == ARM, self.names
        self.lo = np.array([l[0] for l in self.lim]) + 0.02
        self.hi = np.array([l[1] for l in self.lim]) - 0.02

    def fk(self, q):
        M, k = np.eye(4), 0
        for j, F in zip(self.chain, self.fixed):
            M = M @ F
            if j.get('type') == 'revolute':
                c, s = np.cos(q[k]), np.sin(q[k])
                R = np.eye(4)
                R[:2, :2] = [[c, -s], [s, c]]
                M = M @ R
                k += 1
        return M

    def ik(self, T_base_tcp, q_seed, tries=40):
        def res(q):
            T = self.fk(q)
            return np.r_[(T[:3, 3] - T_base_tcp[:3, 3]) * 10.0, rotvec(T_base_tcp[:3, :3].T @ T[:3, :3])]
        rng = np.random.default_rng(1)
        best = None
        for i in range(tries):
            x0 = np.clip(q_seed if i == 0 else q_seed + rng.normal(0, 0.8, 6), self.lo, self.hi)
            s = least_squares(res, x0, bounds=(self.lo, self.hi))
            if s.cost < 1e-10:
                d = np.linalg.norm(s.x - q_seed)
                if best is None or d < best[0]:
                    best = (d, s.x)
        if best is None:
            raise RuntimeError('IK failed')
        return best[1]


def platform_params():
    p = os.path.join(get_package_share_directory('motm_description'), 'config', 'platform_params.yaml')
    with open(p) as f:
        return yaml.safe_load(f)


def T_base_armbase(P=None):
    """base_footprint -> tm_base (arm mounted on the cart top surface)."""
    P = P or platform_params()
    cx, cy = P['cart_offset_xy']
    mx, my, mz = P['arm_mount_xyz']
    return rpy_T([cx + mx, cy + my, P['cart_top_z'] + mz], [0, 0, P['arm_mount_yaw']])
