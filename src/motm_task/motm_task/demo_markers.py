"""RViz markers for the demo: TCP, PERCEIVED object, PERCEIVED target and the task phase, all in the odom frame (from /motm/control_state)."""
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import ColorRGBA, Float64MultiArray
from visualization_msgs.msg import Marker, MarkerArray

from motm_task import interface as I
from motm_task.kinematics import Kin, T_base_armbase, platform_params
from motm_task.perception import T_from_xyz_yaw

PHASE_NAME = {v: k for k, v in I.PHASE.items()}


class Markers(Node):
    def __init__(self):
        super().__init__('demo_markers')
        self.kin, self.T_ab = Kin(), T_base_armbase(platform_params())
        self.pub = self.create_publisher(MarkerArray, '/demo/markers', 10)
        self.create_subscription(Float64MultiArray, I.LAYOUT['state_topic'], self.cb, 10)

    def mk(self, i, ns, typ, p, size, rgba, text=''):
        m = Marker()
        m.header.frame_id = 'odom'
        m.ns, m.id, m.type, m.action = ns, i, typ, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(x) for x in p)
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = float(size)
        m.color = ColorRGBA(r=float(rgba[0]), g=float(rgba[1]), b=float(rgba[2]), a=float(rgba[3]))
        m.text = text
        return m

    def cb(self, msg):
        s = I.unpack_state(list(msg.data))
        T_ob = T_from_xyz_yaw(s['base_x'], s['base_y'], 0.0, s['base_theta'])
        tcp = (T_ob @ self.T_ab @ self.kin.fk([s[f'q{i}'] for i in range(1, 7)]))[:3, 3]
        ma = MarkerArray()
        ma.markers.append(self.mk(0, 'tcp', Marker.SPHERE, tcp, 0.04, (1.0, 0.9, 0.0, 1.0)))
        obj = (s['obj_x'], s['obj_y'], s['obj_z'])
        if any(obj):
            ma.markers.append(self.mk(1, 'perceived_object', Marker.CUBE, obj, 0.035, (1.0, 0.1, 0.1, 0.6)))
        tgt = (s['target_x'], s['target_y'], s['target_z'])
        if any(tgt):
            ma.markers.append(self.mk(2, 'perceived_target', Marker.SPHERE, tgt, 0.07, (0.1, 1.0, 0.2, 0.5)))
        txt = f'{PHASE_NAME.get(int(s["phase"]), "?")}  t={s["t"]:.2f}s  k={int(s["k"])}  gripper={int(s["gripper_state"])}'
        ma.markers.append(self.mk(3, 'phase', Marker.TEXT_VIEW_FACING, (s['base_x'], s['base_y'], 1.6), 0.12, (1, 1, 1, 1), txt))
        self.pub.publish(ma)


def main():
    rclpy.init()
    rclpy.spin(Markers())
