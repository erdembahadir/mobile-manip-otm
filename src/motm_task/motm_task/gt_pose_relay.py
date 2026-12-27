"""Relay Gazebo ground-truth poses (bridged as tf2_msgs/TFMessage) to geometry_msgs/PoseStamped in frame "world".

Gazebo's PosePublisher gives the model pose in the world frame and link poses relative to the model;
this node composes them so every output is a world-frame pose.

  /model/cube/pose (TFMessage, from ros_gz_bridge)  -> /object_pose  (cube model pose)
  /model/motm/pose (TFMessage, from ros_gz_bridge)  -> /tcp_pose     (link "tcp" of the robot)
                                                    -> /base_pose    (the robot model = base_footprint)

Both are Gazebo world-frame poses (not odometry), stamped with sim time.
"""
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


class GtPoseRelay(Node):
    def __init__(self):
        super().__init__('gt_pose_relay')
        self.declare_parameter('object_child', 'cube')
        self.declare_parameter('tcp_child', 'tcp')
        self.obj_name = self.get_parameter('object_child').value
        self.tcp_name = self.get_parameter('tcp_child').value
        self.obj_pub = self.create_publisher(PoseStamped, '/object_pose', 10)
        self.tcp_pub = self.create_publisher(PoseStamped, '/tcp_pose', 10)
        self.base_pub = self.create_publisher(PoseStamped, '/base_pose', 10)
        self.create_subscription(TFMessage, '/model/cube/pose', lambda m: self._relay(m, self.obj_name, self.obj_pub, 'cube'), 10)
        self.create_subscription(TFMessage, '/model/motm/pose', self._on_robot, 10)

    def _on_robot(self, m):
        self._relay(m, self.tcp_name, self.tcp_pub, 'motm')
        self._relay(m, 'motm', self.base_pub, 'motm')

    @staticmethod
    def _leaf(name):
        return name.split('/')[-1].split('::')[-1]

    @staticmethod
    def _qmul(a, b):
        return (a[3]*b[0] + a[0]*b[3] + a[1]*b[2] - a[2]*b[1],
                a[3]*b[1] - a[0]*b[2] + a[1]*b[3] + a[2]*b[0],
                a[3]*b[2] + a[0]*b[1] - a[1]*b[0] + a[2]*b[3],
                a[3]*b[3] - a[0]*b[0] - a[1]*b[1] - a[2]*b[2])

    @classmethod
    def _rot(cls, q, v):
        r = cls._qmul(cls._qmul(q, (v[0], v[1], v[2], 0.0)), (-q[0], -q[1], -q[2], q[3]))
        return r[0], r[1], r[2]

    def _relay(self, msg, want, pub, model):
        """want: leaf name of the link/model to publish; model: leaf name of the model owning it."""
        model_tf = link_tf = None
        for t in msg.transforms:
            leaf = self._leaf(t.child_frame_id)
            if leaf == model and self._leaf(t.header.frame_id) != model:
                model_tf = t          # model pose, parent = world
            if leaf == want:
                link_tf = t
        if link_tf is None:
            return
        tr, ro = link_tf.transform.translation, link_tf.transform.rotation
        pos, quat = (tr.x, tr.y, tr.z), (ro.x, ro.y, ro.z, ro.w)
        if self._leaf(link_tf.header.frame_id) == model and want != model:   # link relative to model -> compose
            if model_tf is None:
                return
            mt, mr = model_tf.transform.translation, model_tf.transform.rotation
            mq = (mr.x, mr.y, mr.z, mr.w)
            rp = self._rot(mq, pos)
            pos = (mt.x + rp[0], mt.y + rp[1], mt.z + rp[2])
            quat = self._qmul(mq, quat)
        p = PoseStamped()
        p.header.stamp = link_tf.header.stamp
        p.header.frame_id = 'world'
        p.pose.position.x, p.pose.position.y, p.pose.position.z = pos
        p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w = quat
        pub.publish(p)


def main():
    rclpy.init()
    node = GtPoseRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
