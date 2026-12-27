"""Demo only (Terminal 1): keep the last robot pose visible in RViz while the sim is paused.

/tf is volatile and silent while lockstep waits for the controller, so an RViz started after the pause (or a restarted one)
sees no transforms and draws the model red. This node passively caches the latest transform of every /tf pair and, only when
/tf has been silent for `stale_s` wall seconds, re-publishes the cache (restamped to the newest cached stamp: the sim is paused,
so the pose really is frozen). Everything is read-only for the simulation; lockstep_sync / task_manager do not use /tf.
It stops as soon as a transform newer than the held stamp arrives (the sim runs again)."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from tf2_msgs.msg import TFMessage


def _ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class TfHold(Node):
    def __init__(self):
        super().__init__('demo_tf_hold')
        self.stale_s = self.declare_parameter('stale_s', 1.0).value
        self.period_s = self.declare_parameter('period_s', 0.5).value
        self.cache = {}                 # (parent, child) -> TransformStamped (latest)
        self.hold_ns = None             # stamp of the held pose while we are publishing it
        self.last_rx = self.get_clock().now()
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(TFMessage, '/tf', qos)
        self.create_subscription(TFMessage, '/tf', self.on_tf, qos)
        self.create_timer(self.period_s, self.tick, clock=rclpy.clock.Clock())    # wall-clock timer (sim time stands still)
        self._wall_rx = self._wall()

    @staticmethod
    def _wall():
        import time
        return time.monotonic()

    def on_tf(self, msg):
        for t in msg.transforms:
            ns = _ns(t.header.stamp)
            if self.hold_ns is not None:
                if ns <= self.hold_ns:      # our own republished message (or older): ignore, it must not look like a live sim
                    continue
                self.hold_ns = None         # newer data: the sim runs again
            self._wall_rx = self._wall()
            key = (t.header.frame_id, t.child_frame_id)
            old = self.cache.get(key)
            if old is None or ns >= _ns(old.header.stamp):
                self.cache[key] = t

    def tick(self):
        if not self.cache or self._wall() - self._wall_rx < self.stale_s:
            return
        newest = max((t.header.stamp for t in self.cache.values()), key=_ns)
        self.hold_ns = _ns(newest)
        out = []
        for t in self.cache.values():
            t.header.stamp = newest
            out.append(t)
        self.pub.publish(TFMessage(transforms=out))


def main():
    rclpy.init()
    n = TfHold()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
