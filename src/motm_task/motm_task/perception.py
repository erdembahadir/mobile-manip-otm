"""Robot-relative perception of the object / target with noise, rate and delay hooks (models come later).

Frame convention (docs/interface.md):  p_odom = T_odom_base * T_base_world * p_world
  T_odom_base   odometry estimate of the base pose (what the controller also sees in the state vector)
  T_base_world  inverse of the TRUE base pose in the world (Gazebo ground truth)
  p_world       ground-truth pose of the object (or target) in the world frame
i.e. a robot-mounted sensor measures the object relative to the base, and the controller gets that measurement
expressed through its own odometry estimate: odometry drift therefore shifts the perceived object, as on a real robot.

Hooks (noise and delay default off; the sensor rate defaults to the nominal 30 Hz):
  noise_pos_std [m], noise_yaw_std [rad]  Gaussian noise added to the robot-relative measurement (seeded, deterministic)
  rate_hz                                 default 30 Hz: sample-and-hold between samples, driven by the sim time `t` passed to
                                          update() (deterministic in lockstep); 0 = measure at every update (debug option)
  delay_s                                 the measurement sampled at t is delivered at t + delay_s
"""
import math

import numpy as np


def yaw_of(T):
    return math.atan2(T[1, 0], T[0, 0])


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def T_from_xyz_yaw(x, y, z, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    T = np.eye(4)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T[:3, 3] = (x, y, z)
    return T


class Perception:
    def __init__(self, noise_pos_std=0.0, noise_yaw_std=0.0, rate_hz=30.0, delay_s=0.0, seed=0, delay_steps=0):
        self.noise_pos_std = float(noise_pos_std)
        self.noise_yaw_std = float(noise_yaw_std)
        self.period = 1.0 / rate_hz if rate_hz > 0 else 0.0
        self.delay = float(delay_s)
        self.rng = np.random.default_rng(seed)
        self.next_sample = -math.inf
        self.queue = []                 # (t_available, (x, y, z, yaw)) in sample order
        self.current = None
        self.delay_steps = int(delay_steps)   # extra whole update calls (control steps) of delay
        self.steps_q = []

    def resample_now(self):
        """Drop the held/queued measurements: the next update() takes a fresh sample (used when the commanded target switches)."""
        self.next_sample = -math.inf
        self.queue.clear()
        self.steps_q.clear()

    def measure(self, T_odom_base, T_world_base_true, p_world_xyz_yaw):
        """Instantaneous measurement in odom: (x, y, z, yaw)."""
        x, y, z, yaw = p_world_xyz_yaw
        T_base_world = np.linalg.inv(T_world_base_true)
        p_base = T_base_world @ T_from_xyz_yaw(x, y, z, yaw)          # object pose relative to the true base
        if self.noise_pos_std > 0.0:
            p_base[:3, 3] += self.rng.normal(0.0, self.noise_pos_std, 3)
        if self.noise_yaw_std > 0.0:
            p_base = p_base @ T_from_xyz_yaw(0, 0, 0, self.rng.normal(0.0, self.noise_yaw_std))
        p_odom = T_odom_base @ p_base
        return (p_odom[0, 3], p_odom[1, 3], p_odom[2, 3], wrap(yaw_of(p_odom)))

    def update(self, t, T_odom_base, T_world_base_true, p_world_xyz_yaw):
        """Call once per state update with the current sim time; returns the measurement the controller may see
        (None until the first sample has been delivered)."""
        if self.period == 0.0 or t >= self.next_sample - 1e-9:
            self.queue.append((t + self.delay, self.measure(T_odom_base, T_world_base_true, p_world_xyz_yaw)))
            if self.period > 0.0:
                self.next_sample = (self.next_sample + self.period) if math.isfinite(self.next_sample) else t + self.period
                while self.next_sample <= t - 1e-9:                  # never accumulate a backlog
                    self.next_sample += self.period
        while self.queue and self.queue[0][0] <= t + 1e-9:
            self.current = self.queue.pop(0)[1]
        if self.delay_steps > 0:
            self.steps_q.append(self.current)
            while len(self.steps_q) > self.delay_steps + 1:
                self.steps_q.pop(0)
            return self.steps_q[0] if len(self.steps_q) == self.delay_steps + 1 else None
        return self.current
