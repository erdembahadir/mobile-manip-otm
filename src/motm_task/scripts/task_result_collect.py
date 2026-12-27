#!/usr/bin/env python3
"""Save the first /task/result (JSON line) to a file and the (k, t, phase, gripper_state) of every control state to <file>.states.
usage: task_result_collect.py <out.json> <timeout_s>"""
import hashlib
import json
import struct
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64MultiArray, String

from motm_task import interface as I

out, tmo = sys.argv[1], float(sys.argv[2])
rclpy.init()
n = Node('task_result_collect')
done, rows, events = [], [], []
h = hashlib.sha256()
seen = set()
full = []
n.create_subscription(String, '/task/result', lambda m: (open(out, 'w').write(m.data), done.append(1)),
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))



def on_state(m):
    k = int(m.data[I.S['k']])
    if k in seen:                      # a state may be re-sent (late joiner): count/hash every k once
        return
    seen.add(k)
    full.append(list(m.data))
    rows.append((m.data[I.S['k']], m.data[I.S['t']], m.data[I.S['phase']], m.data[I.S['gripper_state']]))
    h.update(struct.pack(f'<{len(m.data)}d', *m.data))


n.create_subscription(Float64MultiArray, I.LAYOUT['state_topic'], on_state, 50)
cube = []
n.create_subscription(PoseStamped, '/object_pose', lambda m: cube.append([m.pose.position.x, m.pose.position.y, m.pose.position.z]), 10)
n.create_subscription(String, '/grasp_events', lambda m: events.append(json.loads(m.data)), 50)
t0 = time.time()
while not done and time.time() - t0 < tmo:
    rclpy.spin_once(n, timeout_sec=0.2)
json.dump(rows, open(out + '.states', 'w'))
json.dump(full, open(out + '.full', 'w'))
json.dump({'state_stream_sha256': h.hexdigest(), 'n_states': len(rows), 'events': events, 'cube_first': cube[0] if cube else None, 'cube_last': cube[-1] if cube else None}, open(out + '.meta', 'w'), indent=1)
print('result collected' if done else 'result TIMEOUT')
