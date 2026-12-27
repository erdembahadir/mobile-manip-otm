#!/usr/bin/env python3
"""Replay a recorded state stream (task_result_collect .full) through the PYTHON test controller (open loop) and save its commands:
   the reference for the Simulink port.   usage: replay_python_controller.py <in.full> <out.json>"""
import json
import sys
import rclpy
from std_msgs.msg import Float64MultiArray
from motm_task.task_test_controller import Ctl

rclpy.init()
c = Ctl()
cmds = []
c.pub = type('P', (), {'publish': lambda self, m: cmds.append(list(m.data))})()
for s in json.load(open(sys.argv[1])):
    c.cb(Float64MultiArray(data=s))
json.dump(cmds, open(sys.argv[2], 'w'))
print(len(cmds), 'commands')
