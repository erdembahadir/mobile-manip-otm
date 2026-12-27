#!/usr/bin/env python3
"""Architecture figure (SVG + PNG): Gazebo <-> lockstep_sync <-> task_manager / stepped_grasp <-> Simulink harness <-> controller slot (K1..K5)."""
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

out = sys.argv[1]            # path without extension
fig, ax = plt.subplots(figsize=(16, 8.2)); ax.set_xlim(0, 160); ax.set_ylim(0, 82); ax.axis('off')
plt.rcParams['font.family'] = 'DejaVu Sans'


def box(x, y, w, h, title, lines, fc, ec='#333333', tfs=11.5, fs=9):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.4,rounding_size=1.5', fc=fc, ec=ec, lw=1.4))
    ax.text(x + w / 2, y + h - 2.2, title, ha='center', va='top', fontsize=tfs, fontweight='bold')
    ax.text(x + w / 2, y + h - 6.2, '\n'.join(lines), ha='center', va='top', fontsize=fs, linespacing=1.45)


def arrow(p, q, text='', dy=1.6, both=False, color='#1f4e79', ls='-', dx=0.0, fs=8.5):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle='<|-|>' if both else '-|>', mutation_scale=16, lw=1.8, color=color, linestyle=ls))
    if text:
        ax.text((p[0] + q[0]) / 2 + dx, (p[1] + q[1]) / 2 + dy, text, ha='center', va='bottom', fontsize=fs, color=color)


box(2, 44, 32, 30, 'Gazebo Harmonic', ['headless, paused', 'physics 1 ms (DART)', 'gz_ros2_control: diff_drive,', 'arm velocity, gripper', 'ground-truth poses'], '#e8f1fa')
box(54, 44, 34, 30, 'lockstep_sync', ['20 x 1 ms physics = 0.02 s step', 'builds the state (odom, perception:', 'rate / noise / delay)', 'applies cmd, clamps + counts', 'waits for the controller'], '#fdf2d9')
box(108, 44, 34, 30, 'Simulink harness', ['motm_harness.slx, fixed step 0.02 s', 'MATLAB System blocks over motm.Link', '(ROS 2 MATLAB API)', 'wall-time log, stops on', 'DONE / FAIL / abort'], '#f4e6f7')
box(54, 6, 34, 24, 'task_manager + stepped_grasp', ['phases IDLE..DONE/FAIL, targets,', '/task/result; grasp decision', '(<= 10 mm), DetachableJoint'], '#eaf5e4', tfs=10.5)
ax.add_patch(FancyBboxPatch((100, 4), 58, 28, boxstyle='round,pad=0.4,rounding_size=1.5', fc='#fff', ec='#7a3b8f', lw=2.0, linestyle='--'))
ax.text(129, 30, 'Controller slot (drop-in model, fixed ports)', ha='center', va='top', fontsize=11, fontweight='bold', color='#7a3b8f')
stages = ['1 Kinematics\n(FK, Jacobian)', '2 Reference\nand error', '3 Control law\n(K-specific)', '4 Saturation\nand clamps']
xs = [102 + i * 13.8 for i in range(4)]
for i, (x, s_) in enumerate(zip(xs, stages)):
    ax.add_patch(FancyBboxPatch((x, 14), 11, 10, boxstyle='round,pad=0.2,rounding_size=0.8', fc='#ffd9d9' if i == 2 else '#f4e6f7', ec='#7a3b8f', lw=1.2))
    ax.text(x + 5.5, 19, s_, ha='center', va='center', fontsize=8)
    if i < 3: ax.annotate('', xy=(xs[i + 1] - 0.2, 19), xytext=(x + 11.3, 19), arrowprops=dict(arrowstyle='-|>', color='#7a3b8f', lw=1.3))
ax.text(129, 9, 'K1 PID | K2 pseudo-inverse + null space | K3 reactive QP\nK4 LTV MPC | K5 sliding mode      (k_ref = template)', ha='center', va='center', fontsize=8.3, color='#7a3b8f')
arrow((34.8, 66), (53.4, 66), 'joint_states,\nodom, poses')
arrow((53.4, 52), (34.8, 52), 'wheel / arm / gripper\ncommands', dy=-7)
arrow((88.6, 66), (107.4, 66), '/motm/control_state\n(31 floats)')
arrow((107.4, 52), (88.6, 52), '/motm/control_cmd\n(10 floats)', dy=-7)
arrow((66, 30.6), (66, 43.4), '', color='#2e6b2e')
arrow((76, 43.4), (76, 30.6), '', color='#1f4e79')
ax.text(64.5, 37, '/task/status,\n/gripper/step_ack', fontsize=8, ha='right', va='center', color='#2e6b2e')
ax.text(77.5, 37, '/motm/task_input', fontsize=8, ha='left', va='center', color='#1f4e79')
arrow((125, 43.4), (125, 33), 'state_vec / cmd', dy=-0.5, dx=11, both=True, color='#7a3b8f')
ax.text(2, 22, 'Identical for K1..K5: Gazebo, task logic,\ngrasp referee, metrics.\nOnly the controller slot changes.', fontsize=9.5, va='center', ha='left',
        bbox=dict(boxstyle='round', fc='#fffbe6', ec='#bbb'))
ax.text(80, 79.5, 'Reactive on-the-move pick and place: lockstep simulation architecture', ha='center', fontsize=14, fontweight='bold')
fig.savefig(out + '.svg', bbox_inches='tight'); fig.savefig(out + '.png', dpi=170, bbox_inches='tight')
print('wrote', out)
