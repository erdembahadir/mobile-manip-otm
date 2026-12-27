function L = motm_interface_layout()
%MOTM_INTERFACE_LAYOUT  Controller <-> ROS interface layout (version 1).
%   GENERATED from src/motm_task/config/interface_layout.yaml by gen_interface_layout.py -- DO NOT EDIT.
%   L.state / L.cmd: .n, .names, .units, .frames, .idx (struct name -> 1-based MATLAB index);
%   L.enums.phase / L.enums.gripper_state: struct name -> value.
L.version = 1;
L.state_topic = '/motm/control_state';
L.cmd_topic = '/motm/control_cmd';
L.state.n = 31;
L.state.names = {'version', 'k', 't', 'base_x', 'base_y', 'base_theta', 'base_v', 'base_omega', 'q1', 'q2', 'q3', 'q4', 'q5', 'q6', 'qd1', 'qd2', 'qd3', 'qd4', 'qd5', 'qd6', 'obj_x', 'obj_y', 'obj_z', 'obj_yaw', 'phase', 'target_x', 'target_y', 'target_z', 'target_yaw', 'vF', 'gripper_state'};
L.state.units = {'-', '-', 's', 'm', 'm', 'rad', 'm/s', 'rad/s', 'rad', 'rad', 'rad', 'rad', 'rad', 'rad', 'rad/s', 'rad/s', 'rad/s', 'rad/s', 'rad/s', 'rad/s', 'm', 'm', 'm', 'rad', '-', 'm', 'm', 'm', 'rad', 'm/s', '-'};
L.state.frames = {'-', '-', '-', 'odom', 'odom', 'odom', 'base', 'base', 'joint', 'joint', 'joint', 'joint', 'joint', 'joint', 'joint', 'joint', 'joint', 'joint', 'joint', 'joint', 'odom', 'odom', 'odom', 'odom', '-', 'odom', 'odom', 'odom', 'odom', 'base', '-'};
L.state.idx = struct('version', 1, 'k', 2, 't', 3, 'base_x', 4, 'base_y', 5, 'base_theta', 6, 'base_v', 7, 'base_omega', 8, 'q1', 9, 'q2', 10, 'q3', 11, 'q4', 12, 'q5', 13, 'q6', 14, 'qd1', 15, 'qd2', 16, 'qd3', 17, 'qd4', 18, 'qd5', 19, 'qd6', 20, 'obj_x', 21, 'obj_y', 22, 'obj_z', 23, 'obj_yaw', 24, 'phase', 25, 'target_x', 26, 'target_y', 27, 'target_z', 28, 'target_yaw', 29, 'vF', 30, 'gripper_state', 31);
L.cmd.n = 10;
L.cmd.names = {'version', 'k', 'v', 'omega', 'qd1', 'qd2', 'qd3', 'qd4', 'qd5', 'qd6'};
L.cmd.units = {'-', '-', 'm/s', 'rad/s', 'rad/s', 'rad/s', 'rad/s', 'rad/s', 'rad/s', 'rad/s'};
L.cmd.frames = {'-', '-', 'base', 'base', 'joint', 'joint', 'joint', 'joint', 'joint', 'joint'};
L.cmd.idx = struct('version', 1, 'k', 2, 'v', 3, 'omega', 4, 'qd1', 5, 'qd2', 6, 'qd3', 7, 'qd4', 8, 'qd5', 9, 'qd6', 10);
L.enums.phase = struct('IDLE', 0, 'APPROACH', 1, 'REACH', 2, 'GRASP', 3, 'CARRY', 4, 'PLACE', 5, 'DONE', 6, 'FAIL', 7);
L.enums.gripper_state = struct('open', 0, 'closing', 1, 'closed_attached', 2);
L.enums.gripper_event = struct('none', 0, 'grasp_ok', 1, 'grasp_rejected', 2, 'release_done', 3);
end
