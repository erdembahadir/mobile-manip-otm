"""Gazebo Harmonic + ros2_control bringup of the Omron LD-90x + cart + TM5S."""
import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _spawner(name, after=None):
    node = Node(
        package='controller_manager', executable='spawner',
        arguments=[name, '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '60',
                   '--switch-timeout', '30', '--service-call-timeout', '30'] +
        (['--controller-ros-args',
          '-r /diff_drive_controller/cmd_vel:=/cmd_vel '
          '-r /diff_drive_controller/odom:=/odom'] if name == 'diff_drive_controller' else []),
        parameters=[{'use_sim_time': True}], output='screen')
    return node


def _setup(context):
    desc = get_package_share_directory('motm_description')
    bringup = get_package_share_directory('motm_bringup')
    interface = LaunchConfiguration('controller_interface').perform(context).lower() in ('true', '1')
    lockstep = LaunchConfiguration('lockstep').perform(context).lower() in ('true', '1')
    task_manager = LaunchConfiguration('task_manager').perform(context).lower() in ('true', '1')
    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1')

    # controllers.yaml with wheel geometry taken from platform_params.yaml
    with open(os.path.join(desc, 'config', 'platform_params.yaml')) as f:
        P = yaml.safe_load(f)
    with open(os.path.join(bringup, 'config', 'controllers.yaml')) as f:
        ctrl = yaml.safe_load(f)
    dd = ctrl['diff_drive_controller']['ros__parameters']
    dd['wheel_separation'] = float(P['ld_wheel_separation'])
    dd['wheel_radius'] = float(P['ld_wheel_radius'])
    if interface and lockstep:
        dd['publish_rate'] = 100.0     # a fresh odometry sample at every controller update (lockstep samples the last one)
    fd, ctrl_path = tempfile.mkstemp(prefix='motm_controllers_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(ctrl, f)

    robot_description = xacro.process_file(
        os.path.join(desc, 'urdf', 'motm.urdf.xacro'),
        mappings={'controllers_file': ctrl_path, 'video_cams': LaunchConfiguration('video_cams').perform(context)}).toxml()

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
               output='screen')

    world = LaunchConfiguration('world').perform(context) or os.path.join(
        bringup, 'worlds', 'flat_ground.sdf')
    # lockstep: Gazebo starts PAUSED, lockstep_sync steps it; otherwise it runs freely
    gz_args = ('' if (interface and lockstep) else '-r ') + '-v 2 ' + world
    if headless:
        gz_args = '-s --headless-rendering ' + gz_args
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    create = Node(package='ros_gz_sim', executable='create',
                  arguments=['-topic', 'robot_description', '-name', 'motm',
                             '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                             '-z', '0.01', '-Y', LaunchConfiguration('yaw')],
                  output='screen')
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                             # ground-truth poses (only present in worlds that publish them, e.g. motm_task.sdf)
                             '/model/cube/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                             '/model/motm/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                             # DetachableJoint topics of the grasp manager (one set per object)
                             '/motm/grasp/cube/attach@std_msgs/msg/Empty]gz.msgs.Empty',
                             '/motm/grasp/cube/detach@std_msgs/msg/Empty]gz.msgs.Empty',
                             '/motm/grasp/cube/state@std_msgs/msg/String[gz.msgs.StringMsg'],
                  parameters=[{'use_sim_time': True}], output='screen')

    jsb = _spawner('joint_state_broadcaster')
    ddc = _spawner('diff_drive_controller')
    arm = _spawner('arm_velocity_controller')
    grip = _spawner('gripper_controller')
    chain = [] if (interface and lockstep) else [
        RegisterEventHandler(OnProcessExit(target_action=create, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[ddc])),
        RegisterEventHandler(OnProcessExit(target_action=ddc, on_exit=[arm])),
        RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=[grip])),
    ]
    relay = Node(package='motm_task', executable='gt_pose_relay', output='screen',
                 parameters=[{'use_sim_time': False}],   # uses the message stamps only; avoids processing the 1 kHz /clock
                 condition=IfCondition(LaunchConfiguration('task')))
    stepped = interface and lockstep and task_manager
    perc = LaunchConfiguration('perception_params').perform(context)
    perc_files = [perc] if perc else []
    grasp = Node(package='motm_task', executable='stepped_grasp' if stepped else 'grasp_manager', output='screen',
                 parameters=[{'use_sim_time': not stepped,
                              'world_name': LaunchConfiguration('world_name'),
                              'finger_open': float(P['gripper']['open_position']),
                              'finger_closed': float(P['gripper']['closed_position'])}],
                 condition=IfCondition(LaunchConfiguration('task')))
    sync = Node(package='motm_task', executable='lockstep_sync', output='screen',
                parameters=[{'use_sim_time': not lockstep, 'lockstep': lockstep, 'world_name': LaunchConfiguration('world_name'),
                             'expect_task_status': task_manager, 'stop_after_end_steps': 25 if task_manager else 0, 'publish_task_input': task_manager,
                             'expect_gripper_ack': stepped,
                             'wheel_radius': float(P['ld_wheel_radius']), 'wheel_separation': float(P['ld_wheel_separation']),
                             'control_period': float(LaunchConfiguration('control_period').perform(context))}] +
                           perc_files + ([LaunchConfiguration('lockstep_params').perform(context)]
                                         if LaunchConfiguration('lockstep_params').perform(context) else []),
                condition=IfCondition(LaunchConfiguration('controller_interface')))
    tm = Node(package='motm_task', executable='task_manager', output='screen',
              parameters=[{'use_sim_time': False, 'gripper_mode': 'stepped' if lockstep else 'services',
                          'vF': float(LaunchConfiguration('vF').perform(context)),
                          'test_offset_x': float(LaunchConfiguration('test_offset_x').perform(context))}] + perc_files +
                         ([LaunchConfiguration('task_params').perform(context)] if LaunchConfiguration('task_params').perform(context) else []),
              condition=IfCondition(LaunchConfiguration('controller_interface')))
    return [rsp, gz, bridge, create, relay, grasp, sync] + ([tm] if task_manager else []) + chain


def generate_launch_description():
    # Gazebo resolves package://<pkg>/... (-> model://<pkg>/...) from <prefix>/share entries.
    res = [AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
           os.path.dirname(get_package_share_directory(p)))
           for p in ('motm_description', 'tm_description')]
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='true: run gz server only (no GUI)'),
        DeclareLaunchArgument('world', default_value='',
                              description='SDF world file (default: worlds/flat_ground.sdf)'),
        DeclareLaunchArgument('video_cams', default_value='false',
                              description='add the robot-fixed camera sensors for the video (use with worlds/motm_task_video.sdf)'),
        DeclareLaunchArgument('x', default_value='0.0', description='robot spawn x [m]'),
        DeclareLaunchArgument('y', default_value='0.0', description='robot spawn y [m]'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='robot spawn yaw [rad]'),
        DeclareLaunchArgument('controller_interface', default_value='false',
                              description='start lockstep_sync (/motm/control_state <-> /motm/control_cmd)'),
        DeclareLaunchArgument('lockstep', default_value='true',
                              description='with controller_interface: true = Gazebo paused + stepped by lockstep_sync, false = free running'),
        DeclareLaunchArgument('task_manager', default_value='false',
                              description='with controller_interface: start the task state machine (phases, targets, /task/result)'),
        DeclareLaunchArgument('perception_params', default_value='',
                              description='yaml with perception_* parameters (use /**: ros__parameters:) shared by lockstep_sync and task_manager'),
        DeclareLaunchArgument('vF', default_value='0.3', description='forward speed of the task [m/s] (task_manager)'),
        DeclareLaunchArgument('test_offset_x', default_value='0.0',
                              description='TEST ONLY: the scripted test controller aims this far off the object in x (rejected-grasp demo)'),
        DeclareLaunchArgument('task_params', default_value='', description='optional yaml with task_manager parameters'),
        DeclareLaunchArgument('control_period', default_value='0.02', description='lockstep control period [s]'),
        DeclareLaunchArgument('lockstep_params', default_value='', description='optional yaml with lockstep_sync parameters'),
        DeclareLaunchArgument('world_name', default_value='motm_task',
                              description='name of the Gazebo world (for /world/<name>/... services)'),
        DeclareLaunchArgument('task', default_value='true',
                              description='start the task nodes (ground-truth relay, grasp manager)'),
        *res,
        OpaqueFunction(function=_setup),
    ])
