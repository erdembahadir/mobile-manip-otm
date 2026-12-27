"""RViz-only view of the full model (no Gazebo). Arm starts in the ready pose."""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node


def _setup(context):
    desc = get_package_share_directory('motm_description')
    bringup = get_package_share_directory('motm_bringup')
    with open(os.path.join(desc, 'config', 'platform_params.yaml')) as f:
        ready = yaml.safe_load(f)['arm_ready_pose']
    robot_description = xacro.process_file(
        os.path.join(desc, 'urdf', 'motm.urdf.xacro')).toxml()
    zeros = {f'tm_joint_{i + 1}': float(v) for i, v in enumerate(ready)}
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             parameters=[{'zeros': zeros}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(bringup, 'rviz', 'motm.rviz')]),
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_setup)])
