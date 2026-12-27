"""Terminal 2 of the demo: RViz (demo.rviz) + the marker node (TCP, perceived object/target, phase).   ros2 launch motm_bringup demo_rviz.launch.py"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('motm_bringup'), 'rviz', 'demo.rviz')
    return LaunchDescription([
        Node(package='motm_task', executable='demo_markers', output='screen', parameters=[{'use_sim_time': True}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', cfg], parameters=[{'use_sim_time': True}], output='screen'),
    ])
