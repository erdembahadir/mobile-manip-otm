"""Terminal 1 of the demo: Gazebo GUI + lockstep_sync + task_manager + stepped_grasp (robot spawned at (0, 0)).
Lockstep waits until a controller connects (terminal 3).   ros2 launch motm_bringup demo_sim.launch.py [vF:=0.3] [fail:=true]"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


PATTERNS = 'lockstep_sync|task_manager|stepped_grasp|task_test_controller|demo_run|gz sim|ros_gz_bridge|gz_ros2_control'


def _leftovers():
    import subprocess
    me = {str(os.getpid()), str(os.getppid())}
    out = subprocess.run(['pgrep', '-af', PATTERNS], capture_output=True, text=True).stdout.splitlines()
    return [l for l in out if l.split(None, 1)[0] not in me and 'pgrep' not in l and 'demo_sim.launch' not in l and 'ros2 launch' not in l
            and os.path.basename(l.split(None, 2)[1]) not in ('bash', 'zsh', 'sh', 'tmux', 'ssh')]   # ignore shell wrappers that merely mention the names


def _setup(context):
    left = _leftovers()
    if left:
        msg = ('\n=== LEFTOVER demo/sim processes found; refusing to start (they would answer as another controller / sim): ===\n'
               + '\n'.join('  ' + l[:150] for l in left)
               + '\nClean up with:  pkill -f \'' + PATTERNS + '\'   then launch again.\n')
        print(msg, flush=True)
        raise RuntimeError('leftover processes, see list above')
    bringup = get_package_share_directory('motm_bringup')
    fail = LaunchConfiguration('fail').perform(context).lower() in ('true', '1')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'sim.launch.py')),
        launch_arguments={
            'headless': LaunchConfiguration('headless').perform(context),
            'controller_interface': 'true', 'lockstep': 'true', 'task_manager': 'true',
            'world': os.path.join(bringup, 'worlds', 'motm_task.sdf'),
            'x': '0.0', 'y': '0.0', 'yaw': '0.0',
            'vF': LaunchConfiguration('vF').perform(context),
            'test_offset_x': '0.015' if fail else '0.0',
        }.items()),
        Node(package='motm_task', executable='demo_tf_hold', output='screen', parameters=[{'use_sim_time': False}])]   # demo only: keeps the paused pose visible in RViz


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('vF', default_value='0.3', description='forward speed [m/s] (e.g. 0.2 or 0.3)'),
        DeclareLaunchArgument('fail', default_value='false', description='true: rejected-grasp case (controller aims 15 mm off the cube)'),
        DeclareLaunchArgument('headless', default_value='false', description='true: no Gazebo GUI (tests)'),
        OpaqueFunction(function=_setup),
    ])
