from setuptools import setup

package_name = 'motm_task'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/interface_layout.yaml']),
    ],
    install_requires=['setuptools', 'pyyaml', 'numpy'],
    zip_safe=True,
    maintainer='erdem',
    maintainer_email='132347228+erdembahadir@users.noreply.github.com',
    description='Task support for the motm sim',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'gt_pose_relay = motm_task.gt_pose_relay:main',
            'grasp_manager = motm_task.grasp_manager:main',
            'stepped_grasp = motm_task.stepped_grasp:main',
            'task_tests = motm_task.task_tests:main',
            'interface_selftest = motm_task.interface_selftest:main',
            'lockstep_sync = motm_task.lockstep_sync:main',
            'dummy_controller = motm_task.dummy_controller:main',
            'task_manager = motm_task.task_manager:main',
            'demo_markers = motm_task.demo_markers:main',
            'demo_run = motm_task.demo_run:main',
            'demo_run_simulink = motm_task.demo_run:main_simulink',
            'demo_tf_hold = motm_task.demo_tf_hold:main',
            'task_test_controller = motm_task.task_test_controller:main',
        ],
    },
)
