from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'my_scara_force_control_calculator'


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools', 'numpy', 'pyserial'],
    zip_safe=True,
    maintainer='gomi-kuzu',
    maintainer_email='gomi-kuzu@users.noreply.github.com',
    description='Cartesian teleop and admittance control for the 4-axis SCARA',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'scara_cartesian_controller = '
            'my_scara_force_control_calculator.cartesian_controller_node:main',
            'scara_joy_teleop = my_scara_force_control_calculator.joy_teleop_node:main',
            'fsr_force_sensor = my_scara_force_control_calculator.fsr_sensor_node:main',
            'scara_bag_recorder = my_scara_force_control_calculator.bag_recorder_node:main',
            'scara_rosbag_to_lerobot = my_scara_force_control_calculator.rosbag_to_lerobot:main',
            'scara_policy = my_scara_force_control_calculator.policy_node:main',
            'scara_sequencer = my_scara_force_control_calculator.sequencer_node:main',
        ],
    },
)
