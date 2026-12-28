#!/usr/bin/env python3
"""ゲームパッド操作 + アドミッタンス制御 + SCARA ドライバ をまとめて起動.

    # 実機なし (mock + RViz), 外力なし
    ros2 launch my_scara_force_control_calculator scara_gamepad.launch.py use_mock:=true
    # L1 で疑似外力を入れてアドミッタンスを試す
    ros2 launch my_scara_force_control_calculator scara_gamepad.launch.py use_mock:=true force_source:=gamepad
    # 実機 + FSR
    ros2 launch my_scara_force_control_calculator scara_gamepad.launch.py force_source:=fsr fsr_port:=/dev/ttyACM0
    # 手先カメラも起動 (my_scara_robo_controller の config/wrist_camera.yaml の設定を入れてから配信)
    ros2 launch my_scara_force_control_calculator scara_gamepad.launch.py force_source:=fsr use_camera:=true

force_source: none (外力なし) / gamepad (L1 で疑似外力) / fsr (Arduino + FSR)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_dir = get_package_share_directory('my_scara_force_control_calculator')
    driver_dir = get_package_share_directory('my_scara_robo_controller')
    leader_dir = get_package_share_directory('three_d_mouse_leader')
    default_urdf = os.path.join(
        leader_dir, 'urdf', 'my_4dof_scara', 'urdf', 'my_4dof_scara.urdf')
    cfg = lambda name: os.path.join(pkg_dir, 'config', name)  # noqa: E731
    L = LaunchConfiguration

    args = [
        DeclareLaunchArgument('use_mock', default_value='false',
                              description='true: 実機の代わりに mock_servo_node を使う'),
        DeclareLaunchArgument('force_source', default_value='none',
                              description='none / gamepad (L1 で疑似外力) / fsr'),
        DeclareLaunchArgument('port', default_value='/dev/ttyICS', description='ICS のポート'),
        DeclareLaunchArgument('fsr_port', default_value='/dev/ttyACM0', description='Arduino のポート'),
        DeclareLaunchArgument('urdf_path', default_value=default_urdf),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('joy_device_id', default_value='0'),
        DeclareLaunchArgument('deadman_latch', default_value='false',
                              description='true: L2 を 1 回押すとデッドマンを保持、もう一度押すと解除'),
        DeclareLaunchArgument('max_velocity_deg_s', default_value='30.0',
                              description='関節速度の上限 [deg/s] (制御ノードとドライバの両方)'),
        DeclareLaunchArgument('stretch', default_value='40'),
        DeclareLaunchArgument('stretch_per_joint', default_value='[-2]'),
        DeclareLaunchArgument('hold_deadband_pulse', default_value='0'),
        DeclareLaunchArgument('init_joint_positions', default_value='73,71.5,-1.5,0',
                              description='mock 時の初期角 [deg]'),
        DeclareLaunchArgument('controller_params', default_value=cfg('controller.yaml')),
        DeclareLaunchArgument('gamepad_params', default_value=cfg('gamepad.yaml')),
        DeclareLaunchArgument('fsr_params', default_value=cfg('fsr.yaml')),
        DeclareLaunchArgument('use_camera', default_value='false',
                              description='true: 手先カメラを起動 (/scara/camera/wrist/image_raw/compressed)'),
        DeclareLaunchArgument('camera_params', default_value=os.path.join(
            driver_dir, 'config', 'wrist_camera.yaml')),
    ]

    force_is = lambda v: IfCondition(PythonExpression(  # noqa: E731
        ['"', L('force_source'), f'" == "{v}"']))

    joy = Node(
        package='joy', executable='game_controller_node', name='game_controller_node',
        parameters=[{'device_id': ParameterValue(L('joy_device_id'), value_type=int),
                     'autorepeat_rate': 20.0}],
        output='screen',
    )
    teleop = Node(
        package='my_scara_force_control_calculator', executable='scara_joy_teleop',
        name='scara_joy_teleop', output='screen',
        parameters=[L('gamepad_params'), {
            'fake_force_enabled': ParameterValue(
                PythonExpression(['"', L('force_source'), '" == "gamepad"']), value_type=bool),
            'deadman_latch': ParameterValue(L('deadman_latch'), value_type=bool)}],
    )
    controller = Node(
        package='my_scara_force_control_calculator', executable='scara_cartesian_controller',
        name='scara_cartesian_controller', output='screen',
        parameters=[L('controller_params'), {
            'urdf_path': L('urdf_path'),
            'max_joint_velocity_deg_s': ParameterValue(L('max_velocity_deg_s'), value_type=float),
        }],
    )
    fsr = Node(
        package='my_scara_force_control_calculator', executable='fsr_force_sensor',
        name='fsr_force_sensor', output='screen',
        parameters=[L('fsr_params'), {'port': L('fsr_port')}],
        condition=force_is('fsr'),
    )

    camera = Node(
        package='my_scara_robo_controller', executable='scara_camera',
        name='wrist_camera', output='screen', parameters=[L('camera_params')],
        condition=IfCondition(L('use_camera')),
    )

    driver = GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(driver_dir, 'launch', 'my_scara_robo_controller.launch.py')),
        launch_arguments={
            'port': L('port'),
            'max_velocity_deg_s': L('max_velocity_deg_s'),
            'stretch': L('stretch'),
            'stretch_per_joint': L('stretch_per_joint'),
            'hold_deadband_pulse': L('hold_deadband_pulse'),
            'use_rviz': 'false',
        }.items(),
    )], scoped=True, condition=UnlessCondition(L('use_mock')))

    mock = Node(
        package='three_d_mouse_leader', executable='mock_servo_node', name='mock_servo_node',
        output='screen',
        parameters=[{
            'init_joint_positions': L('init_joint_positions'),
            'joint_state_topic': '/scara/joint_states',
            'joint_command_topic': '/scara/joint_commands',
            'feedback_unit_mode': 'rad',
            'joint_names_cmd': 'J1,J2,J3,J4',
        }],
        condition=IfCondition(L('use_mock')),
    )

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': ParameterValue(
            Command(['cat ', L('urdf_path')]), value_type=str)}],
        remappings=[('/joint_states', '/scara/joint_states')],
    )
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', os.path.join(pkg_dir, 'rviz', 'scara_force_control.rviz')],
        condition=IfCondition(L('use_rviz')),
    )

    return LaunchDescription(args + [joy, teleop, controller, fsr, camera, driver, mock, rsp, rviz])
