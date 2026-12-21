#!/usr/bin/env python3
"""学習済みポリシー (SmolVLA) でロボットを動かす. アドミッタンス制御は効いたまま.

ロボット・ゲームパッド・FSR・手先カメラ (scara_gamepad.launch.py) と scara_policy をまとめて起動する。

    ros2 launch my_scara_force_control_calculator scara_policy.launch.py \\
        policy_path:=$HOME/jazzy_ws/outputs/train/smolvla_scara_sampler/261220/020000/pretrained_model
    # 予測だけ見る (ロボットはゲームパッドで動かす)
    ... dry_run:=true
    # ロボット側は起動済みで、ポリシーだけ起動し直す
    ... with_robot:=false

操作: L2 + SELECT で基本姿勢へ -> R1 で開始 -> L2 を押している間だけ動く -> R1 で停止
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_dir = get_package_share_directory('my_scara_force_control_calculator')
    L = LaunchConfiguration
    args = [
        DeclareLaunchArgument('policy_path', description='チェックポイントの pretrained_model ディレクトリ'),
        DeclareLaunchArgument('single_task', default_value='Press the key 5 on the sampler',
                              description='タスク文。学習データと同じ文にする'),
        DeclareLaunchArgument('device', default_value='cuda:0'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='true: 予測を ~/dry_run_reference に出すだけで、ロボットは動かさない'),
        DeclareLaunchArgument('policy_params',
                              default_value=os.path.join(pkg_dir, 'config', 'policy.yaml')),
        DeclareLaunchArgument('with_robot', default_value='true',
                              description='false: scara_policy だけ起動 (ロボット側は別に起動済み)'),
    ]
    # scara_gamepad.launch.py に渡す引数。既定値はデータ収集の手順 (docs/data_collection.md) に合わせる。
    # stretch やアドミッタンスを収集時と変えると、ポリシーが見たことのない動きになる
    robot = {
        'use_mock': 'false', 'force_source': 'fsr', 'use_camera': 'true',
        'stretch_per_joint': '[10,10,10,12]', 'max_velocity_deg_s': '30.0',
        'port': '/dev/ttyICS', 'fsr_port': '/dev/ttyACM0', 'use_rviz': 'true',
    }
    args += [DeclareLaunchArgument(k, default_value=v, description='scara_gamepad.launch.py の引数')
             for k, v in robot.items()]
    return LaunchDescription(args + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_dir, 'launch', 'scara_gamepad.launch.py')),
            launch_arguments={k: L(k) for k in robot}.items(),
            condition=IfCondition(L('with_robot'))),
        Node(
            package='my_scara_force_control_calculator', executable='scara_policy',
            name='scara_policy', output='screen',
            parameters=[L('policy_params'), {
                'policy_path': ParameterValue(L('policy_path'), value_type=str),
                'single_task': ParameterValue(L('single_task'), value_type=str),
                'device': ParameterValue(L('device'), value_type=str),
                'dry_run': ParameterValue(L('dry_run'), value_type=bool),
            }]),
    ])
