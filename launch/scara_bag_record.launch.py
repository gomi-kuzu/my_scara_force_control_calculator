#!/usr/bin/env python3
"""学習データの記録 (scara_bag_recorder) を起動する.

scara_gamepad.launch.py (ロボット・ゲームパッド・カメラ) とは別のターミナルで起動する。

    ros2 launch my_scara_force_control_calculator scara_bag_record.launch.py \\
        single_task:="Press the key 5 on the sampler" \\
        sampler_model:="EP-1320" sampler_position_mm:="178,6"

記録の開始/停止: ゲームパッドの ○、または
    ros2 service call /scara_bag_recorder/toggle_episode std_srvs/srv/Trigger
直前のエピソードの成否: △ (成功) / × (失敗)、または mark_last_success / mark_last_failure
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    L = LaunchConfiguration
    text_args = {
        'output_root': (str(Path.home() / 'scara_bags'), '保存先'),
        'session_name': ('', '空なら起動時刻 (session_YYYYmmdd_HHMMSS)。既存の名前なら追記'),
        'single_task': ('', 'タスク文 (SmolVLA に与える指示)。途中で ros2 param set でも変えられる'),
        'operator': ('', '操作者 (任意。公開するデータなら個人名は避ける)'),
        'location': ('', '場所 (任意)'),
        'note': ('', 'メモ (任意)'),
        'sampler_model': ('EP-1320', 'サンプラーの機種'),
        'sampler_position_mm': ('', 'base_link でのキー面の中心 "x,y" [mm]'),
        'camera_mount': ('', '手先カメラの取り付け (例: 棒の上 20 mm, 下向き 15 deg)'),
        'lighting': ('', '照明 (例: 天井 LED + 斜め上からデスクライト)'),
    }
    args = [DeclareLaunchArgument(k, default_value=v, description=d)
            for k, (v, d) in text_args.items()]
    args.append(DeclareLaunchArgument(
        'include_host_info', default_value='false',
        description='true でホスト名・ユーザー名も software.json に残す'))

    params = {k: ParameterValue(L(k), value_type=str) for k in text_args}
    params['include_host_info'] = ParameterValue(L('include_host_info'), value_type=bool)
    recorder = Node(
        package='my_scara_force_control_calculator', executable='scara_bag_recorder',
        name='scara_bag_recorder', output='screen', parameters=[params],
    )
    return LaunchDescription(args + [recorder])
