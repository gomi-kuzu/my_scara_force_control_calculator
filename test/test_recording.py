from pathlib import Path

import yaml

from my_scara_force_control_calculator.recording_metadata import (
    DEFAULT_TOPICS, bag_topic_summary, build_signal_spec, hash_bag_dir, software_snapshot)


def test_every_default_topic_is_described():
    spec = build_signal_spec()
    assert set(DEFAULT_TOPICS) <= set(spec['topics'])


def test_host_info_is_excluded_by_default():
    snap = software_snapshot()
    assert 'hostname' not in snap and 'user' not in snap
    assert 'hostname' in software_snapshot(include_host=True)


def test_bag_summary_and_hash(tmp_path: Path):
    (tmp_path / 'a.mcap').write_bytes(b'x')
    meta = {'rosbag2_bagfile_information': {
        'duration': {'nanoseconds': 2_000_000_000},
        'topics_with_message_count': [
            {'topic_metadata': {'name': '/scara/joint_states', 'type': 'sensor_msgs/msg/JointState'},
             'message_count': 100}]}}
    (tmp_path / 'metadata.yaml').write_text(yaml.safe_dump(meta))
    s = bag_topic_summary(tmp_path, 0.0)
    assert s['/scara/joint_states'] == {'type': 'sensor_msgs/msg/JointState', 'count': 100, 'rate_hz': 50.0}
    assert set(hash_bag_dir(tmp_path)) == {'a.mcap', 'metadata.yaml'}


def test_mark_while_recording_does_not_crash(tmp_path: Path):
    """記録中に △ (成否) を押して失敗応答 → 停止後に成功応答、で落ちないこと.

    以前は info / warn を同じ呼び出し箇所で切り替えていて、
    rclpy の "Logger severity cannot be changed between calls" で落ちていた.
    """
    import rclpy
    from rclpy.parameter import Parameter
    from std_srvs.srv import Trigger

    from my_scara_force_control_calculator.bag_recorder_node import BagRecorderNode

    rclpy.init()
    try:
        node = BagRecorderNode(parameter_overrides=[
            Parameter('output_root', value=str(tmp_path)),
            Parameter('session_name', value='s'),
            Parameter('single_task', value='test'),
            Parameter('param_nodes', value=['']),
            Parameter('git_packages', value=['']),
            Parameter('urdf_path', value=''),
        ])
        ep = tmp_path / 's' / 'episode_000000'
        ep.mkdir()
        (ep / 'episode.yaml').write_text('outcome: unlabeled\n')
        node._last_dir = ep

        node._proc = object()       # 記録中のふり
        rs = node._srv_mark(Trigger.Response(), 'success')
        assert not rs.success
        node._proc = None
        rs = node._srv_mark(Trigger.Response(), 'success')
        assert rs.success
        node._proc = object()
        assert not node._srv_mark(Trigger.Response(), 'failure').success
        node._proc = None
        assert yaml.safe_load((ep / 'episode.yaml').read_text())['outcome'] == 'success'
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_header_type_detection():
    from my_scara_force_control_calculator.recording_metadata import _header_msg_class
    assert _header_msg_class('sensor_msgs/msg/JointState') is not None
    assert _header_msg_class('sensor_msgs/msg/CompressedImage') is not None
    assert _header_msg_class('std_msgs/msg/Bool') is None
    assert _header_msg_class('no_such/msg/Type') is None
