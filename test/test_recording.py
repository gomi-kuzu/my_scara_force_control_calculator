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
