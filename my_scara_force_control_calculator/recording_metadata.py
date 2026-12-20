"""収集データのメタデータ (意味の定義とプロヴェナンス).

1. signal spec: 記録する各トピックが「何を・どの単位/座標系で」表しているかの唯一の定義。
   単位・座標系・並び・意味を変えたら SIGNAL_SPEC_VERSION を上げる (古い raw は古い spec で読む)。
2. プロヴェナンス: git の状態、ライブラリの版、ファイルのハッシュ。

ROS に依存しない (変換スクリプトからも import できるように)。
参考: lekiwi_ros2_teleop の lekiwi_metadata.py / docs/data_pipeline.md
"""

from __future__ import annotations

import hashlib
import os
import platform
import socket
import subprocess
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional

# 1.0.0: 初版 (2026-12-20)
SIGNAL_SPEC_VERSION = '1.0.0'

JOINTS = ['J1', 'J2', 'J3', 'J4']
CTRL = '/scara_cartesian_controller'

DEFAULT_TOPICS: List[str] = [
    '/scara/joint_states',
    '/scara/joint_commands',
    f'{CTRL}/reference_joint_states',
    f'{CTRL}/reference_pose',
    f'{CTRL}/command_pose',
    f'{CTRL}/admittance_offset',
    f'{CTRL}/force_base',
    '/scara/cmd_twist',
    '/scara/home_request',
    '/scara/tool_force',
    '/fsr_force_sensor/raw',
    '/joy',
    '/scara/camera/wrist/image_raw/compressed',
    '/robot_description',
]


def build_signal_spec() -> Dict[str, Any]:
    """記録トピックの意味. 学習・再生・評価のコードはここを読み、値を決め打ちしない."""
    joint_note = ('J1..J4 の順。rad。符号は URDF の関節軸に従う (J1/J3/J4 は軸 -z / J4 はチルト)。'
                  '0 rad = サーボ 7500 pulse。可動範囲は URDF の limit (robot_description に記録)')
    return {
        'spec_version': SIGNAL_SPEC_VERSION,
        'robot': {
            'name': 'my_4dof_scara',
            'joints': JOINTS,
            'description': '水平 3 軸 (J1-J3) + 手先チルト (J4) の SCARA。上下 (Z) 軸はない',
            'servos': 'KRS-2552HV x4 (ICS 3.5), ID J1=8, J2=10, J3=12, J4=14',
            'tool': '手先の棒 (tool0)。先端の FSR で tool0 の -Y 方向に押される力を測る',
            'frames': {
                'base_link': 'ロボットのベース。x 前、y 左、z 上',
                'tool0': '手先。+y が棒の向き (yaw 0 で base の +x)',
            },
        },
        'topics': {
            '/scara/joint_states': {
                'type': 'sensor_msgs/JointState', 'field': 'position', 'unit': 'rad',
                'meaning': '実測の関節角 (サーボの返信)。ドライバが 50 Hz で配信',
                'note': joint_note + '。トルク ON 後は「送った指令への返信」なので遅れ・たわみを含む',
                'candidate_for': 'observation.state',
            },
            '/scara/joint_commands': {
                'type': 'sensor_msgs/JointState', 'field': 'position', 'unit': 'rad',
                'meaning': 'サーボへの関節指令 = IK(x_ref + e, q4)。アドミッタンスのずれ e を含む',
                'note': joint_note + '。デプロイ時はアドミッタンスがもう一度足されるので、action には不向き',
            },
            f'{CTRL}/reference_joint_states': {
                'type': 'sensor_msgs/JointState', 'field': 'position', 'unit': 'rad',
                'meaning': '操作の目標 IK(x_ref, q4)。アドミッタンスのずれ e を含まない',
                'note': joint_note,
                'candidate_for': 'action (推奨: デプロイ時に同じアドミッタンスを通す前提)',
            },
            f'{CTRL}/reference_pose': {
                'type': 'geometry_msgs/PoseStamped', 'frame': 'base_link', 'unit': 'm, quaternion',
                'meaning': '操作の目標 x_ref (tool0 の x, y, yaw)。z は常に 0。J4 は含まない',
            },
            f'{CTRL}/command_pose': {
                'type': 'geometry_msgs/PoseStamped', 'frame': 'base_link', 'unit': 'm, quaternion',
                'meaning': 'FK(関節指令) = x_ref + e (実際に送った手先の目標)',
            },
            f'{CTRL}/admittance_offset': {
                'type': 'geometry_msgs/Vector3Stamped', 'frame': 'base_link', 'unit': 'm',
                'meaning': 'アドミッタンスのずれ e (x, y)。z は 0',
            },
            f'{CTRL}/force_base': {
                'type': 'geometry_msgs/Vector3Stamped', 'frame': 'base_link', 'unit': 'N',
                'meaning': 'アドミッタンスに入れた外力 (base 座標の水平成分, 不感帯処理後)',
            },
            '/scara/cmd_twist': {
                'type': 'geometry_msgs/TwistStamped', 'frame': 'base_link',
                'fields': {'twist.linear.x': 'm/s', 'twist.linear.y': 'm/s',
                           'twist.angular.z': 'yaw rate rad/s', 'twist.angular.y': 'J4 tilt rate rad/s'},
                'meaning': 'ゲームパッドの手先速度指令 (操作者の生の入力)',
            },
            '/scara/home_request': {
                'type': 'std_msgs/Bool', 'meaning': 'True の間 基本姿勢へ戻る',
                'note': 'header なし (時刻は bag の受信時刻)',
            },
            '/scara/tool_force': {
                'type': 'geometry_msgs/WrenchStamped', 'frame': 'tool0', 'unit': 'N',
                'meaning': 'FSR の力 (校正・LPF・不感帯の後)。押されると force.y が負',
            },
            '/fsr_force_sensor/raw': {
                'type': 'std_msgs/Int32', 'unit': 'Arduino AD 値 0-1023 (ゼロ点補正前)',
                'meaning': 'FSR の生値 (校正をやり直すため)', 'note': 'header なし',
            },
            '/joy': {
                'type': 'sensor_msgs/Joy',
                'meaning': 'game_controller_node の生入力 (SDL 標準配置)。割り当ては gamepad.yaml',
            },
            '/scara/camera/wrist/image_raw/compressed': {
                'type': 'sensor_msgs/CompressedImage', 'encoding_on_wire': 'jpeg',
                'shape_hw': [480, 640], 'channels': 3,
                'meaning': '手先カメラ。カメラの MJPG をそのまま記録 (再エンコードなし)',
                'note': '露出・WB・ピントは params/wrist_camera.yaml (カメラノードのパラメータ) を参照',
                'candidate_for': 'observation.images.wrist',
            },
            '/robot_description': {
                'type': 'std_msgs/String', 'meaning': '記録時の URDF 全文 (transient local)',
            },
        },
        'timestamps': {
            'primary_source': '各メッセージの header.stamp',
            'fallback_source': 'header の無いトピック (Bool, Int32) は bag の受信時刻',
            'clock_domain': '記録 PC の system clock (全ノード同一 PC)',
        },
    }


# ── プロヴェナンス ────────────────────────────────────────────────────────
def _run(cmd: List[str], cwd: Optional[Path] = None, timeout: float = 5.0) -> Optional[str]:
    try:
        out = subprocess.check_output(cmd, cwd=str(cwd) if cwd else None,
                                      stderr=subprocess.DEVNULL, timeout=timeout)
        return out.decode('utf-8', errors='replace').strip()
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired, FileNotFoundError, OSError):
        return None


def git_info(repo_dir: Path) -> Dict[str, Any]:
    """repo_dir の git の状態. dirty なら git diff HEAD の全文も返す."""
    repo_dir = Path(repo_dir)
    commit = _run(['git', 'rev-parse', 'HEAD'], repo_dir)
    status = _run(['git', 'status', '--porcelain'], repo_dir)
    dirty = bool(status) if status is not None else None
    return {
        'repo': repo_dir.name,
        'commit': commit,
        'branch': _run(['git', 'rev-parse', '--abbrev-ref', 'HEAD'], repo_dir),
        'origin': _run(['git', 'config', '--get', 'remote.origin.url'], repo_dir),
        'dirty': dirty,
        'untracked': [ln[3:] for ln in (status or '').splitlines() if ln.startswith('??')],
        'diff': (_run(['git', 'diff', 'HEAD'], repo_dir) or '') if dirty else '',
    }


def find_repo(start: Path) -> Optional[Path]:
    for cand in [start, *start.parents]:
        if (cand / '.git').exists():
            return cand
    return None


def package_source_dir(package: str) -> Optional[Path]:
    """インストール先から src のパッケージディレクトリを推定する (colcon の標準レイアウト)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory(package)).resolve()
    except Exception:  # noqa: BLE001
        return None
    # <ws>/install/<pkg>/share/<pkg> -> <ws>/src/<pkg>
    ws = share.parents[3] if len(share.parents) > 3 else None
    cand = ws / 'src' / package if ws else None
    return cand if cand and cand.is_dir() else None


def software_snapshot(include_host: bool = False) -> Dict[str, Any]:
    """ライブラリの版と実行環境. include_host=False ではホスト名・ユーザー名を残さない."""
    def ver(mod):
        try:
            return getattr(__import__(mod), '__version__', None)
        except Exception:  # noqa: BLE001
            return None
    snap = {
        'python': sys.version.split()[0],
        'platform': platform.platform(),
        'ros_distro': os.environ.get('ROS_DISTRO'),
        'rmw_implementation': os.environ.get('RMW_IMPLEMENTATION'),
        'libs': {m: ver(m) for m in ('numpy', 'cv2', 'yaml', 'serial')},
    }
    if include_host:
        snap['hostname'] = socket.gethostname()
        snap['user'] = os.environ.get('USER') or os.environ.get('USERNAME')
    return snap


def hash_file(path: Path, chunk: int = 1 << 20) -> str:
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        while True:
            b = f.read(chunk)
            if not b:
                break
            h.update(b)
    return h.hexdigest()


def hash_bag_dir(bag_dir: Path) -> Dict[str, str]:
    """{相対パス: sha256} (*.mcap と metadata.yaml)."""
    bag_dir = Path(bag_dir)
    if not bag_dir.is_dir():
        return {}
    files = sorted(bag_dir.rglob('*.mcap'))
    if (bag_dir / 'metadata.yaml').exists():
        files.append(bag_dir / 'metadata.yaml')
    return {p.relative_to(bag_dir).as_posix(): hash_file(p) for p in files}


def _header_msg_class(type_name: str):
    """header (std_msgs/Header) を先頭に持つメッセージ型ならそのクラス、違えば None."""
    try:
        from rosidl_runtime_py.utilities import get_message
        cls = get_message(type_name)
        fields = cls.get_fields_and_field_types()
        return cls if fields.get('header') == 'std_msgs/Header' else None
    except Exception:  # noqa: BLE001
        return None


def bag_topic_summary(bag_dir: Path, duration_sec: float = 0.0,
                      storage_id: str = 'mcap') -> Dict[str, Any]:
    """トピックごとの型・件数・レート・記録開始からの遅れ・最大の途切れ.

    rosbag2_py で受信時刻 (bag に書かれた時刻) を読む。
    max_gap_ms は受信時刻の最大間隔。rosbag2 側の受信が詰まっただけでも大きくなる。
    header を持つ型は header.stamp (送信側が付けた時刻) の最大間隔 max_stamp_gap_ms も出す。
    こちらが小さければ、メッセージは欠けておらず、遅れてまとめて届いただけ。
    rate_hz はそのトピック自身の最初〜最後の区間で割る (記録開始直後の欠けでレートが低く出ないように)。
    rosbag2_py が使えないときは metadata.yaml の件数だけ (rate は bag 全体の長さで割る)。
    """
    bag_dir = Path(bag_dir)
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=storage_id),
               rosbag2_py.ConverterOptions('', ''))
        types = {t.name: t.type for t in r.get_all_topics_and_types()}
        start = r.get_metadata().starting_time.nanoseconds * 1e-9
        times: Dict[str, List[float]] = {t: [] for t in types}
        stamps: Dict[str, List[float]] = {t: [] for t in types}
        msg_cls = {t: _header_msg_class(ty) for t, ty in types.items()}
        while r.has_next():
            topic, data, t = r.read_next()
            times[topic].append(t * 1e-9)
            cls = msg_cls.get(topic)
            if cls is not None:
                try:
                    st = deserialize_message(data, cls).header.stamp
                    stamps[topic].append(st.sec + st.nanosec * 1e-9)
                except Exception:  # noqa: BLE001
                    msg_cls[topic] = None
        out = {}
        for name, ts in times.items():
            n = len(ts)
            gaps = [b - a for a, b in zip(ts, ts[1:])]
            out[name] = {
                'type': types[name], 'count': n,
                'rate_hz': round((n - 1) / (ts[-1] - ts[0]), 2) if n > 1 and ts[-1] > ts[0] else None,
                'first_offset_sec': round(ts[0] - start, 3) if n else None,
                'max_gap_ms': round(max(gaps) * 1000, 1) if gaps else None,
            }
            st = stamps[name]
            if msg_cls.get(name) is not None and len(st) == n and n > 1 and st[0] > 0:
                sg = [b - a for a, b in zip(st, st[1:])]
                out[name]['max_stamp_gap_ms'] = round(max(sg) * 1000, 1)
        return out
    except Exception:  # noqa: BLE001
        pass
    import yaml
    meta_path = bag_dir / 'metadata.yaml'
    if not meta_path.exists():
        return {}
    info = (yaml.safe_load(meta_path.read_text()) or {}).get('rosbag2_bagfile_information', {})
    dur = info.get('duration', {}).get('nanoseconds', 0) * 1e-9 or duration_sec
    out = {}
    for t in info.get('topics_with_message_count', []):
        md = t.get('topic_metadata', {})
        n = int(t.get('message_count', 0))
        out[md.get('name', '?')] = {'type': md.get('type'), 'count': n,
                                    'rate_hz': round(n / dur, 2) if dur > 0 else None}
    return out
