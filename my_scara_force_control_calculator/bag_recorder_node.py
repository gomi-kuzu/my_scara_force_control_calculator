"""SCARA の学習データを 1 エピソード = 1 MCAP bag で記録する.

`ros2 bag record` を子プロセスで動かし、エピソードの境界とメタデータだけを扱う
(時刻同期・特徴量の定義・LeRobot への変換は後段のオフライン処理で行う)。
lekiwi_ros2_teleop の lekiwi_bag_recorder / docs/data_pipeline.md と同じ方針:

    raw を落とさず記録 -> 意味 (signal spec) と収集時の状態 (プロヴェナンス) を必ず残す

<output_root>/<session_name>/
    session.yaml            タスク・環境・ハードウェア・signal spec
    software.json           git (各パッケージ)・ライブラリの版
    git_<repo>.diff         dirty なときの git diff HEAD
    urdf/                   記録時の URDF (と sha256 は session.yaml)
    params_session_start/   起動時の各ノードのパラメータ (ros2 param dump と同じ形式)
    episode_000000/
        bag/                rosbag2 (metadata.yaml + *.mcap)
        episode.yaml        タスク・開始/終了・成否・トピックごとの件数/レート・sha256・警告
        params/             エピソード開始時の各ノードのパラメータ

サービス (std_srvs/Trigger):
    ~/start_episode  ~/stop_episode  ~/toggle_episode
    ~/mark_last_success  ~/mark_last_failure   (直前のエピソードの成否を episode.yaml に書く)
状態: ~/recording (std_msgs/Bool, transient local)
    True になるのは、rosbag2 が全トピックを購読し終えてから (それまでの操作は記録されない)
"""

from __future__ import annotations

import json
import os
import shutil
import signal
import subprocess
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import List, Optional

import rclpy
import yaml
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from .recording_metadata import (
    DEFAULT_TOPICS, SIGNAL_SPEC_VERSION, bag_topic_summary, build_signal_spec, find_repo,
    git_info, hash_bag_dir, hash_file, package_source_dir, software_snapshot)

DEFAULT_PARAM_NODES = [
    '/scara_cartesian_controller', '/scara_joy_teleop', '/my_scara_robo_controller_node',
    '/fsr_force_sensor', '/wrist_camera', '/game_controller_node',
]
DEFAULT_PACKAGES = ['my_scara_force_control_calculator', 'my_scara_robo_controller',
                    'three_d_mouse_leader']
READY_TIMEOUT = 10.0     # [s] rosbag2 が全トピックを購読するまで待つ上限
LATE_START_WARN = 1.0    # [s] 記録開始からこれ以上遅れて最初のメッセージが来たら警告
GAP_WARN_MS = 150.0      # 主要トピックがこれ以上途切れたら警告
# 停止後の確認: これより低い平均レートなら警告 [Hz]
MIN_RATES = {
    '/scara/joint_states': 40.0,
    '/scara/joint_commands': 40.0,
    '/scara_cartesian_controller/reference_joint_states': 40.0,
    '/scara/camera/wrist/image_raw/compressed': 25.0,
}


def _now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec='seconds')


def _dump_yaml(path: Path, data) -> None:
    with path.open('w') as f:
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)


def _default_urdf() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('three_d_mouse_leader'),
                            'urdf', 'my_4dof_scara', 'urdf', 'my_4dof_scara.urdf')
    except Exception:  # noqa: BLE001
        return ''


class BagRecorderNode(Node):
    def __init__(self, **kwargs):
        super().__init__('scara_bag_recorder', **kwargs)
        p = self.declare_parameter
        p('session_name', '')
        p('output_root', str(Path.home() / 'scara_bags'))
        p('single_task', '')                 # エピソード開始時の値を使う (ros2 param set で途中変更可)
        p('robot_type', 'my_4dof_scara')
        p('target_fps', 30)
        p('topics', DEFAULT_TOPICS)
        p('storage_id', 'mcap')
        p('extra_record_args', [''])
        # 収集環境 (自由記述。個人を特定する情報は書かない)
        p('operator', '')
        p('location', '')
        p('note', '')
        p('sampler_model', '')
        p('sampler_position_mm', '')         # 例 "178,6" (base_link でのキー面の中心 x,y)
        p('camera_mount', '')                # 例 "棒の上 20 mm, 下向き 15 deg"
        p('lighting', '')
        p('urdf_path', _default_urdf())
        p('param_nodes', DEFAULT_PARAM_NODES)
        p('git_packages', DEFAULT_PACKAGES)
        p('include_host_info', False)        # true でホスト名・ユーザー名も software.json に残す

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self._topics: List[str] = [t for t in g('topics') if t]
        self._storage = g('storage_id')
        self._extra = [a for a in g('extra_record_args') if a]
        self._param_nodes = [n for n in g('param_nodes') if n]
        self._robot_type = g('robot_type')
        self._fps = int(g('target_fps'))

        root = Path(g('output_root')).expanduser().resolve()
        name = g('session_name') or datetime.now().strftime('session_%Y%m%d_%H%M%S')
        self._session_dir = root / name
        self._session_dir.mkdir(parents=True, exist_ok=True)
        self._session_uuid, created_at, old = self._load_or_new_session()

        self._write_session(name, created_at, old)
        self._write_software([pk for pk in g('git_packages') if pk], bool(g('include_host_info')))
        self._snapshot_urdf(g('urdf_path'))
        self._pclients = {}
        for node in self._param_nodes:      # 先に作っておくと、サービスの発見が間に合う
            self._param_clients(node)
        self._session_dump_timer = self.create_timer(2.0, self._session_dump_once)

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._rec_pub = self.create_publisher(Bool, '~/recording', qos)
        self._rec_pub.publish(Bool(data=False))
        for srv, cb in (('start_episode', self._srv_start), ('stop_episode', self._srv_stop),
                        ('toggle_episode', self._srv_toggle),
                        ('mark_last_success', lambda rq, rs: self._srv_mark(rs, 'success')),
                        ('mark_last_failure', lambda rq, rs: self._srv_mark(rs, 'failure'))):
            self.create_service(Trigger, f'~/{srv}', cb)

        self._lock = threading.Lock()
        self._proc: Optional[subprocess.Popen] = None
        self._ep_dir: Optional[Path] = None
        self._ep_t0: Optional[float] = None
        self._ready_after: Optional[float] = None
        self._ready_timer = None
        self._index = self._next_index()
        self._last_dir: Optional[Path] = self._episode_dir(self._index - 1) if self._index else None

        self.get_logger().info(f'セッション: {self._session_dir} (次のエピソード {self._index:06d})')
        self.get_logger().info(f'記録トピック ({len(self._topics)}): {self._topics}')
        if not g('single_task'):
            self.get_logger().warn('single_task が空です。タスク文を指定してください '
                                   '(ros2 param set /scara_bag_recorder single_task "...")')

    # ── セッション ──────────────────────────────────────────────────────
    def _load_or_new_session(self):
        path = self._session_dir / 'session.yaml'
        old = None
        if path.exists():
            try:
                old = yaml.safe_load(path.read_text()) or {}
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'既存の session.yaml を読めません ({e})。新しいセッションとして扱います')
        if old and old.get('session_uuid'):
            self.get_logger().info(f'既存のセッションに追記します (uuid={old["session_uuid"]})')
            return str(old['session_uuid']), old.get('created_at', _now_iso()), old
        return str(uuid.uuid4()), _now_iso(), None

    def _write_session(self, name, created_at, old):
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        meta = {
            'session_name': name,
            'session_uuid': self._session_uuid,
            'created_at': created_at,
            'updated_at': _now_iso(),
            'robot_type': self._robot_type,
            'target_fps': self._fps,
            'single_task_default': g('single_task'),
            'topics': self._topics,
            'storage_id': self._storage,
            'operator': g('operator'),
            'location': g('location'),
            'note': g('note'),
            'environment': {
                'sampler_model': g('sampler_model'),
                'sampler_position_mm': g('sampler_position_mm'),
                'camera_mount': g('camera_mount'),
                'lighting': g('lighting'),
            },
            'signal_spec_version': SIGNAL_SPEC_VERSION,
            'signal_spec': build_signal_spec(),
        }
        if old:
            for k in ('robot_type', 'target_fps', 'topics', 'signal_spec_version'):
                if old.get(k) is not None and old.get(k) != meta[k]:
                    self.get_logger().warn(f'追記先のセッションと {k} が違います: {old.get(k)!r} -> {meta[k]!r}')
            meta['environment_history'] = old.get('environment_history', []) + (
                [{'until': meta['updated_at'], **old.get('environment', {})}]
                if old.get('environment') != meta['environment'] else [])
        _dump_yaml(self._session_dir / 'session.yaml', meta)

    def _write_software(self, packages, include_host):
        repos = {}
        for pk in packages:
            src = package_source_dir(pk)
            repo = find_repo(src) if src else None
            if repo is None:
                repos[pk] = {'commit': None, 'note': 'git リポジトリが見つからない'}
                continue
            info = git_info(repo)
            if info.get('diff'):
                (self._session_dir / f'git_{repo.name}.diff').write_text(info['diff'])
            info['diff_file'] = f'git_{repo.name}.diff' if info.get('diff') else None
            info.pop('diff', None)
            repos[pk] = info
            if info.get('dirty'):
                self.get_logger().warn(f'{pk} に未コミットの変更があります (差分は git_{repo.name}.diff に保存)')
        with (self._session_dir / 'software.json').open('w') as f:
            json.dump({'software': software_snapshot(include_host), 'git': repos,
                       'recorded_at': _now_iso()}, f, indent=2, ensure_ascii=False)

    def _snapshot_urdf(self, urdf_path):
        if not urdf_path or not os.path.exists(urdf_path):
            self.get_logger().warn(f'URDF が見つからないので保存しません: {urdf_path!r}')
            return
        d = self._session_dir / 'urdf'
        d.mkdir(exist_ok=True)
        dst = d / Path(urdf_path).name
        shutil.copy2(urdf_path, dst)
        meta = yaml.safe_load((self._session_dir / 'session.yaml').read_text())
        meta['urdf'] = {'file': f'urdf/{dst.name}', 'sha256': hash_file(dst)}
        _dump_yaml(self._session_dir / 'session.yaml', meta)

    def _dump_params_async(self, out_dir: Path):
        """各ノードのパラメータを list/get_parameters サービスで取り、ros2 param dump と同じ形式で保存.

        CLI (ros2 param dump) を毎回起動すると重く、記録中のトピックが途切れる原因になったので、
        このノードの中から非同期に呼ぶ (サービスの応答はコールバックで受ける)。
        """
        out_dir.mkdir(parents=True, exist_ok=True)
        missing = []

        def write_missing():
            if missing:
                (out_dir / 'MISSING.txt').write_text(
                    '起動していなかった / 応答しなかったノード:\n' + '\n'.join(sorted(missing)) + '\n')

        for node in self._param_nodes:
            lc, gc = self._param_clients(node)
            if not (lc.service_is_ready() and gc.service_is_ready()):
                missing.append(node)
                continue

            def on_list(fut, node=node, gc=gc):
                try:
                    names = list(fut.result().result.names)
                except Exception:  # noqa: BLE001
                    missing.append(f'{node} (list_parameters 失敗)')
                    write_missing()
                    return
                gfut = gc.call_async(GetParameters.Request(names=names))
                gfut.add_done_callback(lambda f, node=node, names=names: on_get(f, node, names))

            def on_get(fut, node, names):
                try:
                    values = fut.result().values
                except Exception:  # noqa: BLE001
                    missing.append(f'{node} (get_parameters 失敗)')
                    write_missing()
                    return
                tree: dict = {}
                for name, v in zip(names, values):
                    d = tree
                    *parents, leaf = name.split('.')
                    for k in parents:
                        d = d.setdefault(k, {})
                    d[leaf] = parameter_value_to_python(v)
                _dump_yaml(out_dir / f'{node.strip("/").replace("/", "__")}.yaml',
                           {node: {'ros__parameters': tree}})

            lc.call_async(ListParameters.Request()).add_done_callback(on_list)
        write_missing()

    def _param_clients(self, node: str):
        if node not in self._pclients:
            n = node.rstrip('/')
            self._pclients[node] = (self.create_client(ListParameters, f'{n}/list_parameters'),
                                    self.create_client(GetParameters, f'{n}/get_parameters'))
        return self._pclients[node]

    def _session_dump_once(self):
        self._session_dump_timer.cancel()
        self._dump_params_async(self._session_dir / 'params_session_start')

    # ── エピソード ──────────────────────────────────────────────────────
    def _episode_dir(self, i: int) -> Path:
        return self._session_dir / f'episode_{i:06d}'

    def _next_index(self) -> int:
        idx = 0
        for d in self._session_dir.glob('episode_*'):
            try:
                idx = max(idx, int(d.name.split('_')[1]) + 1)
            except (IndexError, ValueError):
                pass
        return idx

    def _check_topics(self):
        graph = dict(self.get_topic_names_and_types())
        missing = [t for t in self._topics if t not in graph]
        multi = {t: graph[t] for t in self._topics if len(graph.get(t, [])) > 1}
        return missing, multi

    def _unsubscribed(self):
        """配信中なのに、まだ rosbag2 が購読していないトピック."""
        graph = dict(self.get_topic_names_and_types())
        out = []
        for t in self._topics:
            if t not in graph:
                continue
            subs = self.get_subscriptions_info_by_topic(t)
            if not any('rosbag2' in s.node_name for s in subs):
                out.append(t)
        return out

    def _check_ready(self):
        if self._proc is None or self._ready_after is not None:
            self._cancel_ready_timer()
            return
        waited = time.time() - self._ep_t0
        pending = self._unsubscribed()
        if not pending:
            self._ready_after = round(waited, 2)
            self._rec_pub.publish(Bool(data=True))
            self.get_logger().info(f'● 記録中 episode {self._index:06d} (購読完了まで {waited:.1f} s)。操作を始めてください')
            self._cancel_ready_timer()
        elif waited > READY_TIMEOUT:
            self._ready_after = round(waited, 2)
            self._rec_pub.publish(Bool(data=True))
            self.get_logger().warn(f'{READY_TIMEOUT:.0f} s 待っても購読されないトピック: {pending}。記録は続けます')
            self._cancel_ready_timer()

    def _cancel_ready_timer(self):
        if self._ready_timer is not None:
            self._ready_timer.cancel()
            self.destroy_timer(self._ready_timer)
            self._ready_timer = None

    def start(self):
        with self._lock:
            if self._proc is not None:
                return False, '記録中です'
            task = self.get_parameter('single_task').value
            ep = self._episode_dir(self._index)
            if ep.exists():
                return False, f'エピソードのディレクトリが既にあります: {ep}'
            missing, multi = self._check_topics()
            ep.mkdir(parents=True)
            _dump_yaml(ep / 'episode.yaml', {
                'session_uuid': self._session_uuid,
                'episode_index': self._index,
                'episode_uuid': str(uuid.uuid4()),
                'single_task': task,
                'robot_type': self._robot_type,
                'target_fps': self._fps,
                'signal_spec_version': SIGNAL_SPEC_VERSION,
                'start_time': _now_iso(),
                'topics': self._topics,
                'missing_topics_at_start': missing,
                'multi_type_topics_at_start': multi,
            })
            cmd = ['ros2', 'bag', 'record', '-s', self._storage, '-o', str(ep / 'bag'),
                   *self._extra, *self._topics]
            try:
                self._proc = subprocess.Popen(cmd, start_new_session=True,
                                              stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
            except FileNotFoundError as e:
                return False, f'ros2 bag record を起動できません: {e}'
            self._ep_dir, self._ep_t0 = ep, time.time()
            self._ready_after = None
            self._ready_timer = self.create_timer(0.1, self._check_ready)
            self._dump_params_async(ep / 'params')
            if missing:
                self.get_logger().warn(f'配信されていないトピック (記録されません): {missing}')
            if multi:
                self.get_logger().warn(f'型が複数あるトピック (rosbag2 が落とす): {multi}')
            if not task:
                self.get_logger().warn('single_task が空のまま記録しています')
            return True, (f'記録を準備中 episode {self._index:06d}: {task!r} '
                          '(「● 記録中」が出てから操作を始める)')

    def stop(self):
        with self._lock:
            if self._proc is None:
                return False, '記録していません'
            duration = time.time() - self._ep_t0
            try:
                os.killpg(os.getpgid(self._proc.pid), signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                self._proc.wait(timeout=15.0)
            except subprocess.TimeoutExpired:
                self.get_logger().warn('rosbag2 が 15 秒で終わらないので SIGTERM を送ります')
                try:
                    os.killpg(os.getpgid(self._proc.pid), signal.SIGTERM)
                except ProcessLookupError:
                    pass
                self._proc.wait(timeout=5.0)
            ep = self._ep_dir
            meta = yaml.safe_load((ep / 'episode.yaml').read_text()) or {}
            self._cancel_ready_timer()
            summary = bag_topic_summary(ep / 'bag', duration, self._storage)
            warnings, notes = [], []
            for t in self._topics:
                s = summary.get(t)
                if not s or s['count'] == 0:
                    warnings.append(f'{t}: 0 件')
                    continue
                if t not in MIN_RATES:
                    continue
                if s.get('rate_hz') is not None and s['rate_hz'] < MIN_RATES[t]:
                    warnings.append(f'{t}: {s["rate_hz"]} Hz (< {MIN_RATES[t]} Hz)')
                if (s.get('first_offset_sec') or 0) > LATE_START_WARN:
                    warnings.append(f'{t}: 記録開始から {s["first_offset_sec"]} s 遅れて最初のメッセージ')
                recv_gap = s.get('max_gap_ms') or 0
                stamp_gap = s.get('max_stamp_gap_ms')
                if stamp_gap is not None:
                    # 送信側の時刻で見て途切れていれば本当の欠損
                    if stamp_gap > GAP_WARN_MS:
                        warnings.append(f'{t}: 最大 {stamp_gap} ms 欠損 (送信時刻で途切れ)')
                    elif recv_gap > GAP_WARN_MS:
                        notes.append(f'{t}: 受信が最大 {recv_gap} ms 遅れてまとめて届いた '
                                     f'(送信時刻の間隔は最大 {stamp_gap} ms で欠損なし)')
                elif recv_gap > GAP_WARN_MS:
                    warnings.append(f'{t}: 最大 {recv_gap} ms 途切れた')
            meta.update({
                'stop_time': _now_iso(),
                'duration_sec': round(duration, 3),
                'ready_after_sec': self._ready_after,
                'outcome': 'unlabeled',
                'topic_summary': summary,
                'warnings': warnings,
                'notes': notes,
                'bag_sha256': hash_bag_dir(ep / 'bag'),
            })
            _dump_yaml(ep / 'episode.yaml', meta)
            for w in warnings:
                self.get_logger().warn(f'[episode {self._index:06d}] {w}')
            for nt in notes:
                self.get_logger().info(f'[episode {self._index:06d}] {nt}')
            msg = f'■ 保存 episode {self._index:06d} ({duration:.1f} s) -> {ep}'
            self._last_dir = ep
            self._proc, self._ep_dir, self._ep_t0 = None, None, None
            self._index += 1
            self._rec_pub.publish(Bool(data=False))
            return True, msg

    def mark(self, outcome: str):
        with self._lock:
            if self._proc is not None:
                return False, '記録中は成否を付けられません (停止してから)'
            if self._last_dir is None or not (self._last_dir / 'episode.yaml').exists():
                return False, '成否を付けるエピソードがありません'
            path = self._last_dir / 'episode.yaml'
            meta = yaml.safe_load(path.read_text()) or {}
            prev = meta.get('outcome')
            meta['outcome'] = outcome
            meta['outcome_labeled_at'] = _now_iso()
            _dump_yaml(path, meta)
            return True, f'{self._last_dir.name}: {prev} -> {outcome}'

    # ── サービス ────────────────────────────────────────────────────────
    def _reply(self, rs, ok_msg):
        rs.success, rs.message = ok_msg
        # rclpy は同じ呼び出し箇所で重大度を変えると ValueError になるので分ける
        if rs.success:
            self.get_logger().info(rs.message)
        else:
            self.get_logger().warning(rs.message)
        return rs

    def _srv_start(self, rq, rs):
        return self._reply(rs, self.start())

    def _srv_stop(self, rq, rs):
        return self._reply(rs, self.stop())

    def _srv_toggle(self, rq, rs):
        return self._reply(rs, self.stop() if self._proc is not None else self.start())

    def _srv_mark(self, rs, outcome):
        return self._reply(rs, self.mark(outcome))

    def destroy_node(self):
        if self._proc is not None:
            self.get_logger().warn('記録中に終了するので、bag を閉じます')
            try:
                self.stop()
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'停止に失敗: {e}')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BagRecorderNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
