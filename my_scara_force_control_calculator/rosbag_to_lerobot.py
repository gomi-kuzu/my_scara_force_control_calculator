#!/usr/bin/env python3
"""scara_bag_recorder の MCAP セッションを LeRobot Dataset (v3) に変換する.

    ros2 run my_scara_force_control_calculator scara_rosbag_to_lerobot \\
        --session-dir ~/scara_bags/session_XXXX --mode analyze
    ros2 run my_scara_force_control_calculator scara_rosbag_to_lerobot \\
        --session-dir ~/scara_bags/session_XXXX --mode convert --repo-id local/scara_sampler

1 フレーム = 手先カメラの 1 枚 (基準トピック, 30 Hz)。各フレームに、header.stamp で最も近い
関節角 (observation.state) と参照関節角 (action) を対応させる。

    observation.state          /scara/joint_states の position (J1..J4, rad)。実測
    action                     /scara_cartesian_controller/reference_joint_states (J1..J4, rad)
                               = 操作者の意図した軌道 x_ref の IK。アドミッタンスのずれ e を含まない
    observation.images.wrist   手先カメラ (RGB)

時刻は受信時刻ではなく header.stamp で合わせる (rosbag2 の受信が詰まっても送信時刻は正しい)。
既定では outcome が success のエピソードだけを変換する。

タスク文 (--task-mode):
    single     全フレーム同じ文 (episode.yaml の single_task か --task)
    next_key   フレームごとに「次に押すキー」の文 (例 'Press the "2" key.')。打鍵は参照関節角から
               strokes.py で検出し、キーは config/sampler_keys.yaml で判定する。デプロイ時の
               scara_sequencer と同じ判定なので、指示文の切り替わりが学習時と一致する。
               最後の打鍵より後のフレームは使わない。キーを判定できない打鍵があるエピソードは skip。

dataset の meta/info.json には `x_scara` キーで signal spec と変換条件の要約を入れ、
provenance/conversion.json に変換条件・各エピソードの元 bag (uuid, sha256)・コードの git 状態を残す。
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from bisect import bisect_left
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np
import yaml

from my_scara_force_control_calculator.recording_metadata import (
    SIGNAL_SPEC_VERSION, build_signal_spec, find_repo, git_info, hash_bag_dir,
    package_source_dir, software_snapshot,
)

SCHEMA_VERSION = '1.0.0'
STATE_TOPIC = '/scara/joint_states'
ACTION_TOPIC = '/scara_cartesian_controller/reference_joint_states'
CAMERA_TOPIC = '/scara/camera/wrist/image_raw/compressed'
JOINTS = ['J1', 'J2', 'J3', 'J4']
FEATURE_NAMES = [f'{j}.pos' for j in JOINTS]
IMAGE_KEY = 'observation.images.wrist'


# ── bag の読み込み ────────────────────────────────────────────────────────
@dataclass
class Series:
    stamps: List[int] = field(default_factory=list)   # header.stamp [ns] (昇順に並べ替え済み)
    values: List[object] = field(default_factory=list)
    recv: List[int] = field(default_factory=list)     # bag に書かれた受信時刻 [ns] (stamps と同じ並び)


def read_bag(bag_dir: Path, topics: List[str]) -> Dict[str, Series]:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    cls = {t: get_message(types[t]) for t in topics if t in types}
    raw: Dict[str, List] = {t: [] for t in cls}
    while r.has_next():
        topic, data, t_recv = r.read_next()
        msg = deserialize_message(data, cls[topic])
        st = msg.header.stamp
        ns = st.sec * 1_000_000_000 + st.nanosec
        if ns <= 0:
            ns = t_recv
        if topic == CAMERA_TOPIC:
            val = bytes(msg.data)
        else:
            val = _joint_vec(msg)
            if val is None:
                continue
        raw[topic].append((ns, val, t_recv))
    out = {}
    for t, items in raw.items():
        items.sort(key=lambda x: x[0])
        out[t] = Series([a for a, _, _ in items], [b for _, b, _ in items], [c for _, _, c in items])
    return out


def _joint_vec(msg) -> Optional[np.ndarray]:
    """JointState を J1..J4 の順の float32 にする (名前で並べ替え)."""
    idx = {n: i for i, n in enumerate(msg.name)}
    if not all(j in idx for j in JOINTS):
        return None
    v = np.array([msg.position[idx[j]] for j in JOINTS], dtype=np.float32)
    return v if np.all(np.isfinite(v)) else None


def nearest(stamps: List[int], t: int) -> int:
    i = bisect_left(stamps, t)
    if i == 0:
        return 0
    if i >= len(stamps):
        return len(stamps) - 1
    return i if stamps[i] - t < t - stamps[i - 1] else i - 1


# ── 1 エピソードのフレーム化 ──────────────────────────────────────────────
@dataclass
class EpisodePlan:
    base: List[int]                 # 採用する基準 (カメラ) フレームの stamp
    state_idx: List[int]
    action_idx: List[int]
    gap_ms: np.ndarray              # 採用候補フレームごとの最大ズレ
    n_candidates: int
    trimmed_overlap: int
    trimmed_idle_head: int
    trimmed_idle_tail: int
    dropped_sync: int
    base_hz: float


def plan_episode(s: Dict[str, Series], tol_ms: float, lag_ms: float,
                 trim_idle: bool, idle_pad_s: float, idle_eps_rad: float) -> Optional[EpisodePlan]:
    if any(not s.get(t) or len(s[t].stamps) < 2 for t in (CAMERA_TOPIC, STATE_TOPIC, ACTION_TOPIC)):
        return None
    cam, st, ac = s[CAMERA_TOPIC], s[STATE_TOPIC], s[ACTION_TOPIC]
    span = (cam.stamps[-1] - cam.stamps[0]) / 1e9
    base_hz = (len(cam.stamps) - 1) / span if span > 0 else 0.0

    # 全トピックがそろって流れている区間だけ (記録開始直後の購読待ちの区間を除く)
    lo = max(cam.stamps[0], st.stamps[0], ac.stamps[0])
    hi = min(cam.stamps[-1], st.stamps[-1], ac.stamps[-1])
    base = [t for t in cam.stamps if lo <= t <= hi]
    trimmed_overlap = len(cam.stamps) - len(base)
    n_cand = len(base)

    lag = int(lag_ms * 1e6)
    si = [nearest(st.stamps, t) for t in base]
    ai = [nearest(ac.stamps, t + lag) for t in base]
    gap = np.array([max(abs(st.stamps[i] - t), abs(ac.stamps[j] - (t + lag))) / 1e6
                    for t, i, j in zip(base, si, ai)])

    # 先頭・末尾の「まだ動かしていない / もう動かしていない」区間を落とす
    head = tail = 0
    if trim_idle and base:
        a = np.stack([ac.values[j] for j in ai])
        moved_from_start = np.max(np.abs(a - a[0]), axis=1) > idle_eps_rad
        moved_from_end = np.max(np.abs(a - a[-1]), axis=1) > idle_eps_rad
        pad = int(round(idle_pad_s * base_hz))
        if moved_from_start.any():
            head = max(0, int(np.argmax(moved_from_start)) - pad)
        if moved_from_end.any():
            last = len(a) - 1 - int(np.argmax(moved_from_end[::-1]))
            tail = max(0, len(a) - 1 - (last + pad))
        keep = slice(head, len(base) - tail)
        base, si, ai, gap = base[keep], si[keep], ai[keep], gap[keep]

    ok = gap <= tol_ms
    return EpisodePlan(
        base=[t for t, k in zip(base, ok) if k],
        state_idx=[i for i, k in zip(si, ok) if k],
        action_idx=[j for j, k in zip(ai, ok) if k],
        gap_ms=gap, n_candidates=n_cand, trimmed_overlap=trimmed_overlap,
        trimmed_idle_head=head, trimmed_idle_tail=tail,
        dropped_sync=int((~ok).sum()), base_hz=base_hz)


# ── タスク文 (next_key) ────────────────────────────────────────────────
class TaskLabeler:
    """打鍵を検出し、フレームごとに「次に押すキー」の指示文を付ける."""

    def __init__(self, keys_config: str, urdf: str):
        from my_scara_force_control_calculator.kinematics import ScaraKinematics
        from my_scara_force_control_calculator.strokes import KeyMap, default_keys_config
        if not urdf:
            from my_scara_force_control_calculator.cartesian_controller_node import _default_urdf
            urdf = _default_urdf()
        self.keys_config = keys_config or default_keys_config()
        self.km = KeyMap.from_yaml(self.keys_config)
        self.kin = ScaraKinematics.from_urdf(urdf)

    def label(self, s: Dict[str, 'Series'], base: List[int]):
        """-> (base と同じ長さの指示文 (使わないフレームは None), 打鍵のリスト, エラー)."""
        from my_scara_force_control_calculator.strokes import detect_strokes, next_key_labels
        ac = s[ACTION_TOPIC]
        strokes = detect_strokes(self.kin, self.km, [t * 1e-9 for t in ac.stamps], ac.values)
        if not strokes:
            return None, strokes, '打鍵がありません'
        bad = [i for i, st in enumerate(strokes) if st.key is None]
        if bad:
            return None, strokes, (f'キーを判定できない打鍵が {len(bad)} 打あります '
                                   f'({bad[0] + 1} 打目など)')
        labels = next_key_labels([t * 1e-9 for t in base], strokes)
        return [None if k is None else self.km.task(k) for k in labels], strokes, None

    def describe(self, strokes) -> str:
        return ''.join(self.km.note_of(st.key) for st in strokes)

    def summary(self) -> dict:
        km = self.km
        return {'keys_config': Path(self.keys_config).name, 'task_template': km.task_template,
                'keys': [{'label': k.label, 'note': k.note, 'y_mm': k.y_mm, 'j4_deg': k.j4_deg}
                         for k in km.keys],
                'melody': km.melody,
                'tolerance': {'y_mm': km.y_tol_mm, 'j4_deg': km.j4_tol_deg,
                              'max_distance': km.max_distance},
                'detector': {'rise_mm': km.rise_mm, 'drop_mm': km.drop_mm,
                             'signal': f'{ACTION_TOPIC} -> FK x (tool0)'}}


def analyze_tasks(eps, args):
    lab = TaskLabeler(args.keys_config, args.urdf)
    melody = ''.join(lab.km.melody)
    print(f'\n打鍵とキー (台本: {melody})')
    per_key, n_used, n_all = {}, 0, 0
    for sd, ep, meta in eps:
        s = read_bag(ep / 'bag', [CAMERA_TOPIC, STATE_TOPIC, ACTION_TOPIC])
        p = plan_episode(s, args.sync_tolerance_ms, args.action_lag_ms,
                         args.trim_idle, args.idle_pad_s, args.idle_eps_rad)
        if p is None:
            continue
        tasks, strokes, err = lab.label(s, p.base)
        seq = lab.describe(strokes)
        mark = '' if seq == melody else '  (台本と違う)'
        if err:
            print(f'{ep.name:>14} [skip] {err}: {seq}')
            continue
        used = [t for t in tasks if t is not None]
        n_used += len(used)
        n_all += len(tasks)
        for t in used:
            per_key[t] = per_key.get(t, 0) + 1
        print(f'{ep.name:>14} {len(strokes):2d} 打 {seq}{mark}  使うフレーム {len(used)}/{len(tasks)}')
    print(f'\n使うフレーム {n_used}/{n_all} (最後の打鍵より後を除く)')
    for t, n in sorted(per_key.items(), key=lambda x: -x[1]):
        print(f'  {n:6d}  {t}')


# ── エピソードの選択 ──────────────────────────────────────────────────────
def find_episodes(session_dirs: List[Path], outcomes: List[str],
                  only: Optional[List[int]], exclude: List[int]):
    eps = []
    for sd in session_dirs:
        for ep in sorted(sd.glob('episode_*')):
            meta_path = ep / 'episode.yaml'
            meta = yaml.safe_load(meta_path.read_text()) if meta_path.exists() else {}
            meta = meta or {}
            idx = meta.get('episode_index')
            if only is not None and idx not in only:
                continue
            if idx in exclude:
                continue
            outcome = meta.get('outcome', 'unlabeled')
            if outcomes and 'all' not in outcomes and outcome not in outcomes:
                continue
            eps.append((sd, ep, meta))
    return eps


def verify_hash(ep: Path, meta: dict) -> Optional[str]:
    """記録時の sha256 と一致すれば None、違えば理由."""
    want = meta.get('bag_sha256') or {}
    if not want:
        return 'episode.yaml に bag_sha256 がない (記録が正常に止まっていない?)'
    got = hash_bag_dir(ep / 'bag')
    bad = [k for k in want if got.get(k) != want[k]]
    return f'sha256 不一致: {bad}' if bad else None


# ── analyze ───────────────────────────────────────────────────────────────
def analyze(eps, args):
    topics = [CAMERA_TOPIC, STATE_TOPIC, ACTION_TOPIC]
    sweep = args.tolerance_sweep_ms
    total = {t: [0, 0] for t in sweep}
    gaps_all = []
    print(f'{"episode":>14} {"outcome":>8} {"cam Hz":>6} {"候補":>5} {"末端trim":>8} '
          f'{"idle(頭/尾)":>11} {"gap p50/p95/max ms":>20}')
    for sd, ep, meta in eps:
        err = verify_hash(ep, meta)
        if err:
            print(f'{ep.name:>14} [skip] {err}')
            continue
        s = read_bag(ep / 'bag', topics)
        p = plan_episode(s, 1e9, args.action_lag_ms, args.trim_idle, args.idle_pad_s, args.idle_eps_rad)
        if p is None:
            print(f'{ep.name:>14} [skip] 必要なトピックが空')
            continue
        g = p.gap_ms
        gaps_all.append(g)
        for t in sweep:
            total[t][0] += int((g <= t).sum())
            total[t][1] += len(g)
        q = np.quantile(g, [0.5, 0.95, 1.0]) if len(g) else [0, 0, 0]
        print(f'{ep.name:>14} {meta.get("outcome", "?"):>8} {p.base_hz:6.1f} {p.n_candidates:5d} '
              f'{p.trimmed_overlap:8d} {p.trimmed_idle_head:5d}/{p.trimmed_idle_tail:<5d} '
              f'{q[0]:6.1f}/{q[1]:5.1f}/{q[2]:6.1f}')
    if not gaps_all:
        return
    g = np.concatenate(gaps_all)
    print(f'\n全 {len(gaps_all)} エピソード, {len(g)} フレーム (idle trim 後)')
    print('許容幅 [ms] -> 残るフレームの割合')
    for t in sweep:
        k, n = total[t]
        print(f'  {t:5.1f} : {100.0 * k / max(1, n):6.2f} %  ({n - k} 棄却)')
    print(f'\n推奨: --sync-tolerance-ms は p99 ({np.quantile(g, 0.99):.1f} ms) より少し大きい値')


# ── タイミングの可視化 ──────────────────────────────────────────────────
SHORT = {CAMERA_TOPIC: 'camera (wrist)', STATE_TOPIC: 'joint_states (state)',
         ACTION_TOPIC: 'reference_joint_states (action)'}


def plot_timing(ep_name: str, s: Dict[str, Series], p: EpisodePlan, fps: int, tol_ms: float,
                lag_ms: float, out_path: Path, start_s: float = 0.0,
                end_s: Optional[float] = 6.0) -> Optional[Path]:
    """整形前 (bag の生メッセージ) と整形後 (dataset のフレーム) の周期を 1 枚に描く.

    1) 整形前: header.stamp (送信時刻) の間隔
    2) 整形前: 受信時刻 (bag に書かれた時刻) の間隔。rosbag2 の受信詰まりはここに出る
    3) メッセージの時刻 (ラスター)。緑 = 全トピックがそろった区間、灰 = 止まっていて落とした区間、
       最下段 = dataset に入ったフレーム
    4) 整形後: dataset の各フレームに使った元メッセージの時刻の間隔
    5) 整形後: 各フレームでのカメラとのずれ、と dataset の timestamp (index/fps) と実時刻の差
    """
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except Exception as e:  # noqa: BLE001
        print(f'  [plot] matplotlib が使えないので省略 ({e})')
        return None

    topics = [CAMERA_TOPIC, STATE_TOPIC, ACTION_TOPIC]
    t0 = min(s[t].stamps[0] for t in topics)
    r0 = min(s[t].recv[0] for t in topics)
    sec = lambda arr, z=t0: (np.asarray(arr, dtype=np.int64) - z) / 1e9  # noqa: E731
    t_end = max(s[t].stamps[-1] for t in topics)
    lo_w = max(0.0, start_s)
    hi_w = (t_end - t0) / 1e9 if end_s is None or end_s < 0 else end_s
    color = {CAMERA_TOPIC: 'C0', STATE_TOPIC: 'C1', ACTION_TOPIC: 'C2'}

    fig, ax = plt.subplots(5, 1, figsize=(13, 15), sharex=True)
    fig.suptitle(f'{ep_name}: message timing before / after formatting  '
                 f'(fps={fps}, tol={tol_ms:.0f} ms, lag={lag_ms:.0f} ms)')

    for t in topics:
        st = np.asarray(s[t].stamps, dtype=np.int64)
        ax[0].plot(sec(st[1:]), np.diff(st) / 1e6, '.-', ms=3, lw=0.7, color=color[t], label=SHORT[t])
        rv = np.sort(np.asarray(s[t].recv, dtype=np.int64))
        # 受信時刻は header と同じ時間軸に乗せる (先頭をそろえる)
        ax[1].plot(sec(rv[1:], r0), np.diff(rv) / 1e6, '.-', ms=3, lw=0.7,
                   color=color[t], label=SHORT[t])
    ax[0].set_title('1) BEFORE: interval of header.stamp (sender time)')
    ax[1].set_title('2) BEFORE: interval of receive time written in the bag (rosbag2 stalls show up here)')
    for a in ax[:2]:
        a.set_ylabel('interval [ms]')
        a.set_yscale('log')
        a.axhline(1000 / fps, color='gray', ls=':', lw=0.8)
        a.legend(fontsize=8, loc='upper right')

    # 3) ラスター
    a = ax[2]
    lo = max(s[t].stamps[0] for t in topics)
    hi = min(s[t].stamps[-1] for t in topics)
    a.axvspan(sec([lo])[0], sec([hi])[0], color='green', alpha=0.08, label='all-topic overlap')
    if p.base:
        a.axvspan(sec([lo])[0], sec([p.base[0]])[0], color='gray', alpha=0.25, label='idle trimmed')
        a.axvspan(sec([p.base[-1]])[0], sec([hi])[0], color='gray', alpha=0.25)
    for i, t in enumerate(topics):
        x = sec(s[t].stamps)
        m = (x >= lo_w) & (x <= hi_w)
        a.plot(x[m], np.full(m.sum(), 3 - i), '|', ms=9, color=color[t])
    xb = sec(p.base)
    m = (xb >= lo_w) & (xb <= hi_w)
    a.plot(xb[m], np.zeros(m.sum()), '|', ms=9, color='k')
    a.set_yticks([3, 2, 1, 0])
    a.set_yticklabels([SHORT[t] for t in topics] + ['dataset frames'], fontsize=8)
    a.set_ylim(-0.7, 3.7)
    a.set_title('3) message times (raster); bottom row = frames kept in the dataset')
    a.legend(fontsize=8, loc='upper right')

    # 4) 整形後: 使った元メッセージの間隔
    a = ax[3]
    if len(p.base) > 1:
        used = {CAMERA_TOPIC: np.asarray(p.base, dtype=np.int64),
                STATE_TOPIC: np.asarray([s[STATE_TOPIC].stamps[i] for i in p.state_idx], dtype=np.int64),
                ACTION_TOPIC: np.asarray([s[ACTION_TOPIC].stamps[j] for j in p.action_idx], dtype=np.int64)}
        for t, u in used.items():
            a.plot(xb[1:], np.diff(u) / 1e6, '.-', ms=3, lw=0.7, color=color[t], label=SHORT[t])
        a.axhline(1000 / fps, color='k', ls='--', lw=0.8, label=f'dataset frame period {1000 / fps:.1f} ms')
    a.set_ylabel('interval [ms]')
    a.set_title('4) AFTER: interval between the source messages used for consecutive dataset frames')
    a.legend(fontsize=8, loc='upper right')

    # 5) 整形後: ずれ
    a = ax[4]
    if p.base:
        base = np.asarray(p.base, dtype=np.int64)
        lag = int(lag_ms * 1e6)
        g_s = np.abs(np.asarray([s[STATE_TOPIC].stamps[i] for i in p.state_idx]) - base) / 1e6
        g_a = np.abs(np.asarray([s[ACTION_TOPIC].stamps[j] for j in p.action_idx]) - (base + lag)) / 1e6
        a.plot(xb, g_s, '.', ms=3, color=color[STATE_TOPIC], label='|state - camera|')
        a.plot(xb, g_a, '.', ms=3, color=color[ACTION_TOPIC], label='|action - camera|')
        ts_err = (np.arange(len(base)) / fps - (base - base[0]) / 1e9) * 1000
        a.plot(xb, ts_err, '-', lw=1.0, color='k', label='dataset timestamp - real time')
    a.axhline(tol_ms, color='red', ls='--', lw=1.0, label=f'tolerance {tol_ms:.0f} ms')
    a.set_ylabel('[ms]')
    a.set_xlabel('time [s] (header.stamp, from the first message)')
    a.set_title('5) AFTER: sync gap per frame, and drift of dataset timestamp (frame_index / fps)')
    a.legend(fontsize=8, loc='upper right')

    for a in ax:
        a.grid(True, alpha=0.3)
    ax[-1].set_xlim(lo_w, hi_w)
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=110)
    plt.close(fig)
    return out_path


def plot_from_args(eps, args):
    """--plot: 1 エピソードぶんのタイミング図を書く."""
    pick = None
    for sd, ep, meta in eps:
        if args.plot_episode is None or meta.get('episode_index') == args.plot_episode:
            pick = (sd, ep, meta)
            break
    if pick is None:
        print(f'[plot] episode_index {args.plot_episode} が対象エピソードにありません')
        return
    sd, ep, meta = pick
    s = read_bag(ep / 'bag', [CAMERA_TOPIC, STATE_TOPIC, ACTION_TOPIC])
    p = plan_episode(s, args.sync_tolerance_ms, args.action_lag_ms,
                     args.trim_idle, args.idle_pad_s, args.idle_eps_rad)
    if p is None:
        print(f'[plot] {ep.name}: 必要なトピックが空')
        return
    out_dir = Path(args.plot_dir).expanduser() if args.plot_dir else sd / 'analysis_plots'
    suffix = f'_{args.plot_start_s:g}-{args.plot_end_s:g}s' if args.plot_end_s >= 0 else '_all'
    out = plot_timing(ep.name, s, p, args.fps, args.sync_tolerance_ms, args.action_lag_ms,
                      out_dir / f'timing_{ep.name}{suffix}.png', args.plot_start_s, args.plot_end_s)
    if out:
        print(f'[plot] {out}')


# ── convert ───────────────────────────────────────────────────────────────
def _import_lerobot():
    p = os.environ.get('LEROBOT_PATH')
    if p and p not in sys.path:
        sys.path.append(p)
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    return LeRobotDataset


def _decode(jpeg: bytes):
    import cv2
    img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    return None if img is None else cv2.cvtColor(img, cv2.COLOR_BGR2RGB)


def convert(eps, args):
    LeRobotDataset = _import_lerobot()
    root = Path(args.root).expanduser() / args.repo_id
    if root.exists():
        raise SystemExit(f'既に存在します: {root} (消すか、別の --repo-id にしてください)')

    topics = [CAMERA_TOPIC, STATE_TOPIC, ACTION_TOPIC]
    labeler = TaskLabeler(args.keys_config, args.urdf) if args.task_mode == 'next_key' else None
    dataset = None
    records, skipped = [], []
    shape = None
    for sd, ep, meta in eps:
        err = verify_hash(ep, meta)
        if err:
            print(f'[skip] {ep.name}: {err}')
            skipped.append({'episode_dir': f'{sd.name}/{ep.name}', 'reason': err})
            continue
        s = read_bag(ep / 'bag', topics)
        p = plan_episode(s, args.sync_tolerance_ms, args.action_lag_ms,
                         args.trim_idle, args.idle_pad_s, args.idle_eps_rad)
        if p is None or len(p.base) < args.min_frames:
            reason = '必要なトピックが空' if p is None else f'フレームが少ない ({len(p.base)})'
            print(f'[skip] {ep.name}: {reason}')
            skipped.append({'episode_dir': f'{sd.name}/{ep.name}', 'reason': reason})
            continue
        if abs(p.base_hz - args.fps) / args.fps > 0.15:
            print(f'[warn] {ep.name}: カメラ実測 {p.base_hz:.1f} Hz と --fps {args.fps} が合わない')

        episode_task = args.task or meta.get('single_task') or ''
        strokes = []
        if labeler is not None:
            tasks, strokes, err = labeler.label(s, p.base)
            if err:
                print(f'[skip] {ep.name}: {err}')
                skipped.append({'episode_dir': f'{sd.name}/{ep.name}', 'reason': err})
                continue
        else:
            tasks = [episode_task] * len(p.base)

        cam = s[CAMERA_TOPIC]
        cam_idx = {t: i for i, t in enumerate(cam.stamps)}
        frames = []
        for t, i, j, task in zip(p.base, p.state_idx, p.action_idx, tasks):
            if task is None:                # 最後の打鍵より後
                continue
            img = _decode(cam.values[cam_idx[t]])
            if img is None:
                continue
            frames.append((img, s[STATE_TOPIC].values[i], s[ACTION_TOPIC].values[j], task))
        if len(frames) < args.min_frames:
            reason = f'フレームが少ない ({len(frames)})'
            print(f'[skip] {ep.name}: {reason}')
            skipped.append({'episode_dir': f'{sd.name}/{ep.name}', 'reason': reason})
            continue

        if dataset is None:
            shape = frames[0][0].shape
            features = {
                'observation.state': {'dtype': 'float32', 'shape': (4,), 'names': FEATURE_NAMES},
                'action': {'dtype': 'float32', 'shape': (4,), 'names': FEATURE_NAMES},
                IMAGE_KEY: {'dtype': 'video' if args.videos else 'image', 'shape': tuple(shape),
                            'names': ['height', 'width', 'channels']},
            }
            dataset = LeRobotDataset.create(
                repo_id=args.repo_id, fps=args.fps, root=str(root), robot_type='my_4dof_scara',
                features=features, use_videos=args.videos,
                image_writer_threads=4, batch_encoding_size=1)

        n_bad = 0
        for img, q, a, task in frames:
            if img.shape != shape:
                n_bad += 1
                continue
            dataset.add_frame({'observation.state': q, 'action': a, IMAGE_KEY: img, 'task': task})
        dataset.save_episode()
        out_idx = len(records)
        q = np.quantile(p.gap_ms, [0.5, 0.95, 1.0])
        print(f'  {ep.name} -> episode {out_idx}: {len(frames) - n_bad} フレーム '
              f'(idle trim {p.trimmed_idle_head}/{p.trimmed_idle_tail}, 同期棄却 {p.dropped_sync})')
        records.append({
            'dataset_episode_index': out_idx,
            'source': f'{sd.name}/{ep.name}',
            'session_uuid': meta.get('session_uuid'),
            'episode_uuid': meta.get('episode_uuid'),
            'episode_index': meta.get('episode_index'),
            'outcome': meta.get('outcome'),
            'single_task': episode_task,
            'task_mode': args.task_mode,
            'strokes': [{'key': st.key, 't_peak': round(st.t_peak, 3), 't_detect': round(st.t_detect, 3),
                         'y_mm': round(st.y_mm, 1), 'j4_deg': round(st.j4_deg, 1),
                         'depth_mm': round(st.depth_mm, 1)} for st in strokes],
            'stroke_notes': labeler.describe(strokes) if labeler else '',
            'start_time': meta.get('start_time'),
            'duration_sec': meta.get('duration_sec'),
            'bag_sha256': meta.get('bag_sha256'),
            'frames': len(frames) - n_bad,
            'trimmed_overlap': p.trimmed_overlap,
            'trimmed_idle_head': p.trimmed_idle_head,
            'trimmed_idle_tail': p.trimmed_idle_tail,
            'dropped_sync': p.dropped_sync,
            'dropped_shape_mismatch': n_bad,
            'camera_hz': round(p.base_hz, 2),
            'gap_ms_p50_p95_max': [round(float(x), 2) for x in q],
        })

    if dataset is None:
        raise SystemExit('変換できるエピソードがありません')
    dataset.finalize()

    params = {k: v for k, v in vars(args).items() if k not in ('session_dir', 'mode')}
    params['session_dirs'] = [str(Path(d).expanduser().resolve().name) for d in args.session_dir]
    conversion = {
        'schema_version': SCHEMA_VERSION,
        'converted_at': datetime.now(timezone.utc).replace(microsecond=0).isoformat(),
        'converter': 'my_scara_force_control_calculator/rosbag_to_lerobot.py',
        'params': params,
        'mapping': {
            'observation.state': f'{STATE_TOPIC} position (J1..J4, rad)',
            'action': f'{ACTION_TOPIC} position (J1..J4, rad)',
            IMAGE_KEY: f'{CAMERA_TOPIC} (JPEG -> RGB)',
            'task': ('次に押すキーの指示文 (strokes.py で打鍵を検出し config/sampler_keys.yaml で判定)'
                     if labeler else 'episode.yaml の single_task (--task で上書き)'),
            'sync': 'header.stamp の最近傍。基準はカメラ',
        },
        'episodes': records,
        'skipped': skipped,
        'software': software_snapshot(include_host=False),
        'git': _converter_git(),
        'signal_spec_version': SIGNAL_SPEC_VERSION,
    }
    prov = root / 'provenance'
    prov.mkdir(exist_ok=True)
    (prov / 'conversion.json').write_text(json.dumps(conversion, ensure_ascii=False, indent=2))
    for sd in {sd for sd, _, _ in eps}:
        src = sd / 'session.yaml'
        if src.exists():
            (prov / f'{sd.name}_session.yaml').write_text(src.read_text())

    info_path = root / 'meta' / 'info.json'
    info = json.loads(info_path.read_text())
    info['x_scara'] = {
        'schema_version': SCHEMA_VERSION,
        'signal_spec_version': SIGNAL_SPEC_VERSION,
        'signal_spec': build_signal_spec(),
        'units': {'observation.state': 'rad', 'action': 'rad'},
        'action_meaning': 'reference joint positions (operator intent, without admittance offset)',
        'source_sessions': params['session_dirs'],
        'outcomes': args.outcomes,
        'n_episodes': len(records),
        'n_frames': sum(r['frames'] for r in records),
        'sync_tolerance_ms': args.sync_tolerance_ms,
        'action_lag_ms': args.action_lag_ms,
        'trim_idle': args.trim_idle,
        'provenance': 'provenance/conversion.json',
        'task_mode': args.task_mode,
    }
    if labeler is not None:
        info['x_scara']['next_key'] = labeler.summary()
    info_path.write_text(json.dumps(info, ensure_ascii=False, indent=4))
    print(f'\n完了: {len(records)} エピソード, {sum(r["frames"] for r in records)} フレーム -> {root}')
    if skipped:
        print(f'skip: {len(skipped)} 件 (provenance/conversion.json の skipped を参照)')


def _converter_git() -> dict:
    """変換したコードの git 状態 (dirty なら diff 全文も)。"""
    src = package_source_dir('my_scara_force_control_calculator')
    repo = find_repo(src) if src else None
    return git_info(repo) if repo else {}


def _int_list(s: str) -> List[int]:
    out = []
    for part in s.split(','):
        part = part.strip()
        if '-' in part:
            a, b = part.split('-')
            out.extend(range(int(a), int(b) + 1))
        elif part:
            out.append(int(part))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--session-dir', nargs='+', required=True, help='セッションのディレクトリ (複数可)')
    ap.add_argument('--mode', choices=['analyze', 'convert'], default='analyze')
    ap.add_argument('--repo-id', default='local/scara_sampler')
    ap.add_argument('--root', default='~/lerobot_datasets', help='dataset は <root>/<repo-id> に作る')
    ap.add_argument('--outcomes', nargs='+', default=['success'],
                    help='変換する outcome (success / failure / unlabeled / all)')
    ap.add_argument('--episodes', type=_int_list, default=None, help='episode_index で絞る (例 0-10,15)')
    ap.add_argument('--exclude', type=_int_list, default=[], help='除外する episode_index')
    ap.add_argument('--task', default='', help='タスク文を上書き (空なら episode.yaml の single_task)')
    ap.add_argument('--task-mode', choices=['single', 'next_key'], default='single',
                    help='single: 全フレーム同じ文 / next_key: フレームごとに次に押すキーの文')
    ap.add_argument('--keys-config', default='', help='next_key のキー定義 (既定: config/sampler_keys.yaml)')
    ap.add_argument('--urdf', default='', help='next_key の手先位置の計算に使う URDF (既定: three_d_mouse_leader)')
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--sync-tolerance-ms', type=float, default=20.0)
    ap.add_argument('--action-lag-ms', type=float, default=0.0)
    ap.add_argument('--tolerance-sweep-ms', type=float, nargs='+', default=[5, 10, 15, 20, 25, 30, 40])
    ap.add_argument('--no-trim-idle', dest='trim_idle', action='store_false',
                    help='先頭・末尾の止まっている区間を残す')
    ap.add_argument('--idle-pad-s', type=float, default=0.5, help='動き始め / 止まった後に残す秒数')
    ap.add_argument('--idle-eps-rad', type=float, default=float(np.radians(0.5)),
                    help='これ以上 action が変わったら「動いた」とみなす')
    ap.add_argument('--min-frames', type=int, default=30)
    ap.add_argument('--no-videos', dest='videos', action='store_false', help='画像を mp4 ではなく PNG で保存')
    ap.add_argument('--plot', action='store_true', help='1 エピソードの整形前後のタイミング図を PNG に書く')
    ap.add_argument('--plot-episode', type=int, default=None, help='図にする episode_index (既定: 対象の最初)')
    ap.add_argument('--plot-start-s', type=float, default=0.0, help='図の時間窓の開始 [s]')
    ap.add_argument('--plot-end-s', type=float, default=6.0, help='図の時間窓の終了 [s] (負で末尾まで)')
    ap.add_argument('--plot-dir', default='', help='保存先 (既定: <session>/analysis_plots)')
    args = ap.parse_args(argv)

    sessions = [Path(d).expanduser().resolve() for d in args.session_dir]
    eps = find_episodes(sessions, args.outcomes, args.episodes, args.exclude)
    print(f'対象 {len(eps)} エピソード (outcome: {" ".join(args.outcomes)})')
    if args.plot:
        plot_from_args(eps, args)
    if args.mode == 'analyze':
        analyze(eps, args)
        if args.task_mode == 'next_key':
            analyze_tasks(eps, args)
    else:
        convert(eps, args)


if __name__ == '__main__':
    main()
