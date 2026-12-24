"""打鍵 (ストローク) の検出とキーの判定 (ROS 非依存).

学習データのラベル付け (rosbag_to_lerobot.py --task-mode next_key) と、デプロイ時の
シーケンサー (sequencer_node.py) の両方がこのモジュールを使う。両者で判定がずれると、
指示文が切り替わるタイミングが学習時と推論時で変わってしまうため、必ず同じ関数を通す。

ストロークは参照関節角 (/scara_cartesian_controller/reference_joint_states) から求めた
手先の前後位置 x の山として検出する。FSR は柔らかいキーの打鍵をほとんど拾えないので使わない。
判定はその時点までのデータだけで行う (オンライン): x が rise_mm 以上前に出て、
最も前に出た位置から drop_mm 戻った時点で 1 打とする。キーは山の頂点での (y, J4) で決める。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Sequence

import numpy as np
import yaml


@dataclass
class Stroke:
    t_peak: float           # 最も前に出た時刻 [s]
    t_detect: float         # 検出が成立した時刻 [s] (指示文を切り替える時刻)
    x_mm: float             # 頂点の手先位置
    y_mm: float
    j4_deg: float
    depth_mm: float         # 前に出た量 (直前の最も手前の位置から)
    key: Optional[str]      # キーの印字 (判定できなければ None)


@dataclass
class Key:
    label: str              # キーに印字されている文字 (指示文に使う)
    note: str               # 音名 (メロディの台本用)
    y_mm: float
    j4_deg: float
    midi_note: Optional[int] = None   # サンプラーがこのキーで出す MIDI ノート番号 (シーケンサーの midi モード)


@dataclass
class KeyMap:
    keys: List[Key]
    melody: List[str]                   # 音名の列
    task_template: str = 'Press the "{label}" key.'
    y_tol_mm: float = 20.0
    j4_tol_deg: float = 8.0
    max_distance: float = 1.2           # (y, J4) を許容幅で割った距離がこれ以下ならそのキー
    rise_mm: float = 3.0
    drop_mm: float = 3.0
    _by_note: dict = field(init=False, repr=False)

    def __post_init__(self):
        self._by_note = {k.note: k for k in self.keys}
        missing = [n for n in self.melody if n not in self._by_note]
        if missing:
            raise ValueError(f'メロディの音がキーにありません: {missing}')

    @classmethod
    def from_yaml(cls, path) -> 'KeyMap':
        d = yaml.safe_load(Path(path).read_text())
        det = d.get('detector', {})
        tol = d.get('tolerance', {})
        return cls(
            keys=[Key(str(k['label']), str(k['note']), float(k['y_mm']), float(k['j4_deg']),
                      None if k.get('midi_note') is None else int(k['midi_note']))
                  for k in d['keys']],
            melody=[str(n) for n in d['melody']],
            task_template=d.get('task_template', cls.task_template),
            y_tol_mm=float(tol.get('y_mm', cls.y_tol_mm)),
            j4_tol_deg=float(tol.get('j4_deg', cls.j4_tol_deg)),
            max_distance=float(tol.get('max_distance', cls.max_distance)),
            rise_mm=float(det.get('rise_mm', cls.rise_mm)),
            drop_mm=float(det.get('drop_mm', cls.drop_mm)))

    def classify(self, y_mm: float, j4_deg: float) -> Optional[str]:
        best, label = None, None
        for k in self.keys:
            d = math.hypot((y_mm - k.y_mm) / self.y_tol_mm, (j4_deg - k.j4_deg) / self.j4_tol_deg)
            if best is None or d < best:
                best, label = d, k.label
        return label if best is not None and best <= self.max_distance else None

    def task(self, label: str) -> str:
        return self.task_template.format(label=label)

    def melody_labels(self) -> List[str]:
        return [self._by_note[n].label for n in self.melody]

    def label_of_midi(self, note: int) -> Optional[str]:
        for k in self.keys:
            if k.midi_note is not None and k.midi_note == note:
                return k.label
        return None

    def note_of(self, label: Optional[str]) -> str:
        for k in self.keys:
            if k.label == label:
                return k.note
        return '?'


class StrokeDetector:
    """参照関節角を 1 サンプルずつ入れ、ストロークが終わった時点で Stroke を返す."""

    def __init__(self, kin, keymap: KeyMap):
        self._kin = kin
        self._km = keymap
        self.reset()

    def reset(self):
        self._lo = None         # 直前のストローク以降で最も手前の x
        self._peak = None       # (t, x, y, j4) 前に出ている間の最も前の点

    def update(self, t: float, q: Sequence[float]) -> Optional[Stroke]:
        x, y, _ = self._kin.fk(q[:3])
        x, y, j4 = x * 1000.0, y * 1000.0, math.degrees(q[3])
        if self._peak is None:
            if self._lo is None or x < self._lo:
                self._lo = x
            if x - self._lo >= self._km.rise_mm:
                self._peak = (t, x, y, j4)
            return None
        if x > self._peak[1]:
            self._peak = (t, x, y, j4)
            return None
        if self._peak[1] - x < self._km.drop_mm:
            return None
        tp, xp, yp, jp = self._peak
        s = Stroke(t_peak=tp, t_detect=t, x_mm=xp, y_mm=yp, j4_deg=jp,
                   depth_mm=xp - self._lo, key=self._km.classify(yp, jp))
        self._peak, self._lo = None, x
        return s


def detect_strokes(kin, keymap: KeyMap, times: Sequence[float], qs) -> List[Stroke]:
    """記録済みの参照関節角の列に、オンラインの検出器をそのまま通す."""
    det = StrokeDetector(kin, keymap)
    out = []
    for t, q in zip(times, qs):
        s = det.update(float(t), q)
        if s is not None:
            out.append(s)
    return out


def next_key_labels(frame_times: Sequence[float], strokes: List[Stroke]) -> List[Optional[str]]:
    """各フレームの「次に押すキー」. 最後のストロークの検出より後は None (使わない).

    フレーム時刻 t のラベルは、t より後に検出が成立する最初のストロークのキー。
    デプロイ時のシーケンサーも検出が成立した瞬間に指示を切り替えるので、タイミングが一致する。
    実際に操作者が次に押したキーを使うので、押し直し (同じキーの連続) もそのまま入る。
    """
    det = np.array([s.t_detect for s in strokes])
    out = []
    for t in frame_times:
        i = int(np.searchsorted(det, t, side='right'))
        out.append(strokes[i].key if i < len(strokes) else None)
    return out


def default_keys_config() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        p = Path(get_package_share_directory('my_scara_force_control_calculator')) / 'config'
    except Exception:  # noqa: BLE001
        p = Path(__file__).resolve().parent.parent / 'config'
    return str(p / 'sampler_keys.yaml')
