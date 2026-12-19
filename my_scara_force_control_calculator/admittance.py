"""位置ベースのアドミッタンス制御 (ROS 非依存).

手先の指令を  x_cmd = x_ref + e  とし、ずれ e を仮想的なばね・ダンパ・質量で動かす:

    M·ë + D·ė + K·e = F_ext

    K > 0 : 力を抜くと e → 0 に戻る (x_ref = 操作指令に復帰)
    K = 0 : 押された位置にとどまる (ダンパだけ)

離散化は半陰的オイラー (速度を先に更新し、新しい速度で位置を更新する)。
ω = sqrt(K/M), ζ = D / (2·sqrt(K·M))。ω·dt が 1 より十分小さければ安定。
"""

from __future__ import annotations

import math

import numpy as np


class Admittance:
    def __init__(self, mass: float, damping: float, stiffness: float,
                 max_offset: float = float('inf'), max_speed: float = float('inf'), dim: int = 2):
        if mass <= 0.0:
            raise ValueError('mass は正の値にしてください')
        if damping < 0.0 or stiffness < 0.0:
            raise ValueError('damping / stiffness は 0 以上にしてください')
        self.mass = float(mass)
        self.damping = float(damping)
        self.stiffness = float(stiffness)
        self.max_offset = float(max_offset)
        self.max_speed = float(max_speed)
        self.e = np.zeros(dim)
        self.v = np.zeros(dim)

    # 解析値 (パラメータ調整の目安)
    @property
    def natural_frequency(self) -> float:
        return math.sqrt(self.stiffness / self.mass)

    @property
    def damping_ratio(self) -> float:
        if self.stiffness <= 0.0:
            return float('inf')
        return self.damping / (2.0 * math.sqrt(self.stiffness * self.mass))

    def reset(self):
        self.e[:] = 0.0
        self.v[:] = 0.0

    def step(self, force: np.ndarray, dt: float):
        """1 周期進めて (e, v) の候補を返す (内部状態は commit() するまで変えない)."""
        f = np.asarray(force, dtype=float)
        a = (f - self.damping * self.v - self.stiffness * self.e) / self.mass
        v = self.v + a * dt
        sp = float(np.linalg.norm(v))
        if sp > self.max_speed:
            v *= self.max_speed / sp
        e = self.e + v * dt
        n = float(np.linalg.norm(e))
        if n > self.max_offset:
            e *= self.max_offset / n
            # 上限に張り付いている間は外向きの速度を捨てる (戻るときに遅れない)
            outward = float(v @ e) / (self.max_offset ** 2)
            if outward > 0.0:
                v = v - outward * e
        return e, v

    def commit(self, e: np.ndarray, v: np.ndarray):
        self.e = np.array(e, dtype=float)
        self.v = np.array(v, dtype=float)

    def hold(self):
        """IK が解けない等で e を進められないとき: e は保持し、速度だけ捨てる (アンチワインドアップ)."""
        self.v[:] = 0.0
