"""4 軸 SCARA の解析的な運動学 (ROS 非依存).

構造 (URDF から読み取る):
    J1, J2, J3: 鉛直軸 (±z) まわりの回転 -> 手先の水平位置 (x, y) と向き yaw
    J4        : 水平軸まわりのチルト。tool0 は J4 の軸上にあるので位置は変わらない

平面内の向き (heading) を α とすると
    α1 = yaw1 + s1·q1                 (link1 の向き)
    α2 = α1 + yaw2 + s2·q2            (link2 の向き)
    α3 = α2 + yaw3 + s3·q3            (link3 の向き = 手先の yaw)
    p  = o1 + R(α1)·o2 + R(α2)·o3 + R(α3)·o4
ここで o1..o4 は J1..J4 の origin xy, yaw_i は origin の yaw, s_i は軸の向き (+1/-1)。
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Optional, Sequence, Tuple

import numpy as np


def wrap(a: float) -> float:
    """角度を (-π, π] に丸める."""
    return math.atan2(math.sin(a), math.cos(a))


def rot2(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def rpy_matrix(r: float, p: float, y: float) -> np.ndarray:
    """URDF の rpy (R = Rz(y)·Ry(p)·Rx(r))."""
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def axis_angle(axis: Sequence[float], a: float) -> np.ndarray:
    k = np.asarray(axis, dtype=float)
    k = k / np.linalg.norm(k)
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * kx + (1 - math.cos(a)) * kx @ kx


@dataclass
class ScaraKinematics:
    origins: np.ndarray            # (4, 2) J1..J4 の origin xy
    yaws: np.ndarray               # (3,)   J1..J3 の origin yaw
    signs: np.ndarray              # (3,)   J1..J3 の軸 z 成分の符号
    lower: np.ndarray              # (4,)   関節下限 [rad]
    upper: np.ndarray              # (4,)   関節上限 [rad]
    j4_rpy: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    j4_axis: Tuple[float, float, float] = (0.0, 0.0, 1.0)
    tool_rpy: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    joint_names: Tuple[str, ...] = ('J1', 'J2', 'J3', 'J4')
    # 派生値
    _l1: float = field(init=False)
    _l2: float = field(init=False)
    _c1: float = field(init=False)
    _c2: float = field(init=False)

    def __post_init__(self):
        o2, o3 = self.origins[1], self.origins[2]
        self._l1, self._c1 = float(np.hypot(*o2)), math.atan2(o2[1], o2[0])
        self._l2, self._c2 = float(np.hypot(*o3)), math.atan2(o3[1], o3[0])

    # ── 生成 ────────────────────────────────────────────────────────────
    @classmethod
    def from_urdf(cls, path: str, joint_names=('J1', 'J2', 'J3', 'J4'),
                  tool_joint: Optional[str] = 'tool_joint') -> 'ScaraKinematics':
        root = ET.parse(path).getroot()
        joints = {j.get('name'): j for j in root.findall('joint')}

        def origin(j):
            o = j.find('origin')
            xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
            rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
            return xyz, rpy

        origins, yaws, signs, lower, upper = [], [], [], [], []
        j4_rpy, j4_axis = (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)
        for i, name in enumerate(joint_names):
            if name not in joints:
                raise ValueError(f'URDF に関節 {name} がありません: {path}')
            j = joints[name]
            xyz, rpy = origin(j)
            ax = j.find('axis')
            axis = [float(v) for v in (ax.get('xyz') if ax is not None else '1 0 0').split()]
            lim = j.find('limit')
            lower.append(float(lim.get('lower')))
            upper.append(float(lim.get('upper')))
            origins.append(xyz[:2])
            if i < 3:
                if abs(rpy[0]) > 1e-6 or abs(rpy[1]) > 1e-6:
                    raise ValueError(f'{name}: origin の roll/pitch が 0 でない (SCARA と見なせない)')
                if abs(abs(axis[2]) - 1.0) > 1e-6:
                    raise ValueError(f'{name}: 軸が鉛直でない {axis}')
                yaws.append(rpy[2])
                signs.append(math.copysign(1.0, axis[2]))
            else:
                j4_rpy, j4_axis = tuple(rpy), tuple(axis)

        tool_rpy = (0.0, 0.0, 0.0)
        if tool_joint and tool_joint in joints:
            xyz, rpy = origin(joints[tool_joint])
            if np.hypot(xyz[0], xyz[1]) > 1e-9 or abs(xyz[2]) > 1e-9:
                raise ValueError(f'{tool_joint}: tool0 が J4 の原点からずれている (未対応)')
            tool_rpy = tuple(rpy)

        return cls(origins=np.array(origins), yaws=np.array(yaws), signs=np.array(signs),
                   lower=np.array(lower), upper=np.array(upper), j4_rpy=j4_rpy,
                   j4_axis=j4_axis, tool_rpy=tool_rpy, joint_names=tuple(joint_names))

    # ── 順運動学 ────────────────────────────────────────────────────────
    def headings(self, q: Sequence[float]) -> Tuple[float, float, float]:
        a1 = self.yaws[0] + self.signs[0] * q[0]
        a2 = a1 + self.yaws[1] + self.signs[1] * q[1]
        a3 = a2 + self.yaws[2] + self.signs[2] * q[2]
        return a1, a2, a3

    def fk(self, q: Sequence[float]) -> np.ndarray:
        """手先 (tool0) の [x, y, yaw]. yaw は link3 の向き (= α3)."""
        a1, a2, a3 = self.headings(q)
        o = self.origins
        p = o[0] + rot2(a1) @ o[1] + rot2(a2) @ o[2] + rot2(a3) @ o[3]
        return np.array([p[0], p[1], wrap(a3)])

    def tool_rotation(self, q: Sequence[float]) -> np.ndarray:
        """ベース座標から見た tool0 の姿勢 (3x3)."""
        a3 = self.headings(q)[2]
        rz = np.eye(3)
        rz[:2, :2] = rot2(a3)
        return rz @ rpy_matrix(*self.j4_rpy) @ axis_angle(self.j4_axis, q[3]) @ rpy_matrix(*self.tool_rpy)

    def elbow(self, q: Sequence[float]) -> float:
        """肘角 (link1 と link2 の向きの差). 0 でアームが伸びきる (特異点)."""
        return wrap(self.yaws[1] + self.signs[1] * q[1] + self._c2 - self._c1)

    def jacobian(self, q: Sequence[float]) -> np.ndarray:
        """[x, y, yaw] の J1..J3 に対するヤコビアン (3x3)."""
        a1, a2, a3 = self.headings(q)
        o = self.origins
        r1 = rot2(a1) @ o[1] + rot2(a2) @ o[2] + rot2(a3) @ o[3]
        r2 = rot2(a2) @ o[2] + rot2(a3) @ o[3]
        r3 = rot2(a3) @ o[3]
        J = np.zeros((3, 3))
        for i, r in enumerate((r1, r2, r3)):
            J[0, i] = -r[1] * self.signs[i]
            J[1, i] = r[0] * self.signs[i]
            J[2, i] = self.signs[i]
        return J

    # ── 逆運動学 ────────────────────────────────────────────────────────
    def ik(self, pose: Sequence[float], elbow_sign: float,
           q_ref: Optional[Sequence[float]] = None) -> Optional[np.ndarray]:
        """[x, y, yaw] -> [q1, q2, q3] (J4 は扱わない). 届かなければ None.

        elbow_sign: 肘の向き (+1 / -1)。特異点をまたいで解が切り替わらないよう固定して使う。
        q_ref: 各関節を ±2π の範囲で q_ref に最も近い値に揃える (省略時は (-π, π])。
        """
        x, y, phi = pose
        o = self.origins
        p3 = np.array([x, y]) - o[0] - rot2(phi) @ o[3]
        r2 = float(p3 @ p3)
        l1, l2 = self._l1, self._l2
        c = (r2 - l1 * l1 - l2 * l2) / (2 * l1 * l2)
        if c > 1.0 or c < -1.0:
            return None
        beta = math.copysign(math.acos(c), elbow_sign)  # (α2+c2) - (α1+c1)
        A = math.atan2(p3[1], p3[0]) - math.atan2(l2 * math.sin(beta), l1 + l2 * math.cos(beta))
        a1 = A - self._c1
        a2 = A + beta - self._c2
        q = np.array([
            (a1 - self.yaws[0]) / self.signs[0],
            (a2 - a1 - self.yaws[1]) / self.signs[1],
            (phi - a2 - self.yaws[2]) / self.signs[2],
        ])
        for i in range(3):
            ref = 0.0 if q_ref is None else q_ref[i]
            q[i] = ref + wrap(q[i] - ref)
        return q

    def within_limits(self, q: Sequence[float], margin: float = 0.0) -> bool:
        n = len(q)
        return bool(np.all(np.asarray(q) >= self.lower[:n] + margin)
                    and np.all(np.asarray(q) <= self.upper[:n] - margin))
