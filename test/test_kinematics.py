import math
import xml.etree.ElementTree as ET

import numpy as np

from my_scara_force_control_calculator.kinematics import (
    ScaraKinematics, axis_angle, rpy_matrix)


def _urdf_fk(path, q):
    """URDF の変換を素直に掛け合わせた 3 次元 FK (検証用)."""
    joints = {j.get('name'): j for j in ET.parse(path).getroot().findall('joint')}
    T = np.eye(4)
    for name, qi in zip(('J1', 'J2', 'J3', 'J4', 'tool_joint'), list(q) + [None]):
        j = joints[name]
        o = j.find('origin')
        M = np.eye(4)
        M[:3, :3] = rpy_matrix(*[float(v) for v in o.get('rpy').split()])
        M[:3, 3] = [float(v) for v in o.get('xyz').split()]
        if qi is not None:
            R = np.eye(4)
            R[:3, :3] = axis_angle([float(v) for v in j.find('axis').get('xyz').split()], qi)
            M = M @ R
        T = T @ M
    return T


def test_fk_matches_urdf(urdf_path):
    k = ScaraKinematics.from_urdf(urdf_path)
    rng = np.random.default_rng(0)
    for _ in range(500):
        q = rng.uniform(k.lower, k.upper)
        T = _urdf_fk(urdf_path, q)
        x = k.fk(q)
        assert abs(T[0, 3] - x[0]) < 1e-9 and abs(T[1, 3] - x[1]) < 1e-9
        assert np.allclose(T[:3, :3], k.tool_rotation(q), atol=1e-9)


def test_ik_roundtrip(urdf_path):
    k = ScaraKinematics.from_urdf(urdf_path)
    rng = np.random.default_rng(1)
    for _ in range(2000):
        q = rng.uniform(k.lower, k.upper)
        sign = 1.0 if k.elbow(q) >= 0 else -1.0
        qi = k.ik(k.fk(q), sign, q[:3])
        assert qi is not None
        assert np.allclose(qi, q[:3], atol=1e-9)


def test_unreachable_returns_none(urdf_path):
    k = ScaraKinematics.from_urdf(urdf_path)
    assert k.ik([1.0, 0.0, 0.0], 1.0) is None


def test_jacobian_numeric(urdf_path):
    k = ScaraKinematics.from_urdf(urdf_path)
    q = np.array([0.3, 0.5, -0.2, 0.1])
    h = 1e-6
    Jn = np.array([(k.fk(q + h * e) - k.fk(q - h * e)) / (2 * h) for e in np.eye(4)[:3]]).T
    assert np.allclose(Jn, k.jacobian(q), atol=1e-8)


def test_singularity_at_j2_minus_45(urdf_path):
    k = ScaraKinematics.from_urdf(urdf_path)
    q = [0.0, -math.pi / 4, 0.0, 0.0]
    assert abs(k.elbow(q)) < 1e-6
    assert abs(np.linalg.det(k.jacobian(q))) < 1e-9
