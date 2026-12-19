import numpy as np
import pytest

from my_scara_force_control_calculator.admittance import Admittance


def _run(adm, force, seconds, dt=0.02):
    for _ in range(int(seconds / dt)):
        e, v = adm.step(force, dt)
        adm.commit(e, v)
    return adm.e.copy()


def test_static_offset_is_f_over_k():
    adm = Admittance(1.0, 28.0, 200.0)
    e = _run(adm, [4.0, 0.0], 3.0)
    assert e[0] == pytest.approx(4.0 / 200.0, rel=1e-3)
    assert abs(e[1]) < 1e-12


def test_returns_to_zero_after_release():
    adm = Admittance(1.0, 28.0, 200.0)
    _run(adm, [4.0, 0.0], 2.0)
    e = _run(adm, [0.0, 0.0], 3.0)
    assert np.linalg.norm(e) < 1e-4


def test_critically_damped_does_not_overshoot():
    adm = Admittance(1.0, 28.0, 200.0)
    assert adm.damping_ratio == pytest.approx(0.99, abs=0.01)
    peak = 0.0
    for _ in range(300):
        e, v = adm.step([4.0, 0.0], 0.02)
        adm.commit(e, v)
        peak = max(peak, e[0])
    assert peak <= 4.0 / 200.0 * 1.01


def test_zero_stiffness_stays():
    adm = Admittance(1.0, 20.0, 0.0)
    _run(adm, [2.0, 0.0], 0.5)
    e1 = _run(adm, [0.0, 0.0], 2.0)
    assert e1[0] > 0.01
    e2 = _run(adm, [0.0, 0.0], 2.0)
    assert e2[0] == pytest.approx(e1[0], abs=1e-4)


def test_offset_saturates_and_releases_quickly():
    adm = Admittance(1.0, 28.0, 200.0, max_offset=0.03)
    e = _run(adm, [20.0, 0.0], 2.0)
    assert np.linalg.norm(e) == pytest.approx(0.03)
    e = _run(adm, [0.0, 0.0], 0.5)
    assert np.linalg.norm(e) < 0.01


def test_step_does_not_change_state_until_commit():
    adm = Admittance(1.0, 28.0, 200.0)
    adm.step([5.0, 0.0], 0.02)
    assert np.all(adm.e == 0) and np.all(adm.v == 0)
