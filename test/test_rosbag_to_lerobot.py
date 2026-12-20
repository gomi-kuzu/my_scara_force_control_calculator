import numpy as np

from my_scara_force_control_calculator.rosbag_to_lerobot import (
    ACTION_TOPIC, CAMERA_TOPIC, STATE_TOPIC, Series, _int_list, nearest, plan_episode,
)

MS = 1_000_000


def _series(t0_ms, period_ms, n, values):
    return Series([int((t0_ms + k * period_ms) * MS) for k in range(n)], [values(k) for k in range(n)])


def _episode(move_from=30, move_to=60):
    def act(k):
        frac = min(max((k - move_from) / (move_to - move_from), 0.0), 1.0)
        return np.array([frac, 0, 0, 0], dtype=np.float32)
    cam = _series(0, 1000 / 30, 100, lambda k: b'')
    st = _series(500, 20, 200, lambda k: act(k * 20 * 30 // 1000))       # 0.5 s 遅れて始まる
    ac = _series(500, 20, 200, lambda k: act(k * 20 * 30 // 1000))
    return {CAMERA_TOPIC: cam, STATE_TOPIC: st, ACTION_TOPIC: ac}


def test_nearest():
    s = [0, 10, 20]
    assert [nearest(s, t) for t in (-5, 4, 6, 25)] == [0, 0, 1, 2]


def test_overlap_trim_and_sync():
    p = plan_episode(_episode(), tol_ms=20, lag_ms=0, trim_idle=False, idle_pad_s=0, idle_eps_rad=0.01)
    assert p.trimmed_overlap == 15                     # 最初の 0.5 s (15 枚) はトピックがそろっていない
    assert p.dropped_sync == 0 and max(p.gap_ms) <= 10.0
    assert len(p.base) == 85


def test_idle_trim_keeps_padding():
    p = plan_episode(_episode(), tol_ms=20, lag_ms=0, trim_idle=True, idle_pad_s=0.1, idle_eps_rad=0.01)
    assert p.trimmed_idle_head > 0 and p.trimmed_idle_tail > 0
    assert len(p.base) < 85


def test_int_list():
    assert _int_list('0-2,5') == [0, 1, 2, 5]


def test_plot_timing_writes_png(tmp_path):
    from my_scara_force_control_calculator.rosbag_to_lerobot import plot_timing
    s = _episode()
    for ser in s.values():
        ser.recv = list(ser.stamps)
    p = plan_episode(s, tol_ms=20, lag_ms=0, trim_idle=True, idle_pad_s=0.1, idle_eps_rad=0.01)
    out = plot_timing('ep', s, p, 30, 20.0, 0.0, tmp_path / 't.png', 0.0, -1)
    assert out is not None and out.stat().st_size > 0
