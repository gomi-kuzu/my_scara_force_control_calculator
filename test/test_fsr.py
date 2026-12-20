import pytest

from my_scara_force_control_calculator.fsr_sensor_node import ForceConverter, parse_line


def test_parse_line():
    assert parse_line('512') == 512
    assert parse_line('SensorValue:37\r') == 37
    assert parse_line('garbage') is None


def test_zero_offset_and_calibration():
    c = ForceConverter([0, 100, 400], [0, 5, 20], cutoff_hz=0.0, deadband=0.0, zero_samples=3)
    for _ in range(3):
        assert c.update(20, 0.0) is None
    assert c.offset == 20
    assert c.update(120, 0.1) == pytest.approx(5.0)
    assert c.update(270, 0.2) == pytest.approx(12.5)
    assert c.update(10, 0.3) == 0.0      # ゼロ点より下は 0


def test_deadband_and_lowpass():
    c = ForceConverter([0, 100], [0, 10], cutoff_hz=5.0, deadband=0.5, zero_samples=0)
    assert c.update(0, 0.0) == 0.0
    f = c.update(100, 0.01)              # 1 周期では立ち上がりきらない
    assert 0.0 <= f < 10.0
    for i in range(200):
        f = c.update(100, 0.02 + i * 0.01)
    assert f == pytest.approx(10.0, rel=1e-3)


def test_invalid_table():
    with pytest.raises(ValueError):
        ForceConverter([0, 0], [0, 1], 0.0, 0.0, 0)


def test_rezero_follows_drift():
    c = ForceConverter([0, 100], [0, 10], cutoff_hz=0.0, deadband=0.0, zero_samples=2)
    for t, raw in enumerate([0, 0]):
        assert c.update(raw, t) is None
    assert c.update(58, 2) == pytest.approx(5.8)      # 何も触れていないのに 58 に上がった
    c.rezero(2)
    assert c.update(58, 3) is None and c.update(58, 4) is None
    assert c.update(58, 5) == pytest.approx(0.0)
