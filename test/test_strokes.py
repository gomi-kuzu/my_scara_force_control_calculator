"""打鍵の検出・キーの判定・次のキーのラベル付け・シーケンサーのテスト."""
import math
import os

import numpy as np
import pytest

from my_scara_force_control_calculator.kinematics import ScaraKinematics
from my_scara_force_control_calculator.strokes import (
    Key, KeyMap, StrokeDetector, detect_strokes, next_key_labels)

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'sampler_keys.yaml')
HOME = np.radians([73.0, 71.5, -1.5, 0.0])


@pytest.fixture(scope='module')
def kin(urdf_path):
    return ScaraKinematics.from_urdf(urdf_path)


@pytest.fixture(scope='module')
def km():
    return KeyMap.from_yaml(CONFIG)


def _q(kin, x_mm, y_mm, j4_deg):
    q = kin.ik([x_mm / 1000.0, y_mm / 1000.0, 0.0], 1.0, HOME[:3])
    assert q is not None
    return np.r_[q, math.radians(j4_deg)]


def _trajectory(kin, presses, dt=0.02):
    """(y, J4) のキーを順に 1 回ずつ押す参照の列: 140 mm で狙いを合わせ 152 mm まで突いて戻る."""
    ts, qs, t = [], [], 0.0
    for y, j4 in presses:
        xs = np.r_[np.full(10, 140.0), np.linspace(140, 152, 15), np.linspace(152, 140, 15),
                   np.full(10, 140.0)]
        for x in xs:
            ts.append(t)
            qs.append(_q(kin, x, y, j4))
            t += dt
    return ts, qs


def test_config_matches_melody(km):
    assert km.melody_labels() == ['2', 'intra', '.', 'intra', '2', '2', '2',
                                  'intra', 'intra', 'intra', '2', '5', '5']
    assert km.task('intra') == 'Press the "intra" key.'


def test_classify(km):
    assert km.classify(-10, -10) == 'intra'
    assert km.classify(16, 12) == '2'
    assert km.classify(34, -10) == '.'
    assert km.classify(13, 27.7) == '5'
    assert km.classify(16, 20.5) == '5'          # ミとソの間ならより近い方
    assert km.classify(-60, 0) is None           # どのキーからも遠い


def test_melody_must_use_known_notes():
    with pytest.raises(ValueError):
        KeyMap(keys=[Key('2', 'ミ', 0, 0)], melody=['ミ', 'ファ'])


def test_detects_each_press_once_with_its_key(kin, km):
    presses = [(16, 12), (-10, -10), (34, -10), (-10, -10), (13, 27.7)]
    ts, qs = _trajectory(kin, presses)
    st = detect_strokes(kin, km, ts, qs)
    assert [s.key for s in st] == ['2', 'intra', '.', 'intra', '5']
    for s in st:
        assert s.depth_mm == pytest.approx(12.0, abs=0.5)
        assert 0 < s.t_detect - s.t_peak < 0.2        # 3 mm 戻った時点で検出
        assert s.x_mm == pytest.approx(152.0, abs=0.5)


def test_small_wobble_is_not_a_stroke(kin, km):
    xs = [140, 141, 142, 141, 140, 141, 142, 141.5]  # 3 mm 未満の前後動
    qs = [_q(kin, x, 16, 12) for x in xs]
    assert detect_strokes(kin, km, np.arange(len(xs)) * 0.02, qs) == []


def test_detector_is_online(kin, km):
    """1 サンプルずつ入れて、戻り始めて 3 mm 下がったサンプルで初めて返す."""
    det = StrokeDetector(kin, km)
    xs = [140, 145, 150, 152, 151, 150, 149.5, 148.9]
    out = [det.update(i * 0.02, _q(kin, x, 16, 12)) for i, x in enumerate(xs)]
    assert all(o is None for o in out[:-1])
    assert out[-1] is not None and out[-1].t_peak == pytest.approx(3 * 0.02)


def test_next_key_labels_switch_at_detection(kin, km):
    ts, qs = _trajectory(kin, [(16, 12), (-10, -10)])
    st = detect_strokes(kin, km, ts, qs)
    frames = [0.0, st[0].t_peak, st[0].t_detect - 1e-3, st[0].t_detect, st[0].t_detect + 0.1,
              st[1].t_detect, st[1].t_detect + 0.5]
    assert next_key_labels(frames, st) == ['2', '2', '2', 'intra', 'intra', None, None]


# ── シーケンサー ────────────────────────────────────────────────────────
rclpy = pytest.importorskip('rclpy')
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import String  # noqa: E402


@pytest.fixture
def ctx():
    context = rclpy.Context()
    rclpy.init(context=context)
    yield context
    rclpy.shutdown(context=context)


def _sequencer(ctx, urdf_path, mode, **extra):
    from my_scara_force_control_calculator.sequencer_node import SequencerNode
    node = SequencerNode(context=ctx, parameter_overrides=[
        Parameter('keys_config', value=os.path.abspath(CONFIG)),
        Parameter('urdf_path', value=urdf_path), Parameter('mode', value=mode),
        Parameter('midi_port', value='no-such-midi-port-for-test')]
        + [Parameter(k, value=v) for k, v in extra.items()])
    node.tasks = []
    node._task_pub.publish = lambda m: node.tasks.append(m.data)
    return node


def _feed(node, ts, qs):
    for t, q in zip(ts, qs):
        js = JointState(name=['J1', 'J2', 'J3', 'J4'], position=[float(v) for v in q])
        js.header.stamp.sec = int(t)
        js.header.stamp.nanosec = int((t - int(t)) * 1e9)
        node._on_reference(js)


def test_manual_sequencer_steps_and_ignores_strokes(ctx, urdf_path, kin):
    node = _sequencer(ctx, urdf_path, 'manual')
    _feed(node, *_trajectory(kin, [(16, 12)]))
    assert node.index == 0                           # manual では打鍵で進まない
    assert node.next()[0] and node.tasks[-1] == 'Press the "intra" key.'
    node.prev()
    assert node.index == 0 and node.tasks[-1] == 'Press the "2" key.'
    for _ in range(13):
        node.next()
    assert node.done and not node.next()[0]
    node.reset()
    assert node.index == 0
    node.destroy_node()


def test_auto_sequencer_advances_only_on_expected_key_while_running(ctx, urdf_path, kin):
    node = _sequencer(ctx, urdf_path, 'auto')
    _feed(node, *_trajectory(kin, [(16, 12)]))
    assert node.index == 0                           # ポリシーが動いていない間は数えない
    node._on_policy_status(String(data='running'))
    ts, qs = _trajectory(kin, [(16, 12), (34, -10), (-10, -10), (-10, -10)])
    _feed(node, [t + 100 for t in ts], qs)
    # ミ (正解) -> ド (違う: 進まない) -> レ (正解) -> レ (次はドなので進まない)
    assert node.index == 2 and node.tasks[-1] == 'Press the "." key.'
    node.destroy_node()


def test_config_midi_notes_match_the_song(km):
    notes = [next(k.midi_note for k in km.keys if k.label == lab) for lab in km.melody_labels()]
    assert notes == [61, 59, 57, 59, 61, 61, 61, 59, 59, 59, 61, 64, 64]
    assert km.label_of_midi(57) == '.' and km.label_of_midi(60) is None


class _Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def test_midi_sequencer_immediate(ctx, urdf_path):
    node = _sequencer(ctx, urdf_path, 'midi', midi_switch='immediate')
    node.on_midi_note(61)
    assert node.index == 0                           # ポリシー停止中は数えない
    node._on_policy_status(String(data='running'))
    node.on_midi_note(61)                            # ミ: 正解
    node.on_midi_note(61)                            # 次はレなので進まない
    node.on_midi_note(60)                            # キーにない音
    node.on_midi_note(59)                            # レ: 正解
    assert node.index == 2 and node.tasks[-1] == 'Press the "." key.'
    node.destroy_node()


def test_midi_sequencer_waits_for_retract(ctx, urdf_path, kin):
    node = _sequencer(ctx, urdf_path, 'midi')
    clock = node._now = _Clock()
    node._on_policy_status(String(data='running'))
    ts, qs = _trajectory(kin, [(16, 12)])
    peak = int(np.argmax([kin.fk(q)[0] for q in qs]))
    _feed(node, ts[:peak + 1], qs[:peak + 1])        # 突いた所で音が鳴る
    node.on_midi_note(61)
    assert node.index == 0                           # 戻り始めるまで待つ
    _feed(node, ts[peak + 1:], qs[peak + 1:])         # 戻り始め = 打鍵の検出
    assert node.index == 1

    # 打鍵が音より先に検出された場合は、音が来た時点で進む
    ts, qs = _trajectory(kin, [(-10, -10)])
    _feed(node, [t + 100 for t in ts], qs)
    clock.t += 0.3
    node.on_midi_note(59)
    assert node.index == 2

    # 鳴らなかった打鍵 (押し損ね) では進まない。古い打鍵は音と結び付けない
    _feed(node, [t + 200 for t in ts], qs)
    clock.t += 5.0
    node.on_midi_note(57)
    assert node.index == 2 and node._pending is not None
    clock.t += 1.5                                   # 打鍵が検出されないまま時間切れ
    node._tick()
    assert node.index == 3
    node.destroy_node()
