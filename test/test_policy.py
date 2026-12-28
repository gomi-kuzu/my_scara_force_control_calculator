"""ポリシーのデプロイのテスト (GPU・チェックポイント・実機は不要。推論はダミー)."""
import math
import time

import numpy as np
import pytest

from my_scara_force_control_calculator.policy_runtime import ChunkPlayer

HOME = np.radians([73.0, 71.5, -1.5, 0.0])


def test_chunk_player_uses_capture_time_and_expires():
    p = ChunkPlayer(fps=10.0, blend_time=0.0)
    assert p.sample(0.0) is None
    p.add(100.0, np.arange(5.0)[:, None], now=100.2)    # 推論に 0.2 s かかった
    assert p.sample(100.2)[0] == pytest.approx(2.0)      # 撮影時刻からの経過分を読み飛ばす
    assert p.sample(100.25)[0] == pytest.approx(2.5)     # 線形補間
    assert p.sample(100.41) is None                      # 使い切ったら出さない


def test_chunk_player_blends_without_jump():
    p = ChunkPlayer(fps=10.0, blend_time=0.2)
    p.add(0.0, np.zeros((20, 1)), now=0.0)
    p.add(0.5, np.ones((20, 1)), now=0.6)
    v = [p.sample(t)[0] for t in (0.6, 0.7, 0.8, 0.9)]
    assert v == pytest.approx([0.0, 0.5, 1.0, 1.0])


rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import TwistStamped, WrenchStamped  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import CompressedImage, JointState  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402

from my_scara_force_control_calculator.cartesian_controller_node import (  # noqa: E402
    CartesianControllerNode)


@pytest.fixture
def ctx():
    context = rclpy.Context()
    rclpy.init(context=context)
    yield context
    rclpy.shutdown(context=context)


@pytest.fixture
def ctrl(ctx, urdf_path):
    node = CartesianControllerNode(context=ctx, parameter_overrides=[
        Parameter('urdf_path', value=urdf_path)])
    node._on_state(_js(HOME))
    node._deadman_timeout = 60.0
    node._on_deadman(Bool(data=True))
    yield node
    node.destroy_node()


def _js(q):
    return JointState(name=['J1', 'J2', 'J3', 'J4'], position=[float(v) for v in q])


def _force(node, fx):
    w = WrenchStamped()
    w.header.frame_id = 'base_link'
    w.wrench.force.x = fx
    node._on_force(w)


def _target(ctrl, dx):
    """手先を base の x に dx [m] 動かした関節角."""
    q3 = ctrl._kin.ik(ctrl._kin.fk(HOME) + [dx, 0, 0], ctrl._elbow_sign, HOME[:3])
    return np.append(q3, 0.1)


def test_reference_is_tracked_with_speed_limit(ctrl):
    tgt = _target(ctrl, 0.03)
    x_prev = ctrl._x_ref.copy()
    for _ in range(100):
        ctrl._on_reference(_js(tgt))
        ctrl._loop()
        assert np.hypot(*(ctrl._x_ref - x_prev)[:2]) <= 0.06 * ctrl._dt + 1e-9
        x_prev = ctrl._x_ref.copy()
    assert np.allclose(ctrl._q, tgt, atol=1e-6)


def test_tool_stays_compliant_while_following_reference(ctrl):
    """参照を送り続けていても、押されれば逃げ、離せば参照に戻る."""
    x0 = ctrl._kin.fk(HOME)
    for _ in range(150):
        ctrl._on_reference(_js(HOME))
        _force(ctrl, -4.0)
        ctrl._loop()
    x1 = ctrl._kin.fk(ctrl._q)
    assert x1[0] - x0[0] == pytest.approx(-(4.0 - 0.3) / ctrl._adm.stiffness, abs=5e-4)
    assert np.allclose(ctrl._x_ref, x0, atol=1e-9)      # 参照は動かない
    ctrl._force_time = None
    for _ in range(150):
        ctrl._on_reference(_js(HOME))
        ctrl._loop()
    assert np.allclose(ctrl._q, HOME, atol=2e-3)


def test_reference_does_not_push_against_contact(ctrl):
    """接触中 (1 N 超) は、力に逆らう向きに x_ref を進めない (収集時の操作と同じ規則)."""
    x0 = ctrl._x_ref.copy()
    for _ in range(100):
        ctrl._on_reference(_js(_target(ctrl, 0.03)))
        _force(ctrl, -3.0)
        ctrl._loop()
    assert ctrl._x_ref[0] == pytest.approx(x0[0], abs=1e-9)


def test_offset_returns_at_joint_limit_with_outward_reference(ctrl):
    """J1 の端で外向きの参照が続いていても、力を抜けば e は 0 に戻る (手先が固まらない)."""
    out = _js(HOME + np.radians([40.0, 0.0, 0.0, 0.0]))
    for _ in range(300):
        ctrl._on_reference(out)
        ctrl._loop()
    j = ctrl._kin.jacobian(ctrl._q)[:2, 0]
    u = j / np.linalg.norm(j)                            # J1 が増える向き
    w = WrenchStamped()
    w.header.frame_id = 'base_link'
    w.wrench.force.x, w.wrench.force.y = (float(-5.0 * c) for c in u)
    for _ in range(100):                                 # 内側へ押す -> 逃げる
        ctrl._on_reference(out)
        ctrl._on_force(w)
        ctrl._loop()
    assert np.linalg.norm(ctrl._adm.e) > 0.02
    ctrl._force_time = None
    for _ in range(200):
        ctrl._on_reference(out)
        ctrl._loop()
        assert ctrl._kin.within_limits(ctrl._q)
    assert np.linalg.norm(ctrl._adm.e) < 1e-3


def test_reference_cancel_timeout_and_manual_priority(ctrl):
    tgt = _js(_target(ctrl, 0.03))
    ctrl._on_reference(tgt)
    ctrl._loop()
    ctrl._on_reference(JointState())                     # 取り消し
    x = ctrl._x_ref.copy()
    ctrl._loop()
    assert np.allclose(ctrl._x_ref, x)
    ctrl._on_reference(tgt)
    ctrl._ref_time -= 1.0                                # 途絶
    ctrl._loop()
    assert np.allclose(ctrl._x_ref, x)
    ctrl._on_reference(tgt)
    tw = TwistStamped()
    tw.twist.linear.x = -0.02                            # 手動が優先
    ctrl._on_twist(tw)
    ctrl._loop()
    assert ctrl._x_ref[0] < x[0]


def test_controller_stops_on_deadman_release_even_if_references_keep_coming(ctrl):
    """ポリシーが別の PC で、離したことが伝わらず参照が届き続けても、その場で止まる."""
    tgt = _js(_target(ctrl, 0.03))
    ctrl._on_reference(tgt)
    ctrl._loop()
    x = ctrl._x_ref.copy()
    ctrl._on_deadman(Bool(data=False))
    for _ in range(10):
        ctrl._on_reference(tgt)
        ctrl._loop()
    assert np.allclose(ctrl._x_ref, x)
    ctrl._on_deadman(Bool(data=True))                    # 押し直しても古い参照では動かない
    ctrl._loop()
    assert np.allclose(ctrl._x_ref, x)
    ctrl._on_reference(tgt)
    ctrl._loop()
    assert not np.allclose(ctrl._x_ref, x)
    x = ctrl._x_ref.copy()
    ctrl._deadman_time -= 100.0                          # ゲームパッドのノードが止まった
    ctrl._on_reference(tgt)
    ctrl._loop()
    assert np.allclose(ctrl._x_ref, x)


def test_bad_references_are_ignored(ctrl):
    ctrl._on_reference(_js([math.nan, 1.0, 0.0, 0.0]))
    assert ctrl._ref_target is None
    ctrl._on_reference(_js(np.radians([0.0, -90.0, 0.0, 0.0])))    # 肘が逆
    assert ctrl._ref_target is None
    ctrl._on_reference(_js(np.radians([170.0, 71.5, -1.5, 0.0])))  # 範囲外は端に丸めて追従できる
    for _ in range(20):
        ctrl._loop()
    assert ctrl._q[0] > HOME[0]


# ── ポリシーのノード ─────────────────────────────────────────────────────
class FakeRunner:
    state_min = action_min = HOME - 0.3
    state_max = action_max = HOME + 0.3

    def __init__(self):
        self.out = HOME + 0.05

    def infer(self, rgb, state, task):
        return np.tile(self.out, (50, 1))


@pytest.fixture
def policy(ctx):
    pytest.importorskip('cv2')
    from my_scara_force_control_calculator.policy_node import PolicyNode
    node = PolicyNode(runner=FakeRunner(), context=ctx,
                      parameter_overrides=[Parameter('single_task', value='test')])
    node.sent = []
    node._pub.publish = node.sent.append
    yield node
    node.destroy_node()


def _feed(node, q=HOME, deadman=True, force=True):
    import cv2
    now = node.get_clock().now().to_msg()
    js = _js(q)
    js.header.stamp = now
    node._on_state(js)
    img = CompressedImage(format='jpeg')
    img.header.stamp = now
    img.data = cv2.imencode('.jpg', np.zeros((480, 640, 3), np.uint8))[1].tobytes()
    node._on_image(img)
    node._on_deadman(Bool(data=deadman))
    if force:
        node._on_force(WrenchStamped())


def _run(node, sec=0.3, **kw):
    node.sent.clear()
    end = time.monotonic() + sec
    while time.monotonic() < end:
        _feed(node, **kw)
        node._tick()
        time.sleep(0.02)
    return [m for m in node.sent if m.name]


def test_policy_moves_only_while_started_and_deadman_held(policy):
    assert _run(policy) == []                            # 開始前
    assert policy.start()[0]
    out = _run(policy)
    assert out and np.allclose(out[-1].position, HOME + 0.05)
    _feed(policy, deadman=False)
    policy.sent.clear()
    policy._tick()
    assert len(policy.sent) == 1 and not policy.sent[0].name   # すぐ取り消しを送る
    assert _run(policy, deadman=False) == []
    assert _run(policy)                                  # 押し直すと再開
    policy.stop()
    assert _run(policy) == []


def test_policy_pauses_on_manual_input(policy):
    _feed(policy)
    policy.start()
    assert _run(policy)
    tw = TwistStamped()
    tw.twist.linear.x = 0.02
    policy._on_twist(tw)
    assert _run(policy, sec=0.1) == []


def test_policy_refuses_to_start_without_force_or_out_of_range(policy):
    _feed(policy, force=False)
    ok, why = policy.start()
    assert not ok and 'tool_force' in why
    _feed(policy, q=HOME - 0.8)
    ok, why = policy.start()
    assert not ok and '範囲外' in why


def test_policy_output_is_clipped_to_training_range(policy):
    policy._runner.out = HOME + 1.0
    _feed(policy)
    policy.start()
    out = _run(policy)
    assert np.allclose(out[-1].position, HOME + 0.3 + math.radians(2.0))


def test_task_change_discards_chunk_and_replans_with_new_task(policy):
    seen = []
    orig = policy._runner.infer
    policy._runner.infer = lambda rgb, state, task: (seen.append(task), orig(rgb, state, task))[1]
    _feed(policy)
    policy.start()
    assert _run(policy)
    policy._infer_once()
    assert seen and seen[-1] == 'test'
    policy.set_task('Press the "2" key.')
    assert policy._player.start is None              # 前の指示のチャンクは捨てる
    assert policy._infer_once()                      # replan_interval を待たずに推論する
    assert seen[-1] == 'Press the "2" key.'
    policy.set_task('Press the "2" key.')            # 同じ文なら何もしない
    assert policy._player.start is not None
    policy.set_parameters([Parameter('single_task', value='Press the "5" key.')])
    assert policy._task == 'Press the "5" key.' and policy._player.start is None


def test_policy_needs_a_task_to_start(ctx):
    pytest.importorskip('cv2')
    from my_scara_force_control_calculator.policy_node import PolicyNode
    node = PolicyNode(runner=FakeRunner(), context=ctx)
    node._pub.publish = lambda m: None
    _feed(node)
    ok, why = node.start()
    assert not ok and 'タスク文' in why
    node.set_task('Press the "2" key.')
    assert node.start()[0]
    node.destroy_node()
