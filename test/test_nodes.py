"""ノード単体のテスト (ROS 2 が必要。実機・ゲームパッドは不要)."""
import math

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import TwistStamped, WrenchStamped  # noqa: E402
from sensor_msgs.msg import JointState, Joy  # noqa: E402

from my_scara_force_control_calculator.cartesian_controller_node import (  # noqa: E402
    CartesianControllerNode)
from my_scara_force_control_calculator.joy_teleop_node import JoyTeleopNode  # noqa: E402


@pytest.fixture
def ctx():
    context = rclpy.Context()
    rclpy.init(context=context)
    yield context
    rclpy.shutdown(context=context)


def _controller(ctx, urdf_path, **params):
    from rclpy.parameter import Parameter
    overrides = [Parameter('urdf_path', value=urdf_path)]
    overrides += [Parameter(k, value=v) for k, v in params.items()]
    return CartesianControllerNode(context=ctx, parameter_overrides=overrides)


def _init(node, q_deg):
    js = JointState(name=['J1', 'J2', 'J3', 'J4'], position=[math.radians(v) for v in q_deg])
    node._on_state(js)


def _twist(vx=0.0, vy=0.0, wz=0.0, wt=0.0):
    m = TwistStamped()
    m.twist.linear.x, m.twist.linear.y = vx, vy
    m.twist.angular.z, m.twist.angular.y = wz, wt
    return m


def test_controller_moves_tool_in_x(ctx, urdf_path):
    node = _controller(ctx, urdf_path)
    try:
        _init(node, [60, 60, 0, 0])
        x0 = node._kin.fk(node._q)
        for _ in range(25):           # 0.5 s, 10 mm/s
            node._on_twist(_twist(vx=0.01))
            node._loop()
        x1 = node._kin.fk(node._q)
        assert x1[0] - x0[0] == pytest.approx(0.005, abs=2e-4)
        assert abs(x1[1] - x0[1]) < 1e-6 and abs(x1[2] - x0[2]) < 1e-6
    finally:
        node.destroy_node()


def test_controller_respects_limits_and_singularity(ctx, urdf_path):
    node = _controller(ctx, urdf_path)
    try:
        _init(node, [0, 30, 0, 0])
        for _ in range(1000):        # 伸ばす方向に押し続ける
            node._on_twist(_twist(vx=0.05))
            node._loop()
            assert node._kin.within_limits(node._q)
        assert abs(node._kin.elbow(node._q)) >= math.radians(5.0) - 1e-9
        # 戻る方向には動ける
        q_before = node._q.copy()
        for _ in range(10):
            node._on_twist(_twist(vx=-0.02))
            node._loop()
        assert not np.allclose(node._q, q_before)
    finally:
        node.destroy_node()


def test_controller_joint_speed_cap(ctx, urdf_path):
    node = _controller(ctx, urdf_path, max_joint_velocity_deg_s=30.0)
    try:
        _init(node, [0, -30, 0, 0])   # 特異点の近く (関節が速く回りやすい)
        for _ in range(50):
            q0 = node._q.copy()
            node._on_twist(_twist(vy=0.05))
            node._loop()
            assert np.max(np.abs(node._q - q0)) <= math.radians(30.0) * 0.02 + 1e-9
    finally:
        node.destroy_node()


def test_admittance_yields_and_returns(ctx, urdf_path):
    node = _controller(ctx, urdf_path)
    try:
        _init(node, [60, 60, 0, 0])
        x0 = node._kin.fk(node._q)
        w = WrenchStamped()
        w.header.frame_id = 'base_link'
        w.wrench.force.y = -4.0       # ベース -Y に 4 N
        for _ in range(150):
            node._on_force(w)
            node._loop()
        x1 = node._kin.fk(node._q)
        assert x1[1] - x0[1] == pytest.approx(-(4.0 - 0.3) / 200.0, abs=2e-4)  # 不感帯 0.3 N
        assert np.allclose(node._x_ref, x0)          # 操作指令の目標は動いていない
        node._force_time = None                      # 力が途絶えた (タイムアウト) とみなす
        for _ in range(150):                         # 力を抜く -> 戻る
            node._loop()
        x2 = node._kin.fk(node._q)
        assert np.allclose(x2[:2], x0[:2], atol=5e-4)
    finally:
        node.destroy_node()


def test_tool_frame_force_is_rotated(ctx, urdf_path):
    node = _controller(ctx, urdf_path)
    try:
        _init(node, [0, 0, 0, 0])
        w = WrenchStamped()
        w.header.frame_id = 'tool0'
        w.wrench.force.y = -3.0       # tool0 の -Y = この姿勢ではベースの -X
        node._on_force(w)
        expected = node._kin.tool_rotation(node._q) @ [0.0, -3.0, 0.0]
        assert np.allclose(node._force_world, expected)
        assert expected[0] < -2.9
    finally:
        node.destroy_node()


def test_joy_mapping(ctx):
    node = JoyTeleopNode(context=ctx)
    try:
        joy = Joy(axes=[0.0] * 6, buttons=[0] * 15)
        joy.buttons[11] = 1           # 上
        joy.axes[0] = 1.0             # パン
        assert node.compute(joy)[:4] == (0.0, 0.0, 0.0, 0.0)   # デッドマンなし
        joy.buttons[9] = 1            # L1 はデッドマンではない
        assert node.compute(joy)[:4] == (0.0, 0.0, 0.0, 0.0)
        joy.axes[4] = 0.3             # L2 浅い押し (しきい値未満)
        assert node.compute(joy)[:4] == (0.0, 0.0, 0.0, 0.0)
        joy.buttons[11] = 0           # 中立に戻してから
        joy.axes[0] = 0.0
        joy.axes[4] = 1.0             # L2
        node.compute(joy)
        joy.buttons[11] = 1
        joy.axes[0] = 1.0
        vx, vy, wz, wt, _, _ = node.compute(joy)
        assert vx == pytest.approx(0.02) and vy == 0.0
        assert wz == pytest.approx(0.5) and wt == 0.0
        joy.axes[4] = -1.0            # 符号が逆のドライバでも有効
        assert node.compute(joy)[0] == pytest.approx(0.02)
        joy.axes[0] = 0.1             # デッドゾーン内
        assert node.compute(joy)[2] == 0.0
    finally:
        node.destroy_node()


def test_joy_inputs_held_at_enable_are_ignored_until_neutral(ctx):
    node = JoyTeleopNode(context=ctx)
    try:
        joy = Joy(axes=[0.0] * 6, buttons=[0] * 15)
        joy.axes[1] = 0.6             # スティックが倒れたまま (または中立に戻っていない値)
        joy.buttons[13] = 1           # 十字キー左も押したまま
        joy.axes[4] = 1.0             # この状態で L2
        assert node.compute(joy)[:4] == (0.0, 0.0, 0.0, 0.0)
        assert node.compute(joy)[:4] == (0.0, 0.0, 0.0, 0.0)   # 押し続けても無視
        joy.axes[1] = 0.0             # スティックだけ中立に戻す
        node.compute(joy)
        joy.axes[1] = 0.6             # 倒し直すと効く
        vx, vy, wz, wt, _, _ = node.compute(joy)
        assert wt != 0.0 and vy == 0.0                         # 十字キー左はまだ無視
        joy.buttons[13] = 0
        node.compute(joy)
        joy.buttons[13] = 1
        assert node.compute(joy)[1] == pytest.approx(0.02)
        joy.axes[4] = 0.0             # L2 を離して押し直すと、またその時点で確認する
        node.compute(joy)
        joy.axes[4] = 1.0
        assert node.compute(joy)[:4] == (0.0, 0.0, 0.0, 0.0)
    finally:
        node.destroy_node()


def test_joy_fake_force(ctx):
    from rclpy.parameter import Parameter
    node = JoyTeleopNode(context=ctx, parameter_overrides=[
        Parameter('fake_force_enabled', value=True), Parameter('fake_force_max', value=10.0)])
    try:
        joy = Joy(axes=[0.0] * 6, buttons=[0] * 15)
        assert node.compute(joy)[4] == 0.0
        joy.buttons[9] = 1            # L1
        assert node.compute(joy)[4] == pytest.approx(10.0)
    finally:
        node.destroy_node()


def test_joy_fake_force_on_axis(ctx):
    from rclpy.parameter import Parameter
    node = JoyTeleopNode(context=ctx, parameter_overrides=[
        Parameter('fake_force_enabled', value=True), Parameter('fake_force_max', value=10.0),
        Parameter('button_fake_force', value=-1), Parameter('axis_fake_force', value=5)])
    try:
        joy = Joy(axes=[0.0] * 6, buttons=[0] * 15)
        joy.axes[5] = 0.5
        assert node.compute(joy)[4] == pytest.approx(5.0)
        joy.axes[5] = -1.0
        assert node.compute(joy)[4] == pytest.approx(10.0)
    finally:
        node.destroy_node()


def _push(node, fx_base, fy_base):
    w = WrenchStamped()
    w.header.frame_id = 'base_link'
    w.wrench.force.x, w.wrench.force.y = fx_base, fy_base
    node._on_force(w)


def test_command_against_force_is_not_accumulated(ctx, urdf_path):
    node = _controller(ctx, urdf_path)
    try:
        _init(node, [60, 60, 0, 0])
        x0 = node._x_ref.copy()
        for _ in range(100):           # 2 s: -X に 5 N で押されながら +X と +Y に操作
            _push(node, -5.0, 0.0)
            node._on_twist(_twist(vx=0.02, vy=0.01))
            node._loop()
        assert node._x_ref[0] == pytest.approx(x0[0], abs=1e-9)   # 力に逆らう X は積まない
        assert node._x_ref[1] - x0[1] > 0.01                        # 直交する Y は積む
    finally:
        node.destroy_node()


def test_command_against_force_accumulates_when_disabled(ctx, urdf_path):
    node = _controller(ctx, urdf_path, yield_command_to_force=False)
    try:
        _init(node, [60, 60, 0, 0])
        x0 = node._x_ref.copy()
        for _ in range(50):
            _push(node, -5.0, 0.0)
            node._on_twist(_twist(vx=0.02))
            node._loop()
        assert node._x_ref[0] - x0[0] > 0.005
    finally:
        node.destroy_node()


def test_joy_home_button_needs_deadman_and_overrides(ctx):
    node = JoyTeleopNode(context=ctx)
    try:
        joy = Joy(axes=[0.0] * 6, buttons=[0] * 15)
        joy.buttons[4] = 1            # SELECT だけ: デッドマンなしでは出ない
        assert node.compute(joy)[5] is False
        joy.buttons[4] = 0
        joy.axes[4] = 1.0             # L2
        node.compute(joy)
        joy.buttons[4] = 1
        joy.buttons[11] = 1           # 十字キーと同時: 復帰が優先、速度は 0
        out = node.compute(joy)
        assert out[5] is True and out[:4] == (0.0, 0.0, 0.0, 0.0)
    finally:
        node.destroy_node()


def _home(node, on=True):
    from std_msgs.msg import Bool
    node._on_home(Bool(data=on))


def test_controller_returns_home_slowly(ctx, urdf_path):
    node = _controller(ctx, urdf_path, home_speed_deg_s=10.0,
                       home_joint_positions_deg=[60.0, 60.0, 0.0, 0.0])
    try:
        _init(node, [20, 10, 30, 10])
        home = np.radians([60, 60, 0, 0])
        prev = node._q.copy()
        for _ in range(50):           # 1 s: 最大 10 deg しか動かない
            _home(node)
            node._on_twist(_twist(vx=0.05))   # 速度指令は無視される
            node._loop()
            assert np.max(np.abs(node._q - prev)) <= math.radians(10.0) * node._dt + 1e-9
            assert node._kin.within_limits(node._q)
            prev = node._q.copy()
        assert np.degrees(np.max(np.abs(node._q - np.radians([20, 10, 30, 10])))) == pytest.approx(10.0, abs=0.2)
        for _ in range(400):          # 残り (最大 50 deg -> 5 s) を待つ
            _home(node)
            node._loop()
        assert np.allclose(node._q, home, atol=1e-6)
        _home(node, False)            # 離すと通常の操作に戻る
        node._on_twist(_twist(vx=0.01))
        node._loop()
        assert not np.allclose(node._q, home, atol=1e-6)
    finally:
        node.destroy_node()


def test_small_force_offset_does_not_block_command(ctx, urdf_path):
    """FSR のゼロ点ずれ (不感帯をわずかに超える 0.35 N) では、前向きの操作を捨てない."""
    node = _controller(ctx, urdf_path)
    try:
        _init(node, [60, 60, 0, 0])
        x0 = node._x_ref.copy()
        for _ in range(50):
            _push(node, -0.35, 0.0)
            node._on_twist(_twist(vx=0.02))
            node._loop()
        assert node._x_ref[0] - x0[0] > 0.015
    finally:
        node.destroy_node()


def test_joy_deadman_latch(ctx):
    from rclpy.parameter import Parameter
    from std_msgs.msg import String
    node = JoyTeleopNode(context=ctx, parameter_overrides=[Parameter('deadman_latch', value=True)])
    try:
        joy = Joy(axes=[0.0] * 6, buttons=[0] * 15)
        assert not node._deadman(joy)
        joy.axes[4] = 1.0                    # L2 を押す -> 保持
        assert node._deadman(joy)
        joy.axes[4] = 0.0                    # 離しても保持のまま
        node.compute(joy)
        assert node._dm_latched and node._was_enabled
        joy.buttons[11] = 1                  # 保持中も十字キーが効く
        vx = node.compute(joy)[0]
        assert vx == pytest.approx(0.02)
        joy.buttons[11] = 0
        joy.axes[4] = 1.0                    # もう一度押す -> 解除
        assert not node._deadman(joy)
        joy.axes[4] = 0.0
        assert not node._deadman(joy)

        joy.axes[4] = 1.0                    # 保持し直して、ポリシーの停止で解除
        node._deadman(joy)
        joy.axes[4] = 0.0
        node._on_policy_status(String(data='running'))
        assert node._deadman(joy)
        node._on_policy_status(String(data='stopped'))
        assert not node._deadman(joy)

        joy.axes[4] = 1.0                    # ゲームパッドの途絶で解除
        node._deadman(joy)
        node._joy = None
        node._loop()
        assert not node._dm_latched
    finally:
        node.destroy_node()


def test_joy_deadman_hold_mode_is_unchanged(ctx):
    node = JoyTeleopNode(context=ctx)
    try:
        joy = Joy(axes=[0.0] * 6, buttons=[0] * 15)
        joy.axes[4] = 1.0
        assert node._deadman(joy)
        joy.axes[4] = 0.0
        assert not node._deadman(joy)        # 既定は押している間だけ
    finally:
        node.destroy_node()
