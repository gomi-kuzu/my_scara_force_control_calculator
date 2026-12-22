"""学習済みポリシー (SmolVLA) -> 参照関節角. アドミッタンスは scara_cartesian_controller が受け持つ.

    /scara/camera/wrist/image_raw/compressed ─┐
    /scara/joint_states ──────────────────────┴▶ 推論 (別スレッド, GPU) ─▶ アクションチャンク
                                                                              │ 補間・つなぎ
    /scara/cmd_reference_joints (JointState, rad) ◀── publish_rate で配信 ────┘
          │
          ▼  scara_cartesian_controller:  x_ref = FK(参照),  x_cmd = x_ref + e (アドミッタンス)
    /scara/joint_commands

ポリシーの action は、学習データと同じく「アドミッタンスのずれ e を含まない参照」。
関節指令 (/scara/joint_commands) に直接流してはいけない (手先が柔らかくならない)。

動くのは、開始 (~/start, ~/toggle, ゲームパッドの R1) していて、次をすべて満たす間だけ:
  - デッドマン (L2) を押している          - 手動操作・基本姿勢への復帰をしていない
  - 関節角・画像・力が途絶えていない
満たさなくなったらその場で止まり、満たせばその時点の観測から推論し直して再開する。

タスク文 (指示文) は single_task パラメータか task_topic (std_msgs/String, scara_sequencer が出す) で
動作中に差し替えられる。差し替えたら今のチャンクと推論中の結果を捨て、新しい指示ですぐに推論し直す
(前の指示のチャンクを最後まで実行すると、同じキーを余計に押すことがあるため)。

dry_run:=true では参照を ~/dry_run_reference にだけ出す (ロボットは動かない)。手動で操作しながら、
/scara_cartesian_controller/reference_joint_states と見比べられる。
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped, WrenchStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from .policy_runtime import ChunkPlayer, PolicyRunner
# 学習データの変換と同じ関数で観測を作る (関節の並び・時刻合わせ・画像のデコード)
from .rosbag_to_lerobot import CAMERA_TOPIC, JOINTS, STATE_TOPIC, _decode, _joint_vec, nearest


def _stamp(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class PolicyNode(Node):
    def __init__(self, runner=None, **kwargs):
        super().__init__('scara_policy', **kwargs)
        p = self.declare_parameter
        p('policy_path', '')
        p('device', 'cuda:0')
        p('single_task', '')               # 学習データのタスク文と同じ文。動作中も ros2 param set で変えられる
        p('task_topic', '/scara/policy_task')  # ここに来た文で single_task を上書き (scara_sequencer)
        p('dry_run', False)
        p('fps', 30.0)
        p('publish_rate', 50.0)
        p('replan_interval', 0.5)
        p('blend_time', 0.2)
        p('require_deadman', True)
        p('require_force', True)
        p('state_timeout', 0.2)
        p('image_timeout', 0.3)
        p('force_timeout', 0.5)
        p('input_timeout', 0.3)
        p('start_margin_deg', 5.0)
        p('action_margin_deg', 2.0)
        p('max_duration', 120.0)
        p('state_topic', STATE_TOPIC)
        p('camera_topic', CAMERA_TOPIC)
        p('reference_command_topic', '/scara/cmd_reference_joints')
        p('deadman_topic', '/scara/deadman')
        p('twist_topic', '/scara/cmd_twist')
        p('home_topic', '/scara/home_request')
        p('force_topic', '/scara/tool_force')

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self._cfg = {n: g(n) for n in (
            'dry_run', 'replan_interval', 'require_deadman', 'require_force', 'state_timeout',
            'image_timeout', 'force_timeout', 'input_timeout', 'max_duration')}
        self._task = g('single_task')
        if runner is None:
            if not g('policy_path'):
                raise RuntimeError('policy_path (pretrained_model のディレクトリ) を指定してください')
            self.get_logger().info(f'読み込み中: {g("policy_path")} ({g("device")})')
            runner = PolicyRunner(g('policy_path'), g('device'))
        self._runner = runner
        # 1 回目の推論は遅いので、起動時に済ませておく
        for _ in range(2):
            t = time.monotonic()
            chunk = runner.infer(np.zeros((480, 640, 3), np.uint8),
                                 (runner.state_min + runner.state_max) / 2, self._task or 'warm up')
            infer_s = time.monotonic() - t
        if chunk.ndim != 2 or chunk.shape[1] != len(JOINTS):
            raise RuntimeError(f'ポリシーの出力が J1..J4 ではありません: {chunk.shape}')
        horizon = len(chunk) / float(g('fps'))
        if self._cfg['replan_interval'] + 2 * infer_s > horizon:
            self.get_logger().warn(
                f'推論 {infer_s:.2f} s + 間隔 {self._cfg["replan_interval"]} s がチャンク長 '
                f'{horizon:.2f} s に近く、途中で止まることがあります')
        am = math.radians(float(g('action_margin_deg')))
        self._act_lo, self._act_hi = runner.action_min - am, runner.action_max + am
        self._start_margin = math.radians(float(g('start_margin_deg')))

        # コールバック・タイマーは 1 スレッド、推論は別スレッド。共有する状態は _lock で守る
        self._lock = threading.Lock()
        self._player = ChunkPlayer(float(g('fps')), float(g('blend_time')))
        self._states = deque(maxlen=50)     # (stamp [ns], q)
        self._image = None                  # (stamp [s], jpeg)
        self._force_time = None
        self._deadman = (False, -1e9)
        self._manual_time = -1e9
        self._home_time = -1e9
        self._active = False
        self._start_time = 0.0
        self._reason = None                 # 止まっている理由 (None = 動いてよい)
        self._epoch = 0                     # 止まるたびに増やす。推論中に止まったら結果を捨てる
        self._status = None
        self._infer_ms = deque(maxlen=20)

        q1 = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        out = '~/dry_run_reference' if self._cfg['dry_run'] else g('reference_command_topic')
        self._pub = self.create_publisher(JointState, out, q1)
        self._status_pub = self.create_publisher(String, '~/status', latched)
        self.create_subscription(JointState, g('state_topic'), self._on_state, q1)
        self.create_subscription(CompressedImage, g('camera_topic'), self._on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, g('deadman_topic'), self._on_deadman, 10)
        self.create_subscription(TwistStamped, g('twist_topic'), self._on_twist, 10)
        self.create_subscription(Bool, g('home_topic'), self._on_home, 10)
        self.create_subscription(WrenchStamped, g('force_topic'), self._on_force, 10)
        self.create_subscription(String, g('task_topic'), lambda m: self.set_task(m.data), latched)
        self.add_on_set_parameters_callback(self._on_params)
        self.create_service(Trigger, '~/start', lambda rq, rs: self._reply(rs, *self.start()))
        self.create_service(Trigger, '~/stop', lambda rq, rs: self._reply(rs, *self.stop()))
        self.create_service(Trigger, '~/toggle', lambda rq, rs: self._reply(
            rs, *(self.stop() if self._active else self.start())))
        self.create_timer(1.0 / float(g('publish_rate')), self._tick)
        self._quit = threading.Event()
        self._thread = threading.Thread(target=self._infer_loop, daemon=True)
        self._thread.start()
        self._set_status('stopped')
        self.get_logger().info(
            f'準備完了 (推論 {infer_s * 1000:.0f} ms, チャンク {horizon:.2f} s, 出力 {out}). '
            f'タスク: "{self._task}" (差し替え: {g("task_topic")})')

    # ── 入力 ────────────────────────────────────────────────────────────
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_state(self, msg: JointState):
        q = _joint_vec(msg)
        if q is not None:
            with self._lock:
                self._states.append((msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec, q))

    def _on_image(self, msg: CompressedImage):
        with self._lock:
            self._image = (_stamp(msg), bytes(msg.data))

    def _on_deadman(self, msg: Bool):
        self._deadman = (msg.data, self._now())

    def _on_twist(self, msg: TwistStamped):
        t = msg.twist
        if any((t.linear.x, t.linear.y, t.angular.z, t.angular.y)):
            self._manual_time = self._now()

    def _on_home(self, msg: Bool):
        if msg.data:
            self._home_time = self._now()

    def _on_force(self, msg: WrenchStamped):
        self._force_time = self._now()

    # ── タスク文 ────────────────────────────────────────────────────────
    def _on_params(self, params):
        for prm in params:
            if prm.name == 'single_task':
                self.set_task(str(prm.value))
        return SetParametersResult(successful=True)

    def set_task(self, text: str):
        """指示文を差し替え、今のチャンクと推論中の結果を捨てて推論し直させる."""
        if text == self._task:
            return
        with self._lock:
            self._task = text
            self._player.clear()
            self._epoch += 1
        self.get_logger().info(f'タスク: "{text}"')

    # ── 開始 / 停止 ─────────────────────────────────────────────────────
    @staticmethod
    def _reply(rs, ok: bool, text: str):
        rs.success, rs.message = ok, text
        return rs

    def start(self):
        if self._active:
            return True, 'すでに動作中です'
        if not self._task:
            return False, '開始できません: タスク文がありません (single_task か task_topic で与える)'
        why = self._missing_input(self._now())
        if why:
            return False, f'開始できません: {why}'
        q = self._states[-1][1]
        r = self._runner
        bad = [f'{n} {math.degrees(v):.1f} (学習データ {math.degrees(lo):.1f}〜{math.degrees(hi):.1f})'
               for n, v, lo, hi in zip(JOINTS, q, r.state_min, r.state_max)
               if not lo - self._start_margin <= v <= hi + self._start_margin]
        if bad:
            return False, ('開始できません: 関節角 [deg] が学習データの範囲外です: ' + ', '.join(bad)
                           + '。L2 + SELECT で基本姿勢に戻してください')
        self._hold(None)
        self._start_time = self._now()
        self._active = True
        tail = '' if self._cfg['dry_run'] or not self._cfg['require_deadman'] else '。L2 を押している間だけ動きます'
        return True, f'ポリシーを開始しました{tail}'

    def stop(self, why: str = ''):
        self._active = False
        self._hold(None)
        self._set_status('stopped')
        return True, 'ポリシーを停止しました' + (f' ({why})' if why else '')

    def _hold(self, reason):
        """今のチャンクと推論中の結果を捨て、コントローラに参照の取り消しを送る."""
        with self._lock:
            self._player.clear()
            self._epoch += 1
        self._reason = reason
        self._pub.publish(JointState())

    def _missing_input(self, now: float):
        c = self._cfg
        with self._lock:
            state = self._states[-1][0] * 1e-9 if self._states else None
            image = self._image[0] if self._image else None
        if state is None or now - state > c['state_timeout']:
            return '関節角が来ていません'
        if image is None or now - image > c['image_timeout']:
            return '手先カメラの画像が来ていません'
        if (c['require_force'] and not c['dry_run']
                and (self._force_time is None or now - self._force_time > c['force_timeout'])):
            return '力 (/scara/tool_force) が来ていないため、手先を柔らかくできません'
        return None

    def _why_hold(self, now: float):
        why = self._missing_input(now)
        if why or self._cfg['dry_run']:
            return why
        tmo = self._cfg['input_timeout']
        if self._cfg['require_deadman'] and not (
                self._deadman[0] and now - self._deadman[1] < tmo):
            return 'デッドマン (L2) が押されていません'
        if now - self._home_time < tmo:
            return '基本姿勢へ復帰中'
        if now - self._manual_time < tmo:
            return '手動操作中'
        return None

    def _set_status(self, text: str):
        if text != self._status:
            self._status = text
            self._status_pub.publish(String(data=text))
            self.get_logger().info(f'状態: {text}')

    # ── 配信 ────────────────────────────────────────────────────────────
    def _tick(self):
        if not self._active:
            return
        now = self._now()
        limit = self._cfg['max_duration']
        if limit > 0 and now - self._start_time > limit:
            self.get_logger().warn(self.stop(f'{limit:.0f} s 経過')[1])
            return
        why = self._why_hold(now)
        if why:
            if self._reason is None:
                self._hold(why)
            self._reason = why
            self._set_status(f'paused: {why}')
            return
        self._reason = None
        with self._lock:
            q = self._player.sample(now)
        if q is None:                       # 最初の推論待ち、または推論が間に合っていない
            self._set_status('waiting for inference')
            return
        self._set_status('running')
        qc = np.clip(q, self._act_lo, self._act_hi)
        if np.any(qc != q):
            self.get_logger().warn(
                f'ポリシーの出力 {np.round(np.degrees(q), 1).tolist()} deg が学習データの範囲を超えたので制限します',
                throttle_duration_sec=2.0)
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(JOINTS)
        js.position = qc.tolist()
        self._pub.publish(js)

    # ── 推論 (別スレッド) ────────────────────────────────────────────────
    def _infer_loop(self):
        while not self._quit.is_set():
            try:
                done = self._infer_once()
            except Exception as e:  # noqa: BLE001
                if self._quit.is_set():
                    return
                self.get_logger().error(f'推論に失敗したので停止します: {e!r}')
                self._active = False        # _tick が配信をやめ、コントローラは途絶で止まる
                done = False
            if not done:
                self._quit.wait(0.005)

    def _infer_once(self) -> bool:
        if not self._active or self._reason is not None:
            return False
        with self._lock:
            t_prev, epoch, task = self._player.start, self._epoch, self._task
            if self._image is None or not self._states:
                return False
            t_img, jpeg = self._image
            stamps = [s for s, _ in self._states]
            state = self._states[nearest(stamps, int(t_img * 1e9))][1]
        if t_prev is not None and t_img - t_prev < self._cfg['replan_interval']:
            return False
        rgb = _decode(jpeg)
        if rgb is None:
            self.get_logger().warn('画像をデコードできません', throttle_duration_sec=2.0)
            return False
        t = time.monotonic()
        chunk = self._runner.infer(rgb, state, task)
        self._infer_ms.append((time.monotonic() - t) * 1000)
        if not np.all(np.isfinite(chunk)):
            raise RuntimeError('ポリシーの出力に NaN / inf があります')
        with self._lock:
            if epoch != self._epoch:        # 推論中に止まった
                return True
            self._player.add(t_img, chunk, self._now())
        self.get_logger().info(
            f'推論 平均 {np.mean(self._infer_ms):.0f} ms / 最大 {np.max(self._infer_ms):.0f} ms',
            throttle_duration_sec=10.0)
        return True

    def destroy_node(self):
        self._quit.set()
        self._thread.join(timeout=3.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PolicyNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
