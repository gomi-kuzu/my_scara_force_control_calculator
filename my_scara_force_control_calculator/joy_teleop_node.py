"""ゲームパッド (PlayStation 配置, 左手だけ) -> SCARA の手先速度指令.

既定の割り当て (joy パッケージの game_controller_node の標準配置。
joy_node と違い、コントローラの機種によらず同じ番号になる):
    L2 (押している間だけ有効) : デッドマン
         deadman_latch:=true のときは 1 回押すと ON のまま保持し、もう一度押すと OFF
         (楽器を持って演奏するとき用)。保持はゲームパッドの途絶とポリシーの停止でも解除する
    十字キー 上/下            : +X / -X (ベース座標)
    十字キー 左/右            : +Y / -Y
    左スティック 左右          : パン (手先 yaw)
    左スティック 上下          : チルト (J4)
    SELECT/SHARE (L2 と同時に押し続ける) : 基本姿勢へゆっくり戻る
    L1 (任意)                 : 疑似的な外力 (センサの代わりにアドミッタンスを試す)
  右手 (データ収集。scara_bag_recorder のサービスを呼ぶ。デッドマン不要):
    ○ (B)  : 記録の開始 / 停止       △ (Y)  : 直前のエピソードを成功    × (A)  : 直前のエピソードを失敗
    R1     : 学習済みポリシーの開始 / 停止 (scara_policy)。動くのは L2 を押している間だけ

安全策: デッドマンを押した瞬間にすでに入っている操作入力 (十字キー・スティック・復帰ボタン) は、
一度中立に戻るまで無視する。押した瞬間に勝手に動き出すのを防ぐ。無視した入力はログに出す。

L2 などのトリガーは game_controller_node では軸として届くので、デッドマンと疑似外力は
ボタン (button_*) と軸 (axis_*) のどちらでも指定できる。使わない方は -1 にする。

ボタン・軸の番号はコントローラやドライバで変わることがあるので、
`ros2 topic echo /joy` で確認して config/gamepad.yaml を合わせる。
右手側のボタンはデータ収集の操作に使う (使わないなら番号を -1 にする)。
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import TwistStamped, WrenchStamped
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


class JoyTeleopNode(Node):
    def __init__(self, **kwargs):
        super().__init__('scara_joy_teleop', **kwargs)
        p = self.declare_parameter
        p('joy_topic', '/joy')
        p('twist_topic', '/scara/cmd_twist')
        p('home_topic', '/scara/home_request')
        p('deadman_topic', '/scara/deadman')   # デッドマンの状態 (ポリシーのノードが見る)
        p('rate', 30.0)
        p('joy_timeout', 0.5)
        p('require_deadman', True)
        p('button_deadman', -1)       # ボタンで指定する場合 (L1 = 9)
        p('axis_deadman', 4)          # 軸で指定する場合 (L2 = 4)
        p('trigger_threshold', 0.5)   # トリガーをこの割合以上押したら「押している」
        p('deadman_latch', False)     # true: L2 を 1 回押すと保持、もう一度押すと解除
        p('latch_release_on_policy_stop', True)  # 保持中にポリシーが止まったら (曲の終わりなど) 解除
        p('button_up', 11)
        p('button_down', 12)
        p('button_left', 13)
        p('button_right', 14)
        p('button_home', 4)           # SELECT/SHARE: 押している間 基本姿勢へ戻る (-1 で無効)
        p('axis_pan', 0)              # 左スティック 左右
        p('axis_tilt', 1)             # 左スティック 上下
        p('pan_sign', 1.0)            # 逆に動くなら -1
        p('tilt_sign', 1.0)
        p('stick_deadzone', 0.15)
        p('linear_speed', 0.02)       # [m/s] 十字キー
        p('pan_speed', 0.5)           # [rad/s] スティック最大
        p('tilt_speed', 0.5)          # [rad/s]
        p('base_frame', 'base_link')
        # 疑似外力
        p('fake_force_enabled', False)
        p('force_topic', '/scara/tool_force')
        p('button_fake_force', 9)     # L1 (押すと fake_force_max)
        p('axis_fake_force', -1)      # 軸で指定すると押し込み量に比例
        p('trigger_released', 0.0)    # 離しているときの軸の値
        p('trigger_pressed', 1.0)     # 押し切ったときの軸の値 (符号が逆でも動く)
        p('fake_force_max', 10.0)     # [N]
        p('fake_force_direction', [0.0, -1.0, 0.0])
        p('fake_force_frame', 'tool0')
        # データ収集 (右手)
        p('recorder_node', '/scara_bag_recorder')
        p('button_record_toggle', 1)   # ○ (SDL B)
        p('button_mark_success', 3)    # △ (SDL Y)
        p('button_mark_failure', 0)    # × (SDL A)
        p('fsr_node', '/fsr_force_sensor')
        p('button_fsr_zero', 2)        # □ (SDL X): FSR のゼロ点を取り直す
        p('policy_node', '/scara_policy')
        p('button_policy_toggle', 10)  # R1: ポリシーの開始 / 停止
        p('sequencer_node', '/scara_sequencer')
        p('button_seq_next', 6)        # START: 指示を次の音へ (scara_sequencer)
        p('button_seq_prev', 7)        # L3: 指示を 1 音戻す
        p('button_seq_reset', 8)       # R3: 指示を曲の最初へ

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self._cfg = {n: g(n) for n in (
            'require_deadman', 'button_deadman', 'axis_deadman', 'trigger_threshold',
            'button_fake_force', 'button_up', 'button_down', 'button_left',
            'button_right', 'button_home', 'axis_pan', 'axis_tilt', 'pan_sign', 'tilt_sign', 'stick_deadzone',
            'linear_speed', 'pan_speed', 'tilt_speed', 'base_frame', 'fake_force_enabled',
            'axis_fake_force', 'trigger_released', 'trigger_pressed', 'fake_force_max',
            'fake_force_direction', 'fake_force_frame', 'joy_timeout', 'deadman_latch',
            'latch_release_on_policy_stop')}
        self._joy = None
        self._joy_time = None
        self._was_enabled = False
        self._latched = set()      # 中立に戻るまで無視する入力
        self._twist_pub = self.create_publisher(TwistStamped, g('twist_topic'), 10)
        self._home_pub = self.create_publisher(Bool, g('home_topic'), 10)
        self._deadman_pub = self.create_publisher(Bool, g('deadman_topic'), 10)
        rec = g('recorder_node').rstrip('/')
        self._rec_buttons = {}
        for param, srv in (('button_record_toggle', 'toggle_episode'),
                           ('button_mark_success', 'mark_last_success'),
                           ('button_mark_failure', 'mark_last_failure')):
            idx = int(g(param))
            if idx >= 0:
                self._rec_buttons[idx] = self.create_client(Trigger, f'{rec}/{srv}')
        idx = int(g('button_fsr_zero'))
        if idx >= 0:
            self._rec_buttons[idx] = self.create_client(Trigger, f"{g('fsr_node').rstrip('/')}/zero")
        idx = int(g('button_policy_toggle'))
        if idx >= 0:
            self._rec_buttons[idx] = self.create_client(
                Trigger, f"{g('policy_node').rstrip('/')}/toggle")
        seq = g('sequencer_node').rstrip('/')
        for param, srv in (('button_seq_next', 'next'), ('button_seq_prev', 'prev'),
                           ('button_seq_reset', 'reset')):
            idx = int(g(param))
            if idx >= 0:
                self._rec_buttons[idx] = self.create_client(Trigger, f'{seq}/{srv}')
        self._rec_prev = {i: False for i in self._rec_buttons}
        self._dm_latched = False     # deadman_latch: 保持中か
        self._dm_raw_prev = False    # 直前の L2 の生の状態 (押した瞬間の検出用)
        self._policy_status = None
        if self._cfg['deadman_latch'] and self._cfg['latch_release_on_policy_stop']:
            from rclpy.qos import DurabilityPolicy, QoSProfile
            from std_msgs.msg import String
            self.create_subscription(
                String, f"{g('policy_node').rstrip('/')}/status", self._on_policy_status,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._recording = None
        if self._rec_buttons:
            from rclpy.qos import DurabilityPolicy, QoSProfile
            self.create_subscription(
                Bool, f'{rec}/recording', self._on_recording,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._force_pub = (self.create_publisher(WrenchStamped, g('force_topic'), 10)
                           if self._cfg['fake_force_enabled'] else None)
        self.create_subscription(Joy, g('joy_topic'), self._on_joy, 10)
        self.create_timer(1.0 / float(g('rate')), self._loop)
        c = self._cfg
        def which(button, axis):
            return ' / '.join(([f'ボタン {button}'] if button >= 0 else [])
                              + ([f'軸 {axis}'] if axis >= 0 else [])) or '未設定'
        deadman = which(c['button_deadman'], c['axis_deadman']) if c['require_deadman'] else 'なし'
        if c['require_deadman'] and c['deadman_latch']:
            deadman += ' (保持式: 1 回押すと ON、もう一度で OFF)'
        fake = (f'{which(c["button_fake_force"], c["axis_fake_force"])}, '
                f'最大 {c["fake_force_max"]} N' if c['fake_force_enabled'] else '無効')
        self.get_logger().info(
            f'デッドマン: {deadman}, 十字キー {c["linear_speed"] * 1000:.0f} mm/s, '
            f'パン/チルト {c["pan_speed"]}/{c["tilt_speed"]} rad/s, '
            f'基本姿勢へ復帰: {which(c["button_home"], -1)}, 疑似外力: {fake}')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_joy(self, msg: Joy):
        self._joy = msg
        self._joy_time = self._now()

    @staticmethod
    def _button(msg: Joy, i: int) -> bool:
        return 0 <= i < len(msg.buttons) and msg.buttons[i] != 0

    @staticmethod
    def _axis(msg: Joy, i: int, default: float = 0.0) -> float:
        return float(msg.axes[i]) if 0 <= i < len(msg.axes) else default

    def _trigger(self, msg: Joy, i: int) -> float:
        """トリガー軸の押し込み量 0〜1 (軸の符号はドライバで違うので絶対値で見る)."""
        if i < 0:
            return 0.0
        rel, prs = self._cfg['trigger_released'], self._cfg['trigger_pressed']
        if prs == rel:
            return 0.0
        t = self._axis(msg, i, rel)
        return min(1.0, max(0.0, abs(t - rel) / abs(prs - rel)))

    def _stick(self, value: float) -> float:
        dz = self._cfg['stick_deadzone']
        if abs(value) <= dz:
            return 0.0
        return (abs(value) - dz) / (1.0 - dz) * (1.0 if value > 0 else -1.0)

    def _deadman_raw(self, msg: Joy) -> bool:
        c = self._cfg
        return (self._button(msg, c['button_deadman'])
                or self._trigger(msg, c['axis_deadman']) >= c['trigger_threshold'])

    def _deadman(self, msg: Joy) -> bool:
        if not self._cfg['require_deadman']:
            return True
        raw = self._deadman_raw(msg)
        if not self._cfg['deadman_latch']:
            return raw
        if raw and not self._dm_raw_prev:       # 押した瞬間に保持 / 解除を切り替える
            self._set_latch(not self._dm_latched, 'L2')
        self._dm_raw_prev = raw
        return self._dm_latched

    def _set_latch(self, on: bool, why: str):
        if on == self._dm_latched:
            return
        self._dm_latched = on
        if on:
            self.get_logger().warn(f'デッドマンを保持しました ({why})。もう一度 L2 で解除')
        else:
            self.get_logger().info(f'デッドマンの保持を解除しました ({why})')

    def _on_policy_status(self, msg):
        was, self._policy_status = self._policy_status, msg.data
        if msg.data == 'stopped' and was not in (None, 'stopped'):
            self._set_latch(False, 'ポリシーが停止')

    def _inputs(self, msg: Joy) -> dict:
        """操作入力の生の値 (ラッチ前). キー: up/down/left/right/pan/tilt/home."""
        c = self._cfg
        b = lambda i: float(self._button(msg, i))  # noqa: E731
        return {
            'up': b(c['button_up']), 'down': b(c['button_down']),
            'left': b(c['button_left']), 'right': b(c['button_right']),
            'pan': self._stick(self._axis(msg, c['axis_pan'])),
            'tilt': self._stick(self._axis(msg, c['axis_tilt'])),
            'home': b(c['button_home']),
        }

    def compute(self, msg: Joy):
        """Joy -> (vx, vy, yaw rate, tilt rate, fake force [N], home)."""
        c = self._cfg
        enabled = self._deadman(msg)
        inp = self._inputs(msg)
        if enabled and not self._was_enabled:
            # デッドマンを押した瞬間に入っている入力は、中立に戻るまで無視する
            self._latched = {k for k, v in inp.items() if v != 0.0}
            if self._latched:
                self.get_logger().warn(
                    f'デッドマン ON 時に入力が中立でないため、中立に戻るまで無視します: '
                    f'{sorted(self._latched)} / axes={[round(a, 3) for a in msg.axes]} '
                    f'buttons={list(msg.buttons)}')
        self._was_enabled = enabled
        self._latched = {k for k in self._latched if inp[k] != 0.0}
        for k in self._latched:
            inp[k] = 0.0
        vx = vy = wz = wt = 0.0
        home = enabled and inp['home'] != 0.0
        if enabled and not home:   # 復帰中は他の操作を出さない
            vx = c['linear_speed'] * (inp['up'] - inp['down'])
            vy = c['linear_speed'] * (inp['left'] - inp['right'])
            wz = c['pan_speed'] * c['pan_sign'] * inp['pan']
            wt = c['tilt_speed'] * c['tilt_sign'] * inp['tilt']
        force = 0.0
        if c['fake_force_enabled']:
            pressed = self._button(msg, c['button_fake_force'])
            ratio = 1.0 if pressed else self._trigger(msg, c['axis_fake_force'])
            force = c['fake_force_max'] * ratio
        return vx, vy, wz, wt, force, home

    def _record_buttons(self, msg: Joy):
        """右手のボタン: 押した瞬間に 1 回だけ割り当てたサービス (Trigger) を呼ぶ."""
        for i, cli in self._rec_buttons.items():
            pressed = self._button(msg, i)
            if pressed and not self._rec_prev[i]:
                if not cli.service_is_ready():
                    self.get_logger().warn(f'{cli.srv_name} がありません (ノードを起動していない?)')
                else:
                    fut = cli.call_async(Trigger.Request())
                    label = cli.srv_name.strip('/').split('/')[0]
                    fut.add_done_callback(lambda f, label=label: self._on_reply(f, label))
            self._rec_prev[i] = pressed

    def _on_recording(self, msg: Bool):
        if self._recording is not None and msg.data != self._recording:
            self.get_logger().info('[記録] ● 記録中。操作を始めてください' if msg.data else '[記録] ■ 停止')
        self._recording = msg.data

    def _on_reply(self, fut, label):
        try:
            r = fut.result()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'[{label}] 呼び出しに失敗: {e}')
            return
        # rclpy は同じ呼び出し箇所で重大度を変えると ValueError になるので分ける
        if r.success:
            self.get_logger().info(f'[{label}] {r.message}')
        else:
            self.get_logger().warning(f'[{label}] {r.message}')

    def _loop(self):
        stamp = self.get_clock().now().to_msg()
        vx = vy = wz = wt = force = 0.0
        home = False
        if self._joy is not None and self._now() - self._joy_time < self._cfg['joy_timeout']:
            vx, vy, wz, wt, force, home = self.compute(self._joy)
            self._record_buttons(self._joy)
        else:
            self._was_enabled = False   # 途絶したら次の入力でもう一度中立を確認する
            self._set_latch(False, 'ゲームパッドの入力が途絶')
            self._dm_raw_prev = False
        tw = TwistStamped()
        tw.header.stamp = stamp
        tw.header.frame_id = self._cfg['base_frame']
        tw.twist.linear.x, tw.twist.linear.y = vx, vy
        tw.twist.angular.z, tw.twist.angular.y = wz, wt
        self._twist_pub.publish(tw)
        self._home_pub.publish(Bool(data=bool(home)))
        self._deadman_pub.publish(Bool(data=bool(self._was_enabled)))
        if self._force_pub is not None:
            d = self._cfg['fake_force_direction']
            w = WrenchStamped()
            w.header.stamp = stamp
            w.header.frame_id = self._cfg['fake_force_frame']
            w.wrench.force.x, w.wrench.force.y, w.wrench.force.z = (float(force * v) for v in d)
            self._force_pub.publish(w)


def main(args=None):
    rclpy.init(args=args)
    node = JoyTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
