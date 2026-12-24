"""曲の順番どおりに、ポリシーへ「次に押すキー」の指示文を出す.

    config/sampler_keys.yaml の melody ─▶ 今の音 ─▶ /scara/policy_task (String, 'Press the "2" key.')
                                            ▲                    │
                                            │                    ▼ scara_policy が指示文を差し替えて推論し直す
    /scara_cartesian_controller/reference_joint_states ─▶ 打鍵の検出 (strokes.py)

mode:
    manual  人が耳と目で確かめて、ゲームパッドの START (~/next) で次の音へ進める。
            打鍵の検出はログに出すだけ (自動の判定が人の判断と合うかの確認に使う)
    auto    狙ったキーの打鍵を検出したら次の音へ進める。違うキーや判定できない打鍵では進めない
            (同じ指示のままなので、ポリシーが押し直す)。数えるのはポリシーが動いている間だけ
    midi    サンプラーの MIDI 出力 (note_on) で、狙ったキーが実際に鳴ったかを確かめて進める。
            違う音や、鳴らなかった打鍵 (押し損ね) では進めない。sampler_keys.yaml の midi_note を使う。
            切り替えの時刻は midi_switch で選ぶ:
              on_retract (既定)  正しい音が鳴った後、腕が戻り始めた時点 (打鍵の検出) で切り替える。
                                 学習データのラベルの切り替わりと同じ時刻。打鍵の検出が音より先に
                                 来た場合 (midi_stroke_window_s 以内) は音が来た時点で切り替え、
                                 打鍵が検出されないまま midi_retract_timeout_s 経っても切り替える
              immediate          音が鳴った時点ですぐ切り替える

最後の音を押し終えたら (manual は最後の音で ~/next) ポリシーを止める。もう一度開始すると最初から。
打鍵の判定は学習データのラベル付け (rosbag_to_lerobot.py --task-mode next_key) と同じ関数・同じ設定。

サービス: ~/next  ~/prev  ~/reset (std_srvs/Trigger)。どのモードでもゲームパッドから手で進め・戻しできる。
midi モードでは鳴った音を note_topic (std_msgs/Int32, 既定 /scara/sampler/note_on) にも出す。
"""

from __future__ import annotations

import queue
from typing import Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger

from .kinematics import ScaraKinematics
from .rosbag_to_lerobot import ACTION_TOPIC, _joint_vec
from .strokes import KeyMap, StrokeDetector, default_keys_config


def _default_urdf() -> str:
    from .cartesian_controller_node import _default_urdf as f
    return f()


class SequencerNode(Node):
    def __init__(self, **kwargs):
        super().__init__('scara_sequencer', **kwargs)
        p = self.declare_parameter
        p('keys_config', default_keys_config())
        p('urdf_path', _default_urdf())
        p('mode', 'manual')
        p('task_topic', '/scara/policy_task')
        p('reference_topic', ACTION_TOPIC)
        p('policy_node', '/scara_policy')
        p('stop_at_end', True)
        # midi モード
        p('midi_port', 'EP-1320,Teenage')   # 入力ポート名にどれかを含むポートを使う (カンマ区切り)
        p('midi_channel', -1)               # 1〜16。-1 で全チャンネル
        p('midi_switch', 'on_retract')      # on_retract | immediate
        p('midi_retract_timeout_s', 1.0)
        p('midi_stroke_window_s', 0.6)
        p('count_only_when_running', True)  # false: ポリシーが止まっていても数える (手で叩いて試すとき)
        p('note_topic', '/scara/sampler/note_on')
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self._mode = g('mode')
        if self._mode not in ('manual', 'auto', 'midi'):
            raise RuntimeError(f"mode は manual / auto / midi: {self._mode!r}")
        self._km = KeyMap.from_yaml(g('keys_config'))
        self._labels = self._km.melody_labels()
        self._det = StrokeDetector(ScaraKinematics.from_urdf(g('urdf_path')), self._km)
        self._stop_at_end = bool(g('stop_at_end'))
        self._i = 0
        self._policy_status = ''
        self._count_only_running = bool(g('count_only_when_running'))
        # midi モードの状態
        self._midi_switch = g('midi_switch')
        if self._midi_switch not in ('on_retract', 'immediate'):
            raise RuntimeError(f"midi_switch は on_retract か immediate: {self._midi_switch!r}")
        self._retract_timeout = float(g('midi_retract_timeout_s'))
        self._stroke_window = float(g('midi_stroke_window_s'))
        self._pending: Optional[float] = None      # 正しい音が鳴った時刻 (戻り待ち)
        self._last_stroke: Optional[float] = None  # まだ使っていない直近の打鍵の検出時刻
        self._midi_q: 'queue.Queue' = queue.Queue()
        self._midi_in = None
        self._note_pub = None
        if self._mode == 'midi':
            missing = [k.note for k in self._km.keys
                       if k.label in self._labels and k.midi_note is None]
            if missing:
                raise RuntimeError(f'midi モードには sampler_keys.yaml の midi_note が要ります: {missing}')
            self._ports = [s.strip() for s in str(g('midi_port')).split(',') if s.strip()]
            self._channel = int(g('midi_channel'))
            self._note_pub = self.create_publisher(Int32, g('note_topic'), 10)
            self.create_timer(0.01, self._tick)
            self.create_timer(2.0, self._ensure_midi)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._task_pub = self.create_publisher(String, g('task_topic'), latched)
        self._status_pub = self.create_publisher(String, '~/status', latched)
        pol = g('policy_node').rstrip('/')
        self._stop_cli = self.create_client(Trigger, f'{pol}/stop')
        self.create_subscription(String, f'{pol}/status', self._on_policy_status, latched)
        self.create_subscription(JointState, g('reference_topic'), self._on_reference, 10)
        self.create_service(Trigger, '~/next', lambda rq, rs: self._reply(rs, *self.next()))
        self.create_service(Trigger, '~/prev', lambda rq, rs: self._reply(rs, *self.prev()))
        self.create_service(Trigger, '~/reset', lambda rq, rs: self._reply(rs, *self.reset()))
        self.get_logger().info(
            f'mode={self._mode}, 曲: {"".join(self._km.melody)} ({len(self._labels)} 音), '
            f'指示文: {g("task_topic")}')
        self._publish()
        if self._mode == 'midi':
            notes = ' '.join(str(self._km.keys[[k.label for k in self._km.keys].index(lab)].midi_note)
                             for lab in self._labels)
            self.get_logger().info(f'MIDI: 期待するノート {notes} / 切り替え {self._midi_switch}')
            self._ensure_midi()

    # ── 状態 ────────────────────────────────────────────────────────────
    @staticmethod
    def _reply(rs, ok, text):
        rs.success, rs.message = ok, text
        return rs

    @property
    def index(self) -> int:
        return self._i

    @property
    def done(self) -> bool:
        return self._i >= len(self._labels)

    def _describe(self) -> str:
        if self.done:
            return f'[{len(self._labels)}/{len(self._labels)}] 完了'
        lab = self._labels[self._i]
        return f'[{self._i + 1}/{len(self._labels)}] {self._km.note_of(lab)} "{lab}"'

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish(self):
        self._pending = None
        if not self.done:
            self._task_pub.publish(String(data=self._km.task(self._labels[self._i])))
        text = self._describe()
        self._status_pub.publish(String(data=text))
        self.get_logger().info(f'指示: {text}')

    def next(self):
        if self.done:
            return False, '曲は終わっています (~/reset で最初へ)'
        self._i += 1
        self._publish()
        if self.done and self._stop_at_end and self._stop_cli.service_is_ready():
            self._stop_cli.call_async(Trigger.Request())
        return True, self._describe()

    def prev(self):
        self._i = max(0, self._i - 1)
        self._publish()
        return True, self._describe()

    def reset(self):
        self._i = 0
        self._det.reset()
        self._last_stroke = None
        self._publish()
        return True, self._describe()

    # ── 入力 ────────────────────────────────────────────────────────────
    def _on_policy_status(self, msg: String):
        was = self._policy_status
        self._policy_status = msg.data
        # 曲を終えた後にもう一度開始したら最初から
        if self.done and was == 'stopped' and msg.data != 'stopped':
            self.reset()

    def _policy_moving(self) -> bool:
        return self._policy_status in ('running', 'waiting for inference')

    def _counting(self) -> bool:
        return self._policy_moving() or not self._count_only_running

    def _on_reference(self, msg: JointState):
        q = _joint_vec(msg)
        if q is None:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        st = self._det.update(t, q)
        if st is None:
            return
        got = f'{self._km.note_of(st.key)} "{st.key}"' if st.key else '判定できない'
        where = f'(y {st.y_mm:.0f} mm, J4 {st.j4_deg:.0f} deg, 深さ {st.depth_mm:.0f} mm)'
        want = None if self.done else self._labels[self._i]
        if self._mode == 'manual':
            self.get_logger().info(f'打鍵: {got} {where}  / 今の指示 {self._describe()}')
            return
        if self._mode == 'midi':
            self._on_stroke_midi(f'{got} {where}')
            return
        if not self._policy_moving():
            self.get_logger().info(f'打鍵: {got} {where} (ポリシー停止中なので数えない)')
            return
        if st.key is not None and st.key == want:
            self.get_logger().info(f'打鍵: {got} {where} -> 次へ')
            self.next()
        else:
            self.get_logger().warn(f'打鍵: {got} {where}。指示 {self._describe()} と違うので進めない')

    # ── midi モード ─────────────────────────────────────────────────────
    def _ensure_midi(self):
        """ポートを開く。抜けたら閉じて、挿し直されたら開き直す."""
        try:
            import mido
        except ImportError as e:
            raise RuntimeError('midi モードには mido と python-rtmidi が要ります '
                               '(pip install mido python-rtmidi)') from e
        names = mido.get_input_names()
        if self._midi_in is not None:
            if self._midi_in.name in names:
                return
            self.get_logger().warn(f'MIDI ポートが外れました: {self._midi_in.name}')
            try:
                self._midi_in.close()
            except Exception:  # noqa: BLE001
                pass
            self._midi_in = None
        name = next((n for n in names if any(s in n for s in self._ports)), None)
        if name is None:
            if not getattr(self, '_warned_no_port', False):
                self.get_logger().warn(f'MIDI ポートが見つかりません ({self._ports})。2 秒ごとに探します。'
                                       f'今あるポート: {names}')
                self._warned_no_port = True
            return
        self._midi_in = mido.open_input(name, callback=self._midi_q.put)
        self._warned_no_port = False
        self.get_logger().info(f'MIDI 接続: {name}')

    def _tick(self):
        """MIDI のメッセージを処理し、戻り待ちのタイムアウトを見る (ROS のスレッドで)."""
        while True:
            try:
                msg = self._midi_q.get_nowait()
            except queue.Empty:
                break
            if msg.type != 'note_on' or msg.velocity <= 0:
                continue
            if self._channel > 0 and msg.channel + 1 != self._channel:
                continue
            self.on_midi_note(msg.note, msg.velocity)
        if self._pending is not None and self._now() - self._pending > self._retract_timeout:
            self.get_logger().info(f'打鍵の検出が {self._retract_timeout:.1f} s 来ないので次へ')
            self.next()

    def on_midi_note(self, note: int, velocity: int = 127):
        if self._note_pub is not None:
            self._note_pub.publish(Int32(data=int(note)))
        lab = self._km.label_of_midi(note)
        got = f'ノート {note} ({self._km.note_of(lab)} "{lab}")' if lab else f'ノート {note} (キーにない)'
        if self.done:
            self.get_logger().info(f'音: {got} (曲は終わっています)')
            return
        if not self._counting():
            self.get_logger().info(f'音: {got} (ポリシー停止中なので数えない)')
            return
        want = self._labels[self._i]
        if lab != want:
            self.get_logger().warn(f'音: {got}。指示 {self._describe()} と違うので進めない')
            return
        if self._pending is not None:
            self.get_logger().info(f'音: {got} (前の音の戻り待ち中に再び鳴ったので無視)')
            return
        now = self._now()
        recent = self._last_stroke is not None and now - self._last_stroke <= self._stroke_window
        if self._midi_switch == 'immediate' or recent:
            self._last_stroke = None
            self.get_logger().info(f'音: {got} -> 次へ')
            self.next()
        else:
            self._pending = now
            self.get_logger().info(f'音: {got} 正解。腕が戻り始めたら次へ')

    def _on_stroke_midi(self, desc: str):
        if self._pending is not None:
            self.get_logger().info(f'打鍵: {desc} -> 次へ')
            self.next()
            return
        # 音より先に打鍵の検出が来ることがある (参照はサーボの実位置より先に動く)
        self._last_stroke = self._now()
        self.get_logger().info(f'打鍵: {desc} (音を待つ)')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SequencerNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if node._midi_in is not None:
                node._midi_in.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
