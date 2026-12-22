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

最後の音を押し終えたら (manual は最後の音で ~/next) ポリシーを止める。もう一度開始すると最初から。
打鍵の判定は学習データのラベル付け (rosbag_to_lerobot.py --task-mode next_key) と同じ関数・同じ設定。

サービス: ~/next  ~/prev  ~/reset (std_srvs/Trigger)
"""

from __future__ import annotations

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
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
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self._mode = g('mode')
        if self._mode not in ('manual', 'auto'):
            raise RuntimeError(f"mode は manual か auto: {self._mode!r}")
        self._km = KeyMap.from_yaml(g('keys_config'))
        self._labels = self._km.melody_labels()
        self._det = StrokeDetector(ScaraKinematics.from_urdf(g('urdf_path')), self._km)
        self._stop_at_end = bool(g('stop_at_end'))
        self._i = 0
        self._policy_status = ''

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

    def _publish(self):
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
        if not self._policy_moving():
            self.get_logger().info(f'打鍵: {got} {where} (ポリシー停止中なので数えない)')
            return
        if st.key is not None and st.key == want:
            self.get_logger().info(f'打鍵: {got} {where} -> 次へ')
            self.next()
        else:
            self.get_logger().warn(f'打鍵: {got} {where}。指示 {self._describe()} と違うので進めない')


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
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
