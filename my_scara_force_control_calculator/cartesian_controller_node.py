"""SCARA の手先速度指令 + 位置ベースのアドミッタンス制御 -> 関節指令.

    /scara/cmd_twist  (TwistStamped)  linear.x/y [m/s] (ベース座標), angular.z = yaw [rad/s],
                                      angular.y = J4 チルト [rad/s]
    /scara/tool_force (WrenchStamped) 手先にかかる外力 [N] (frame_id: tool0 または base_link)
    /scara/joint_states (JointState)  ドライバからの現在角 (起動時の初期化にだけ使う)
    /scara/home_request (Bool)        True の間、基本姿勢へ関節空間でゆっくり戻る (速度指令より優先)
    /scara/cmd_reference_joints (JointState) 参照関節角 J1..J4 [rad] (学習済みポリシーの出力)。
                                      x_ref をこの姿勢へ速度制限つきで近づける。空のメッセージで取り消し。
                                      デッドマン (/scara/deadman) を押している間だけ効く。
                                      優先順位は 基本姿勢への復帰 > 0 でない速度指令 > 参照関節角
          │
          ▼  周期ごとに
    ① 目標姿勢 x_ref = [x, y, yaw] を速度指令で積分、または参照関節角へ近づける (J4 は角度のまま)
    ② 外力をベース座標の水平成分にしてアドミッタンス M·ë + D·ė + K·e = F を 1 周期進める
    ③ x_cmd = x_ref + e を解析 IK で関節角にし、範囲・特異点・関節速度を確認
          │
          ▼
    /scara/joint_commands (JointState, rad)
    ~/reference_joint_states (JointState, rad)  アドミッタンスのずれ e を除いた操作の目標 (x_ref, q4) の関節角
                                               (学習データの action 候補。e を含む指令は /scara/joint_commands)

③ で解けない/範囲外なら、e を据え置いて x_ref だけ -> x_ref を据え置いて e だけ、の順に試し、
どちらも駄目ならその周期は動かない (アンチワインドアップ: e を据え置くときは e の速度を捨てる)。
"""

from __future__ import annotations

import math
import os

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped, Vector3Stamped, WrenchStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from .admittance import Admittance
from .kinematics import ScaraKinematics, wrap


def _default_urdf() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('three_d_mouse_leader'),
                            'urdf', 'my_4dof_scara', 'urdf', 'my_4dof_scara.urdf')
    except Exception:  # noqa: BLE001
        return ''


class CartesianControllerNode(Node):
    def __init__(self, **kwargs):
        super().__init__('scara_cartesian_controller', **kwargs)
        p = self.declare_parameter
        p('urdf_path', _default_urdf())
        p('joint_names', ['J1', 'J2', 'J3', 'J4'])
        p('state_topic', '/scara/joint_states')
        p('command_topic', '/scara/joint_commands')
        p('twist_topic', '/scara/cmd_twist')
        p('force_topic', '/scara/tool_force')
        p('home_topic', '/scara/home_request')
        p('reference_command_topic', '/scara/cmd_reference_joints')
        p('base_frame', 'base_link')
        p('rate', 50.0)
        p('twist_timeout', 0.3)
        p('force_timeout', 0.3)
        p('max_linear_speed', 0.05)          # [m/s] 指令速度の上限
        p('max_yaw_speed', 1.0)              # [rad/s]
        p('max_tilt_speed', 1.0)             # [rad/s]
        p('max_joint_velocity_deg_s', 30.0)  # 指令の関節速度上限 (ドライバと揃える)
        p('joint_limit_margin_deg', 1.0)
        p('min_elbow_deg', 5.0)              # 肘角がこれ未満 (伸びきり付近) には入らない
        # 参照関節角 (ポリシーの出力) に近づける速さの上限
        p('reference_timeout', 0.2)          # [s] 途絶えたらその場で止まる
        # デッドマンはここでも直接見る。ポリシーが別の PC で動いていて通信が悪くても、離せばすぐ止まるように
        p('reference_require_deadman', True)
        p('deadman_topic', '/scara/deadman')
        p('deadman_timeout', 0.3)            # [s]
        p('reference_max_linear_speed', 0.06)  # [m/s]
        p('reference_max_yaw_speed', 1.0)    # [rad/s]
        p('reference_max_tilt_speed', 1.0)   # [rad/s]
        # 基本姿勢への復帰 (home_request が True の間)
        p('home_joint_positions_deg', [73.0, 71.5, -1.5, 0.0])
        p('home_speed_deg_s', 10.0)         # 最も大きく動く関節の速度 (全関節が同時に着く)
        # アドミッタンス
        p('admittance_enabled', True)
        p('mass', 1.0)                       # [kg]
        p('damping', 28.0)                   # [N·s/m]
        p('stiffness', 200.0)                # [N/m] 0 で押された位置にとどまる
        p('max_offset', 0.04)                # [m] ずれ e の上限
        p('max_offset_speed', 0.1)           # [m/s]
        p('force_deadband', 0.3)             # [N] これ以下の力は 0 とみなす
        p('yield_command_to_force', True)    # 外力を受けている間、力に逆らう向きの操作指令を捨てる
        p('yield_force_threshold', 1.0)      # [N] 測った力がこれを超えたときだけ捨てる (FSR のゼロ点ずれ対策)
        p('max_force', 30.0)                 # [N] 入力の上限 (異常値対策)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        urdf = g('urdf_path')
        if not urdf or not os.path.exists(urdf):
            raise RuntimeError(f'URDF が見つかりません: {urdf!r} (urdf_path を指定してください)')
        self._names = list(g('joint_names'))
        self._kin = ScaraKinematics.from_urdf(urdf, joint_names=self._names)
        self._base_frame = g('base_frame')
        self._dt = 1.0 / float(g('rate'))
        self._twist_timeout = float(g('twist_timeout'))
        self._force_timeout = float(g('force_timeout'))
        self._max_lin = float(g('max_linear_speed'))
        self._max_yaw = float(g('max_yaw_speed'))
        self._max_tilt = float(g('max_tilt_speed'))
        self._ref_timeout = float(g('reference_timeout'))
        self._ref_need_deadman = bool(g('reference_require_deadman'))
        self._deadman_timeout = float(g('deadman_timeout'))
        self._ref_max_lin = float(g('reference_max_linear_speed'))
        self._ref_max_yaw = float(g('reference_max_yaw_speed'))
        self._ref_max_tilt = float(g('reference_max_tilt_speed'))
        self._qd_max = math.radians(float(g('max_joint_velocity_deg_s')))
        self._margin = math.radians(float(g('joint_limit_margin_deg')))
        self._min_elbow = math.radians(float(g('min_elbow_deg')))
        self._home_q = np.radians(np.asarray(g('home_joint_positions_deg'), dtype=float))
        if self._home_q.shape != (4,):
            raise RuntimeError('home_joint_positions_deg は 4 要素 [J1, J2, J3, J4] にしてください')
        if not self._kin.within_limits(self._home_q, self._margin):
            raise RuntimeError(f'基本姿勢が可動範囲 (マージン込み) の外です: {g("home_joint_positions_deg")}')
        self._home_speed = math.radians(float(g('home_speed_deg_s')))
        self._adm_enabled = bool(g('admittance_enabled'))
        self._deadband = float(g('force_deadband'))
        self._yield_cmd = bool(g('yield_command_to_force'))
        self._yield_th = float(g('yield_force_threshold'))
        self._max_force = float(g('max_force'))
        self._adm = Admittance(float(g('mass')), float(g('damping')), float(g('stiffness')),
                               max_offset=float(g('max_offset')),
                               max_speed=float(g('max_offset_speed')))

        self._q = None            # 指令中の関節角 (4,)
        self._x_ref = None        # [x, y, yaw]
        self._elbow_sign = 1.0
        self._twist = np.zeros(4)  # vx, vy, yaw rate, tilt rate
        self._twist_time = None
        self._ref_target = None    # 参照関節角の指令 (x, y, yaw, q4)
        self._ref_time = None
        self._deadman_time = None  # 最後に「押している」を受け取った時刻 (離したら None)
        self._force_world = np.zeros(3)
        self._force_time = None
        self._blocked_log_time = 0.0
        self._home_req = False
        self._home_ok = False
        self._home_time = None
        self._home_state = None   # None / 'moving' / 'reached' / 'refused' (ログ用)

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self._cmd_pub = self.create_publisher(JointState, g('command_topic'), qos)
        self._ref_pub = self.create_publisher(PoseStamped, '~/reference_pose', 10)
        self._ref_js_pub = self.create_publisher(JointState, '~/reference_joint_states', 10)
        self._q_ref = None
        self._cmd_pose_pub = self.create_publisher(PoseStamped, '~/command_pose', 10)
        self._offset_pub = self.create_publisher(Vector3Stamped, '~/admittance_offset', 10)
        self._force_pub = self.create_publisher(Vector3Stamped, '~/force_base', 10)
        self.create_subscription(JointState, g('state_topic'), self._on_state, qos)
        self.create_subscription(TwistStamped, g('twist_topic'), self._on_twist, 10)
        self.create_subscription(WrenchStamped, g('force_topic'), self._on_force, 10)
        self.create_subscription(JointState, g('reference_command_topic'), self._on_reference, qos)
        self.create_subscription(Bool, g('deadman_topic'), self._on_deadman, 10)
        self.create_subscription(Bool, g('home_topic'), self._on_home, 10)
        self.create_timer(self._dt, self._loop)

        self.get_logger().info(
            f'URDF: {urdf} / 関節 {self._names} / {1.0 / self._dt:.0f} Hz / '
            f'アドミッタンス {"有効" if self._adm_enabled else "無効"}: '
            f'M={self._adm.mass} kg, D={self._adm.damping} N·s/m, K={self._adm.stiffness} N/m '
            f'(ω={self._adm.natural_frequency:.1f} rad/s, ζ={self._adm.damping_ratio:.2f}), '
            f'|e|≤{self._adm.max_offset * 1000:.0f} mm')
        self.get_logger().info(f'{g("state_topic")} を待っています...')

    # ── 入力 ────────────────────────────────────────────────────────────
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_state(self, msg: JointState):
        if self._q is not None:
            return
        pos = dict(zip(msg.name, msg.position))
        if not all(n in pos for n in self._names):
            return
        q = np.array([pos[n] for n in self._names], dtype=float)
        self._q = q
        self._x_ref = self._kin.fk(q)
        el = self._kin.elbow(q)
        self._elbow_sign = 1.0 if el >= 0.0 else -1.0
        self.get_logger().info(
            f'初期姿勢: q=[{", ".join(f"{math.degrees(v):.1f}" for v in q)}] deg, '
            f'手先 x={self._x_ref[0] * 1000:.1f} mm, y={self._x_ref[1] * 1000:.1f} mm, '
            f'yaw={math.degrees(self._x_ref[2]):.1f} deg, 肘 {math.degrees(el):+.1f} deg')
        if abs(el) < self._min_elbow:
            self.get_logger().warn('起動姿勢が特異点 (伸びきり) に近いため、伸ばす方向には動きません')
        self._home_ok = (self._kin.elbow(self._home_q) >= 0.0) == (self._elbow_sign > 0.0)
        if not self._home_ok:
            self.get_logger().warn('起動姿勢と基本姿勢で肘の向きが逆なので、基本姿勢への復帰は使えません')

    def _on_twist(self, msg: TwistStamped):
        t = msg.twist
        self._twist = np.array([t.linear.x, t.linear.y, t.angular.z, t.angular.y], dtype=float)
        self._twist_time = self._now()

    def _on_reference(self, msg: JointState):
        """参照関節角. アドミッタンスのずれを含まない目標なので、x_ref 側に入れる."""
        if self._q is None:
            return
        if not msg.name:                    # 空 = 取り消し (途絶を待たずに止める)
            self._ref_target = None
            return
        pos = dict(zip(msg.name, msg.position))
        if not all(n in pos for n in self._names):
            return
        q = np.array([pos[n] for n in self._names], dtype=float)
        if not np.all(np.isfinite(q)):
            self._ref_target = None
            self.get_logger().error('参照関節角に NaN / inf があります。無視します',
                                    throttle_duration_sec=2.0)
            return
        m = self._margin + 1e-4             # FK -> IK の丸めで範囲外と判定されないよう少し内側
        q = np.clip(q, self._kin.lower + m, self._kin.upper - m)
        if self._kin.elbow(q) * self._elbow_sign < self._min_elbow:
            self._ref_target = None
            self.get_logger().warn('参照関節角の肘の向きが逆か、特異点に近いので無視します',
                                   throttle_duration_sec=2.0)
            return
        self._ref_target = np.append(self._kin.fk(q), q[3])
        self._ref_time = self._now()

    def _on_deadman(self, msg: Bool):
        self._deadman_time = self._now() if msg.data else None

    def _reference_allowed(self, now: float) -> bool:
        return not self._ref_need_deadman or (
            self._deadman_time is not None and now - self._deadman_time < self._deadman_timeout)

    def _reference_velocity(self, dt: float) -> np.ndarray:
        """x_ref と q4 を参照へ近づける速度 (vx, vy, yaw, tilt). 上限つき."""
        t = self._ref_target
        v = np.array([t[0] - self._x_ref[0], t[1] - self._x_ref[1],
                      wrap(t[2] - self._x_ref[2]), t[3] - self._q[3]]) / dt
        lin = float(np.hypot(v[0], v[1]))
        if lin > self._ref_max_lin:
            v[:2] *= self._ref_max_lin / lin
        v[2] = float(np.clip(v[2], -self._ref_max_yaw, self._ref_max_yaw))
        v[3] = float(np.clip(v[3], -self._ref_max_tilt, self._ref_max_tilt))
        return v

    def _on_home(self, msg: Bool):
        self._home_req = bool(msg.data)
        self._home_time = self._now()

    def _home_step(self, dt: float):
        """基本姿勢へ 1 周期分近づけた (x_ref, q4). 戻れない場合は None.

        アドミッタンスのずれ e を除いた参照 (x_ref, q4) を関節空間で直線補間する。
        関節の可動範囲は箱なので、両端が範囲内なら途中も範囲内に収まる。
        """
        q3 = self._kin.ik(self._x_ref, self._elbow_sign, self._q[:3])
        q_ref = np.append(q3 if q3 is not None else self._q[:3], self._q[3])
        dq = self._home_q - q_ref
        peak = float(np.max(np.abs(dq)))
        if peak < math.radians(0.05):
            self._log_home('reached', '基本姿勢に到達しました')
            return self._kin.fk(self._home_q), float(self._home_q[3])
        self._log_home('moving', f'基本姿勢へ戻ります ({math.degrees(self._home_speed):.0f} deg/s)')
        q_new = q_ref + dq * min(1.0, self._home_speed * dt / peak)
        return self._kin.fk(q_new), float(q_new[3])

    def _log_home(self, state, text):
        if self._home_state != state:
            self._home_state = state
            self.get_logger().info(text)

    def _on_force(self, msg: WrenchStamped):
        f = np.array([msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z], dtype=float)
        n = float(np.linalg.norm(f))
        if not math.isfinite(n):
            return
        if n > self._max_force:
            f *= self._max_force / n
        frame = msg.header.frame_id
        if frame in ('', self._base_frame):
            fw = f
        elif frame == 'tool0':
            if self._q is None:
                return
            fw = self._kin.tool_rotation(self._q) @ f
        else:
            self.get_logger().warn(f'未対応の frame_id: {frame} (tool0 か {self._base_frame})',
                                   throttle_duration_sec=5.0)
            return
        self._force_world = fw
        self._force_time = self._now()

    # ── 制御周期 ────────────────────────────────────────────────────────
    def _solve(self, pose, q4):
        """姿勢 -> 関節角. 範囲外・特異点付近なら None."""
        q3 = self._kin.ik(pose, self._elbow_sign, self._q[:3])
        if q3 is None:
            return None
        q = np.append(q3, q4)
        if not self._kin.within_limits(q, self._margin):
            return None
        if abs(self._kin.elbow(q)) < self._min_elbow:
            return None
        return q

    def _loop(self):
        if self._q is None:
            return
        now = self._now()
        dt = self._dt

        # ① 操作指令
        v = np.zeros(4)
        if self._twist_time is not None and now - self._twist_time < self._twist_timeout:
            v = self._twist.copy()
        lin = float(np.hypot(v[0], v[1]))
        if lin > self._max_lin:
            v[:2] *= self._max_lin / lin
        v[2] = float(np.clip(v[2], -self._max_yaw, self._max_yaw))
        v[3] = float(np.clip(v[3], -self._max_tilt, self._max_tilt))

        # 参照関節角 (手動の速度指令が入っている間は手動を優先)
        if not self._reference_allowed(now):
            self._ref_target = None         # 押し直したときに古い参照で動き出さないよう捨てる
        if (self._ref_target is not None and not np.any(v)
                and now - self._ref_time < self._ref_timeout):
            v = self._reference_velocity(dt)

        # 基本姿勢への復帰 (速度指令より優先)
        homing = (self._home_req and self._home_time is not None
                  and now - self._home_time < self._twist_timeout)
        if homing and not self._home_ok:
            self._log_home('refused', '肘の向きが基本姿勢と逆なので、基本姿勢へは戻れません')
            homing = False
        if homing:
            v[:] = 0.0
        elif self._home_state in ('moving', 'reached'):
            self._home_state = None

        # ② アドミッタンス
        f = np.zeros(2)
        f_meas = 0.0              # 不感帯を引く前の大きさ [N]
        if (self._adm_enabled and self._force_time is not None
                and now - self._force_time < self._force_timeout):
            f = self._force_world[:2].copy()
            fn = float(np.linalg.norm(f))
            f_meas = fn
            f = f * (max(0.0, fn - self._deadband) / fn) if fn > 1e-9 else np.zeros(2)
        e_new, ve_new = self._adm.step(f, dt)
        if not self._adm_enabled:
            e_new, ve_new = self._adm.e, self._adm.v

        # 力に逆らう向きの操作指令は、外力を受けている間は x_ref に積まない.
        # (積むと e が x_ref の前進を打ち消し続け、力を抜いた瞬間に溜まった分へ一気に戻る)
        # ただし、はっきりした力 (yield_force_threshold 超) のときだけ。FSR のゼロ点が少しずれて
        # 不感帯をわずかに超えたままになると、前向きの操作がずっと効かなくなるため。
        fn = float(np.linalg.norm(f))
        if self._adm_enabled and self._yield_cmd and fn > 1e-9 and f_meas > self._yield_th:
            u = f / fn
            against = float(v[:2] @ u)
            if against < 0.0:
                v[:2] -= against * u

        if homing:
            x_ref_new, q4_new = self._home_step(dt)
        else:
            x_ref_new = self._x_ref + np.array([v[0] * dt, v[1] * dt, v[2] * dt])
            x_ref_new[2] = wrap(x_ref_new[2])
            q4_new = float(np.clip(self._q[3] + v[3] * dt,
                                   self._kin.lower[3] + self._margin,
                                   self._kin.upper[3] - self._margin))

        def cmd_pose(xr, e):
            return np.array([xr[0] + e[0], xr[1] + e[1], xr[2]])

        # ③ IK. 解けなければ 順に縮退: e を据え置き -> x_ref を据え置き (e だけ進める) -> 両方据え置き
        #    「e だけ進める」がないと、可動範囲の端で外向きの指令 (ポリシーは出し続ける) が入っている間、
        #    力を抜いても e が戻らず、押されても逃げなくなる
        x_wanted = x_ref_new
        q = self._solve(cmd_pose(x_ref_new, e_new), q4_new)
        accepted_e = q is not None
        if q is None:
            q = self._solve(cmd_pose(x_ref_new, self._adm.e), q4_new)
            if q is None:
                x_ref_new = self._x_ref.copy()
                q = self._solve(cmd_pose(x_ref_new, e_new), q4_new)
                accepted_e = q is not None
            if not accepted_e:
                self._adm.hold()
                e_new, ve_new = self._adm.e, self._adm.v
            if q is None:
                q = self._solve(cmd_pose(x_ref_new, e_new), q4_new)
                if q is None:
                    q = np.append(self._q[:3], q4_new)  # 現状維持 (J4 だけ動かす)
            if (x_ref_new is not x_wanted and np.any(v[:3] != 0.0)
                    and now - self._blocked_log_time > 2.0):
                self._blocked_log_time = now
                self.get_logger().warn('可動範囲 / 特異点の手前で停止しています')

        # 関節速度の上限: 超える場合は手先の移動量ごと縮める
        dq = q - self._q
        peak = float(np.max(np.abs(dq))) / dt
        if peak > self._qd_max > 0.0:
            s = self._qd_max / peak
            x_ref_new = self._x_ref + s * np.array([
                x_ref_new[0] - self._x_ref[0], x_ref_new[1] - self._x_ref[1],
                wrap(x_ref_new[2] - self._x_ref[2])])
            e_new = self._adm.e + s * (e_new - self._adm.e)
            ve_new = ve_new * s
            q4_new = self._q[3] + s * (q4_new - self._q[3])
            q2 = self._solve(cmd_pose(x_ref_new, e_new), q4_new)
            q = q2 if q2 is not None else self._q + dq * s

        self._x_ref = x_ref_new
        if accepted_e:
            self._adm.commit(e_new, ve_new)
        self._q = q
        q3_ref = self._kin.ik(x_ref_new, self._elbow_sign, q[:3])
        if q3_ref is not None:
            self._q_ref = np.append(q3_ref, q[3])
        elif self._q_ref is None:
            self._q_ref = q.copy()
        self._publish(q, x_ref_new, f)

    # ── 出力 ────────────────────────────────────────────────────────────
    def _publish(self, q, x_ref, f):
        stamp = self.get_clock().now().to_msg()
        js = JointState()
        js.header.stamp = stamp
        js.name = list(self._names)
        js.position = [float(v) for v in q]
        self._cmd_pub.publish(js)
        ref = JointState()
        ref.header.stamp = stamp
        ref.name = list(self._names)
        ref.position = [float(v) for v in self._q_ref]
        self._ref_js_pub.publish(ref)

        def pose_msg(x):
            m = PoseStamped()
            m.header.stamp = stamp
            m.header.frame_id = self._base_frame
            m.pose.position.x, m.pose.position.y = float(x[0]), float(x[1])
            m.pose.position.z = 0.0
            m.pose.orientation.z = math.sin(x[2] / 2.0)
            m.pose.orientation.w = math.cos(x[2] / 2.0)
            return m

        self._ref_pub.publish(pose_msg(x_ref))
        self._cmd_pose_pub.publish(pose_msg(self._kin.fk(q)))
        off = Vector3Stamped()
        off.header.stamp = stamp
        off.header.frame_id = self._base_frame
        off.vector.x, off.vector.y = float(self._adm.e[0]), float(self._adm.e[1])
        self._offset_pub.publish(off)
        fm = Vector3Stamped()
        fm.header = off.header
        fm.vector.x, fm.vector.y = float(f[0]), float(f[1])
        self._force_pub.publish(fm)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CartesianControllerNode()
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
