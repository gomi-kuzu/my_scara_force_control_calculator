"""Arduino UNO + 薄膜圧力センサ (FSR) -> WrenchStamped.

Arduino からは 1 行に 1 つの AD 値 (0〜1023) が届く。行の最後の整数を値として使うので、
"512" でも試運転スケッチの "SensorValue:512" でも読める。

    AD 値 ─(ゼロ点補正)─(校正表で N に変換)─(ローパス)─(不感帯)─▶ |F| [N]
    F = |F| · force_direction  (frame_id = sensor_frame, 既定 tool0)

FSR は押す方向の力しか測れないので、力の向きはセンサ面の向きとして固定で与える。
校正表 (calib_adc / calib_force) は既知の重りを載せて実測した値に置き換えること。
"""

from __future__ import annotations

import math
import re

import numpy as np
import rclpy
import serial
from std_srvs.srv import Trigger
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from std_msgs.msg import Int32

_INT_RE = re.compile(r'-?\d+')


def parse_line(line: str):
    """行の最後の整数を返す (無ければ None)."""
    m = _INT_RE.findall(line)
    return int(m[-1]) if m else None


class ForceConverter:
    """AD 値 -> 力 [N] (ゼロ点・校正表・ローパス・不感帯)."""

    def __init__(self, calib_adc, calib_force, cutoff_hz: float, deadband: float,
                 zero_samples: int):
        adc = np.asarray(calib_adc, dtype=float)
        frc = np.asarray(calib_force, dtype=float)
        if adc.shape != frc.shape or adc.size < 2 or np.any(np.diff(adc) <= 0):
            raise ValueError('calib_adc は単調増加, calib_force と同じ長さ (2 点以上) にしてください')
        self.adc, self.force = adc, frc
        self.cutoff_hz = cutoff_hz
        self.deadband = deadband
        self.zero_samples = zero_samples
        self.offset = 0.0
        self._zero_buf = []
        self.filtered = 0.0
        self._last_t = None

    def rezero(self, samples: int):
        """ゼロ点を取り直す (次の samples 個の AD 値の中央値をゼロにする)."""
        self.zero_samples = max(1, int(samples))
        self._zero_buf = []
        self.filtered = 0.0
        self._last_t = None

    @property
    def zeroed(self) -> bool:
        return len(self._zero_buf) >= self.zero_samples

    def update(self, raw: int, t: float):
        """新しい AD 値を入れて力 [N] を返す. ゼロ点取得中は None."""
        if not self.zeroed:
            self._zero_buf.append(raw)
            if self.zeroed:
                self.offset = float(np.median(self._zero_buf))
            return None
        f = float(np.interp(max(0.0, raw - self.offset), self.adc, self.force))
        if self._last_t is None or self.cutoff_hz <= 0.0:
            self.filtered = f
        else:
            dt = max(0.0, t - self._last_t)
            alpha = 1.0 - math.exp(-2.0 * math.pi * self.cutoff_hz * dt)
            self.filtered += alpha * (f - self.filtered)
        self._last_t = t
        return self.filtered if self.filtered > self.deadband else 0.0


class FsrSensorNode(Node):
    def __init__(self, **kwargs):
        super().__init__('fsr_force_sensor', **kwargs)
        p = self.declare_parameter
        p('port', '/dev/ttyACM0')
        p('baudrate', 115200)
        p('topic', '/scara/tool_force')
        p('sensor_frame', 'tool0')
        p('force_direction', [0.0, -1.0, 0.0])   # センサ面を押す力の向き (sensor_frame)
        # 校正表 (ゼロ点補正後の AD 値 -> N). 既定値は仮: 0〜1023 を 0〜49 N (5 kgf) に直線で割り当て
        p('calib_adc', [0.0, 1023.0])
        p('calib_force', [0.0, 49.0])
        p('zero_on_start', True)
        p('zero_samples', 50)
        p('cutoff_hz', 10.0)
        p('deadband', 0.3)                       # [N]
        p('poll_rate', 200.0)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self._port, self._baud = g('port'), int(g('baudrate'))
        self._frame = g('sensor_frame')
        d = np.asarray(g('force_direction'), dtype=float)
        self._dir = d / np.linalg.norm(d)
        self._conv = ForceConverter(g('calib_adc'), g('calib_force'), float(g('cutoff_hz')),
                                    float(g('deadband')),
                                    int(g('zero_samples')) if g('zero_on_start') else 0)
        self._pub = self.create_publisher(WrenchStamped, g('topic'), 10)
        self._raw_pub = self.create_publisher(Int32, '~/raw', 10)
        self._ser = None
        self._buf = b''
        self._zero_logged = False
        self._zero_n = max(1, int(g('zero_samples')))
        self.create_service(Trigger, '~/zero', self._srv_zero)
        self.create_timer(1.0 / float(g('poll_rate')), self._poll)
        self.get_logger().info(
            f'{self._port} @ {self._baud} bps, 向き {self._dir.tolist()} ({self._frame}), '
            f'校正表 {len(self._conv.adc)} 点, ローパス {self._conv.cutoff_hz} Hz')
        if self._conv.zero_samples:
            self.get_logger().info('起動直後はセンサに触れないでください (ゼロ点を取得します)')

    def _srv_zero(self, rq, rs):
        """ゼロ点を取り直す. 何も触れていないときに呼ぶ (取得中は力を配信しない)."""
        self._conv.rezero(self._zero_n)
        self._zero_logged = False
        rs.success = True
        rs.message = f'FSR のゼロ点を取り直します ({self._zero_n} サンプル)。センサに触れないでください'
        self.get_logger().info(rs.message)
        return rs

    def _open(self):
        try:
            self._ser = serial.Serial(self._port, self._baud, timeout=0)
            self._buf = b''
            self.get_logger().info(f'{self._port} を開きました')
        except serial.SerialException as e:
            self._ser = None
            self.get_logger().warn(f'{self._port} を開けません: {e}', throttle_duration_sec=5.0)

    def _poll(self):
        if self._ser is None:
            self._open()
            return
        try:
            data = self._ser.read(4096)
        except (serial.SerialException, OSError) as e:
            self.get_logger().warn(f'読み取りエラー: {e} (再接続します)')
            try:
                self._ser.close()
            finally:
                self._ser = None
            return
        if not data:
            return
        self._buf += data
        *lines, self._buf = self._buf.split(b'\n')
        t = self.get_clock().now().nanoseconds * 1e-9
        for raw_line in lines:
            raw = parse_line(raw_line.decode('ascii', errors='ignore'))
            if raw is None:
                continue
            self._raw_pub.publish(Int32(data=raw))
            f = self._conv.update(raw, t)
            if f is None:
                continue
            if not self._zero_logged:
                self._zero_logged = True
                self.get_logger().info(f'ゼロ点: AD {self._conv.offset:.0f}')
            self._publish(f)

    def _publish(self, f: float):
        w = WrenchStamped()
        w.header.stamp = self.get_clock().now().to_msg()
        w.header.frame_id = self._frame
        w.wrench.force.x, w.wrench.force.y, w.wrench.force.z = (float(f * v) for v in self._dir)
        self._pub.publish(w)


def main(args=None):
    rclpy.init(args=args)
    node = FsrSensorNode()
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
