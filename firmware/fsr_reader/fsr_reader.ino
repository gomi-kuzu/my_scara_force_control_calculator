// 薄膜圧力センサ (FSR) の AD 値をシリアルに送る (Arduino UNO)
//
// 試運転スケッチ (9600 bps, 50 ms 間隔 = 20 Hz) からの変更点:
//   - 115200 bps, 5 ms 間隔 (200 Hz)。アドミッタンス制御 (50 Hz) より十分速くする
//   - 4 回平均してノイズを減らす
//   - 1 行に数値だけを送る (Arduino IDE のシリアルプロッタでもそのまま見られる)
//
// ROS 側: ros2 run my_scara_force_control_calculator fsr_force_sensor --ros-args -p port:=/dev/ttyACM0

const int kAnalogPin = A0;
const unsigned long kPeriodUs = 5000;  // 200 Hz
const int kAverage = 4;

unsigned long next_us;

void setup() {
  Serial.begin(115200);
  next_us = micros();
}

void loop() {
  if ((long)(micros() - next_us) < 0) {
    return;
  }
  next_us += kPeriodUs;

  long sum = 0;
  for (int i = 0; i < kAverage; ++i) {
    sum += analogRead(kAnalogPin);
  }
  Serial.println(sum / kAverage);
}
