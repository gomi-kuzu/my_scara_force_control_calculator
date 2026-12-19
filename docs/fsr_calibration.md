# FSR の校正

FSR の出力は力に対して非線形なので、既知の重りで AD 値と力の対応表を作り、
[config/fsr.yaml](../config/fsr.yaml) の `calib_adc` / `calib_force` に書く。
表の間は直線補間する。既定値 (`[0, 1023]` → `[0, 49]` N) は仮の値。

## 手順

1. センサノードだけ起動する (起動直後はセンサに触れない)
   ```bash
   ros2 run my_scara_force_control_calculator fsr_force_sensor --ros-args \
       --params-file install/my_scara_force_control_calculator/share/my_scara_force_control_calculator/config/fsr.yaml
   ```
2. ログの `ゼロ点: AD xx` を控える
3. 重りを載せ、AD 値を読む
   ```bash
   ros2 topic echo /fsr_force_sensor/raw
   ```
   棒に取り付けた状態で、実際に力がかかる位置・向きで載せるのが望ましい。
4. 「AD 値 − ゼロ点」と「重さ [kg] × 9.81 = 力 [N]」を、0 g から 5 kg まで 5〜8 点ほど記録する
5. 表を yaml に書く (AD 値は単調増加にする)
   ```yaml
   calib_adc:   [0.0, 120.0, 300.0, 520.0, 700.0, 850.0]
   calib_force: [0.0,   1.0,   4.9,  14.7,  29.4,  49.0]
   ```

## 注意

- FSR はヒステリシスとドリフトがあり、同じ力でも押し始めと戻りで値が違う。精度は数十 % 程度と考える
- 長時間押し続けると値がじわじわ上がる (クリープ)
- 取り付け時の予圧でゼロ点がずれるので、`zero_on_start: true` のまま使い、起動時は触れない
- ノイズが気になる場合は `cutoff_hz` (ローパス) を下げる。下げすぎるとアドミッタンスの反応が遅れる
