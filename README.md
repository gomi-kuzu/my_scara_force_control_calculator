# my_scara_force_control_calculator

4 軸 SCARA を、ゲームパッドの手先速度指令と位置ベースのアドミッタンス制御で動かす ROS 2 パッケージ。
関節の駆動は [my_scara_robo_controller](https://github.com/gomi-kuzu/my_scara_robo_controller)、
URDF は [three_d_mouse_leader](https://github.com/gomi-kuzu/three_d_mouse_leader) の `urdf/my_4dof_scara/` を使う。

```
game_controller_node ─/joy─▶ scara_joy_teleop ─/scara/cmd_twist─▶ scara_cartesian_controller ─/scara/joint_commands─▶ ドライバ
                                                                       ▲                ▲                                   │
fsr_force_sensor (Arduino + FSR) ──────/scara/tool_force───────────────┘                └──────/scara/joint_states──────────┘
```

| ノード | 役割 |
|---|---|
| `scara_joy_teleop` | ゲームパッド (左手だけ) → 手先速度指令。L1 で疑似外力も出せる |
| `scara_cartesian_controller` | 速度指令の積分 + アドミッタンス + 解析 IK → 関節指令 |
| `fsr_force_sensor` | Arduino UNO の AD 値 → 力 [N] (`WrenchStamped`, tool0 座標) |
| `scara_bag_recorder` | 学習データの記録 (1 エピソード = 1 MCAP bag + メタデータ) |
| `scara_policy` | 学習済みポリシー (SmolVLA) の推論 → 参照関節角。アドミッタンスは効いたまま |
| `scara_sequencer` | 曲の順に「次に押すキー」の指示文をポリシーへ出す (手動 / 打鍵の検出で自動 / サンプラーの MIDI で自動) |

## 操作 (PlayStation 配置, 左手)

| 入力 | 動き |
|---|---|
| L2 (押している間) | デッドマン。離すと止まる。`deadman_latch:=true` で起動すると、1 回押すと保持・もう一度押すと解除 |
| 十字キー 上 / 下 | +X / −X (ベース座標) |
| 十字キー 左 / 右 | +Y / −Y |
| 左スティック 左右 | パン (手先 yaw) |
| 左スティック 上下 | チルト (J4) |
| SELECT / SHARE (L2 と同時に押し続ける) | 基本姿勢 (既定 73, 71.5, −1.5, 0 deg) へゆっくり戻る。他の操作より優先 |
| L1 | 疑似外力 (`force_source:=gamepad` のとき) |

ボタン番号は [config/gamepad.yaml](config/gamepad.yaml)。コントローラによって違うことがあるので、
`ros2 topic echo /joy` で確認して合わせる。

右手側はデータ収集の操作 (`scara_bag_recorder` を起動しているとき):

| 入力 | 動き |
|---|---|
| ○ | 記録の開始 / 停止 |
| △ | 直前のエピソードを成功にする |
| × | 直前のエピソードを失敗にする |
| □ | FSR のゼロ点を取り直す (何も触れていないときに押す) |
| R1 | 学習済みポリシーの開始 / 停止 (`scara_policy` を起動しているとき。動くのは L2 を押している間だけ) |
| START / L3 / R3 | 指示を次の音へ / 1 音戻す / 曲の最初へ (`scara_sequencer` を起動しているとき) |

## アドミッタンス制御

手先の指令を `x_cmd = x_ref + e` とし、ずれ `e` (水平 2 軸) を

    M·ë + D·ė + K·e = F_ext

で動かす。`x_ref` はゲームパッドの指令を積分した目標で、外力を受けている間も操作に追従し続ける。

- 力を抜くと `e → 0` で操作の軌道に戻る (`K = 0` にすると押された位置にとどまる)
- 外力 (`yield_force_threshold` = 1.0 N 超) を受けている間は、力に逆らう向きの操作指令を `x_ref` に積まない (`yield_command_to_force`)
- 外力は tool0 座標で受け取り、ベース座標の水平成分にして使う
- 可動範囲・特異点 (肘が伸びきる付近)・関節速度の上限で IK が通らないときは `e` を据え置く

既定値 `M = 1 kg, D = 28 N·s/m, K = 200 N/m` (ω ≈ 14 rad/s, ζ ≈ 1, 10 N で 50 mm、上限 40 mm)。
[config/controller.yaml](config/controller.yaml) で変える。

## 使い方

```bash
cd ~/ros2_ws/src
git clone https://github.com/gomi-kuzu/three_d_mouse_leader.git
git clone https://github.com/gomi-kuzu/my_scara_robo_controller.git
git clone https://github.com/gomi-kuzu/my_scara_force_control_calculator.git
cd .. && colcon build && source install/setup.bash

# 実機なし (mock + RViz)
ros2 launch my_scara_force_control_calculator scara_gamepad.launch.py use_mock:=true
# L1 で疑似外力を入れてアドミッタンスを試す
ros2 launch my_scara_force_control_calculator scara_gamepad.launch.py use_mock:=true force_source:=gamepad
# 実機 + FSR
ros2 launch my_scara_force_control_calculator scara_gamepad.launch.py force_source:=fsr fsr_port:=/dev/ttyACM0
```

主な launch 引数: `use_mock`, `force_source` (none / gamepad / fsr), `port` (ICS), `fsr_port`,
`max_velocity_deg_s`, `stretch`, `stretch_per_joint`, `use_rviz`, `joy_device_id`。

確認用トピック (plotjuggler 等で見る):
`/scara_cartesian_controller/reference_pose` (操作の目標), `.../command_pose` (実際の指令),
`.../admittance_offset` (e), `.../force_base` (ベース座標の外力), `/fsr_force_sensor/raw` (AD 値)。

## 演奏デモ (学習済みポリシーでサンプラーを弾く)

ロボットまわりとゲームパッド・サンプラーはノート PC、推論 (GPU) だけをデスクトップで動かす。
ポリシーは「次に押すキー」の指示文どおりにキーを押し、`scara_sequencer` がサンプラーの MIDI で
正しい音が鳴ったのを確かめて、曲の順に指示文を進める。

```
ノート PC                                                              デスクトップ (GPU)
  ロボット・FSR・手先カメラ・ゲームパッド (scara_gamepad.launch.py)
     /scara/camera/..., /scara/joint_states ──────────────────────────▶ scara_policy
     scara_cartesian_controller ◀── /scara/cmd_reference_joints ─────── (SmolVLA)
  EP-1320 ─USB MIDI─▶ scara_sequencer ── /scara/policy_task ──────────▶   ▲
                                         (Press the "2" key. など)         │
  scara_joy_teleop ── R1 (開始 / 停止), L2 (デッドマン) ───────────────────┘
```

```bash
export ROS_DOMAIN_ID=42      # 両方の PC で同じ値にする

# ノート PC 1: ロボット・ゲームパッド (データ収集時と同じ設定にする)
ros2 launch my_scara_force_control_calculator scara_gamepad.launch.py \
  force_source:=fsr use_camera:=true stretch_per_joint:="[10,10,10,12]" max_velocity_deg_s:=30.0 \
  deadman_latch:=true
# ノート PC 2: シーケンサー (サンプラーを USB でつないでおく)
ros2 run my_scara_force_control_calculator scara_sequencer --ros-args -p mode:=midi

# デスクトップ: ポリシーだけ
ros2 launch my_scara_force_control_calculator scara_policy.launch.py \
  policy_path:=.../pretrained_model with_robot:=false use_sequencer:=false
```

1. SELECT + L2 で基本姿勢に戻す。
2. L2 を 1 回押す (`deadman_latch:=true` なので押しっぱなし扱いになる)。
3. R1 でポリシーを開始する。ゲームパッドを置いて演奏に加わる。
4. 最後の音が鳴るとポリシーが止まり、デッドマンの保持も解除される。R1 でもう一度開始すると曲の最初から。

- 途中で止めるときは L2 をもう一度押す (保持を解除) か R1。ゲームパッドは手の届く所に置く。
- 指示がずれたら START / L3 / R3 (次の音 / 1 音戻す / 曲の最初へ) で手で合わせる。
- シーケンサーはどちらか一方の PC でだけ起動する (デスクトップは `use_sequencer:=false`)。2 つあると指示文が混ざる。
- 両方の PC で同じコミットのこのパッケージをビルドしておく。時計合わせ (chrony) とネットワークの確認は
  [docs/policy_deployment.md](docs/policy_deployment.md) の「ロボットと推論を別の PC で動かす」。
- キーと MIDI ノートの対応・曲は [config/sampler_keys.yaml](config/sampler_keys.yaml)
  (ミ "2" 61 / レ "intra" 59 / ド "." 57 / ソ "5" 64)。

## FSR (Arduino UNO)

[firmware/fsr_reader](firmware/fsr_reader/fsr_reader.ino) を書き込む (115200 bps, 200 Hz)。
起動直後の 50 サンプルでゼロ点を取るので、その間はセンサに触れない。
校正手順は [docs/fsr_calibration.md](docs/fsr_calibration.md)。

## ドキュメント

- [アルゴリズムまわり](docs/algorithm.md) 
- [FSR の校正](docs/fsr_calibration.md)
- [学習データの収集 (rosbag)](docs/data_collection.md)
- [LeRobot Dataset への変換](docs/dataset_conversion.md)
- [SmolVLA の学習 (Google Colab 用ノートブック)](notebooks/train_smolvla_scara_colab.ipynb)
- [学習済みポリシーのデプロイ](docs/policy_deployment.md)

## テスト (実機不要)

```bash
cd src/my_scara_force_control_calculator && python -m pytest -q test
```
