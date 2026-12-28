# 学習済みポリシー (SmolVLA) のデプロイ

[README に戻る](../README.md) / [学習データの収集](data_collection.md) / [学習用ノートブック](../notebooks/train_smolvla_scara_colab.ipynb)

ローカルの GPU で SmolVLA を動かし、アドミッタンス制御で手先を柔らかくしたままロボットを動かす。

## 1. しくみ

```
手先カメラ・関節角 ─▶ scara_policy (GPU) ─/scara/cmd_reference_joints─▶ scara_cartesian_controller ─/scara/joint_commands─▶ ドライバ
                                             参照関節角 [rad]               x_ref = FK(参照)
FSR ───────────────────────────────────────/scara/tool_force──────────▶  x_cmd = x_ref + e
```

- ポリシーの出力は、学習データの action と同じ「アドミッタンスのずれ $`e`$ を含まない参照」。関節指令には直接流さず、コントローラの $`x_\text{ref}`$ に入れる。外力への反応は収集時と同じコントローラが受け持つ。
- コントローラは $`x_\text{ref}`$ を参照へ、速度の上限 (`reference_max_*`) を付けて近づける。1 N を超える力を受けている間は、力に逆らう向きには進めない (収集時の操作と同じ規則)。
- 推論は別スレッドで 0.5 s ごとに行い、アクションチャンク (50 個 = 1.67 s) を 50 Hz に補間して出す。チャンクは画像の撮影時刻を起点に再生するので、推論時間の分は読み飛ばされる。新しいチャンクへは 0.2 s かけて切り替える。
- デッドマン (L2) は `scara_policy` だけでなくコントローラも直接見る。通信が悪くても、離せばすぐ止まる。
- `deadman_latch:=true` のときは、L2 を 1 回押すと保持する (ゲームパッドを置いてギターなどを弾けるように)。保持は次のときに解除される: もう一度 L2 を押す / ゲームパッドの入力が 0.5 s 途絶える (`joy_timeout`) / ポリシーが止まる (曲の終わり、R1、エラー。`latch_release_on_policy_stop`)。保持中は離しても止まらないので、すぐ L2 に手が届く所にゲームパッドを置く。アドミッタンスは保持中も効いているので、手先を押せば逃げる
- 指令の優先順位は 基本姿勢への復帰 > 手動の速度指令 > ポリシー。

## 2. 起動

lerobot と ROS 2 の両方が import できる環境でビルド・実行する。

```bash
ros2 launch my_scara_force_control_calculator scara_policy.launch.py \
  policy_path:=$HOME/jazzy_ws/outputs/train/smolvla_scara_sampler/261220/020000/pretrained_model \
  single_task:="Press the key 5 on the sampler"
```

**`single_task` は学習データのタスク文と同じ文にする。** 学習データ側の文は `meta/tasks.parquet` で確認できる。

ロボット・ゲームパッド・FSR・手先カメラも一緒に起動する。`stretch_per_joint` などの既定値は [data_collection.md](data_collection.md) の収集時のコマンドに合わせてある。
収集時に違う値を使った場合は、そちら (元セッションの `params/`) に合わせる。

| 引数 | 既定 | 意味 |
|---|---|---|
| `policy_path` | (必須) | チェックポイントの `pretrained_model` |
| `single_task` | (空) | タスク文。動作中も `ros2 param set /scara_policy single_task "..."` で変えられる |
| `use_sequencer` | `false` | `true`: `scara_sequencer` が曲の順に指示文を出す (5 章) |
| `sequencer_mode` | `manual` | `manual`: START で次の音へ / `auto`: 打鍵を検出して次の音へ |
| `keys_config` | `config/sampler_keys.yaml` | キーの位置と曲。dataset の変換に使ったものと同じにする |
| `device` | `cuda:0` | 推論に使う GPU |
| `dry_run` | `false` | `true`: 予測を `/scara_policy/dry_run_reference` に出すだけで、ロボットは動かさない |
| `with_robot` | `true` | `false`: `scara_policy` だけ起動する |
| `deadman_latch` | `false` | `true`: L2 を 1 回押すとデッドマンを保持し、もう一度押すと解除 (手を離して演奏するとき用) |

そのほかの設定は [config/policy.yaml](../config/policy.yaml)。

### ロボットと推論を別の PC で動かす

ロボット・FSR・カメラ・ゲームパッドはノート PC、推論はデスクトップにする場合。
アドミッタンスの制御はノート PC の中で完結するので、手先の柔らかさはネットワークの遅れに影響されない。

```bash
export ROS_DOMAIN_ID=42      # 両方の PC で同じ値にする

# ノート PC (GPU・lerobot・モデルは不要)
ros2 launch my_scara_force_control_calculator scara_gamepad.launch.py \
  force_source:=fsr use_camera:=true stretch_per_joint:="[10,10,10,12]" max_velocity_deg_s:=30.0 \
  deadman_latch:=true                       # 手を離して演奏するとき (L2 を 1 回押すと保持)
# ノート PC: 曲を弾くとき (サンプラーを USB でつなぐ。5.1 節)
ros2 run my_scara_force_control_calculator scara_sequencer --ros-args -p mode:=midi

# デスクトップ
ros2 launch my_scara_force_control_calculator scara_policy.launch.py with_robot:=false \
  policy_path:=... use_sequencer:=false     # 1 つのタスク文で動かすなら single_task:="..."
```

- `scara_gamepad.launch.py` の `stretch_per_joint` の既定値は収集時と違うので、必ず指定する。
- `deadman_latch` はゲームパッドのノード (ノート PC) の設定。デスクトップの launch に付けても効かない (`with_robot:=false` なので)。保持はポリシーの停止でも解除される (`/scara_policy/status` はネットワーク越しに届く)。
- シーケンサーはどちらか一方の PC でだけ起動する。デスクトップでも起動すると (`use_sequencer:=true`) 指示文が混ざる。
- 両方の PC で、同じコミットのこのパッケージを使う。
- **時計を合わせる** (両方に chrony を入れ、`chronyc tracking` の `System time` が 10 ms 程度以下)。画像・関節角の時刻をデスクトップの時計と比べるため。ノート PC が 0.2 s 以上遅れていると開始できず、進んでいると古い画像を検出できない。
- 同じ LAN につなぐ。ルーターのプライバシーセパレーター (AP isolation) は切る。wifi は 5 GHz 帯が無難。
- 画像が 0.3 s 以上途切れると一時停止し、届けば再開する。

起動前に、デスクトップで通信を確認する:

```bash
ros2 topic hz /scara/camera/wrist/image_raw/compressed      # 約 30 Hz
ros2 topic delay /scara/camera/wrist/image_raw/compressed   # 安定して 0.1 s 未満。負なら時計がずれている
ros2 topic hz /scara/joint_states                           # 約 50 Hz
```

## 3. 操作

| 入力 | 動き |
|---|---|
| L2 + SELECT | 基本姿勢へ戻る (開始前に行う) |
| R1 | ポリシーの開始 / 停止 (`/scara_policy/toggle`。`start` / `stop` もある) |
| L2 (押している間) | ポリシーで動く。**離すとその場で止まる** |
| L2 + 十字キー・スティック | 手動操作に切り替わる。離すと、その位置の観測から推論し直して再開 |

止まっている理由は `/scara_policy/status` とログに出る。

次の場合は動かない (動作中なら止まる):

- 関節角・画像・力 (`/scara/tool_force`) のどれかが途絶えた。力が来ないと手先が柔らかくならないため (`require_force`)
- 開始時の関節角が学習データの範囲から 5° 以上外れている
- 開始から 120 s たった (`max_duration`)

出力は学習データの action の範囲 + 2° に制限する。
FSR は水平方向の力だけを、センサ面を押す向きに測る。それ以外の部分 (リンクなど) がぶつかっても、アドミッタンスでは逃げない。

## 4. 初めて動かすとき

1. **mock**: `use_mock:=true force_source:=gamepad`。L1 の疑似外力で、ポリシーの動作中も手先が逃げることを RViz で見る (カメラは実物をつなぐ)。
2. **実機で dry_run**: `dry_run:=true`。ゲームパッドでデモと同じ操作をしながら、`/scara_policy/dry_run_reference` と `/scara_cartesian_controller/reference_joint_states` を plotjuggler で見比べる。
3. **実機**: サンプラーを外した状態で動かし、L2 を離して止まること、手先を押して逃げることを確かめてから、サンプラーを置く。

## 5. 曲を弾く (次に押すキーの指示)

1 つのタスク文で曲全体を学習すると、同じキーの前で見える景色が同じなのに次のキーが場面ごとに違うため、
順番どおりに弾けない。そこで、[`--task-mode next_key`](dataset_conversion.md) で作った dataset
(タスク文 = `Press the "2" key.` のような次に押すキー) で学習し、デプロイ時は `scara_sequencer` が
曲の順に指示文を出す。曲の順番を覚えるのはシーケンサーで、ポリシーは「言われたキーを押す」だけを担う。

```bash
ros2 launch my_scara_force_control_calculator scara_policy.launch.py \
  policy_path:=.../pretrained_model use_sequencer:=true sequencer_mode:=manual
```

```
scara_sequencer ─/scara/policy_task (String, latched)─▶ scara_policy: 指示文を差し替え、今のチャンクを捨てて推論し直す
      ▲
      └─ /scara_cartesian_controller/reference_joint_states から打鍵を検出 (変換と同じ strokes.py)
```

| mode | 次の音へ進むとき |
|---|---|
| `manual` | 人が音と動きを確かめて START を押したとき。打鍵の検出はログに出すだけ |
| `auto` | ポリシーの動作中に、指示どおりのキーの打鍵を検出したとき。違うキーなら進めない (同じ指示のままなので押し直す) |
| `midi` | ポリシーの動作中に、サンプラーの MIDI で指示どおりの音が鳴ったとき。違う音や、鳴らなかった打鍵 (押し損ね) では進めない |

- まず `manual` で試す。「次に押すキーさえ正しく与えれば押せるか」を、自動の判定と切り離して確かめられる。ログの「打鍵: ...」が人の判断と合っていれば、`auto` に進む。
- ゲームパッド: START 次の音 / L3 1 音戻す / R3 曲の最初へ (サービス `/scara_sequencer/next`, `prev`, `reset`)。今の指示は `/scara_sequencer/status` とログに出る。
- 最後の音を終えるとポリシーを止める。もう一度 R1 で開始すると曲の最初から。
- 指示文が変わると、ポリシーは前の指示のチャンクを捨てて推論し直す。推論の間 (数百 ms) はその場で止まる。

### 5.1 MIDI で自動で進める (`sequencer_mode:=midi`)

サンプラー (EP-1320) を USB でつなぐと、叩いたキーの MIDI ノート (note_on) が届く。
キーとノートの対応は [config/sampler_keys.yaml](../config/sampler_keys.yaml) の `midi_note`
(ド "." 57 / レ "intra" 59 / ミ "2" 61 / ソ "5" 64。曲は 61 59 57 59 61 61 61 59 59 59 61 64 64)。
打鍵の検出 (`auto`) と違い「実際に鳴ったか」で判定するので、ストロークが浅くて鳴らなかった打鍵では進まない。

```bash
pip install mido python-rtmidi      # leros_jazzy に入っていなければ
ros2 launch my_scara_force_control_calculator scara_policy.launch.py \
  policy_path:=.../pretrained_model use_sequencer:=true sequencer_mode:=midi
```

| パラメータ (scara_sequencer) | 既定値 | 意味 |
|---|---|---|
| `midi_port` | `EP-1320,Teenage` | 名前にどれかを含む入力ポートを使う。見つからなければ 2 秒ごとに探す (抜き挿しにも追従) |
| `midi_channel` | `-1` | 1〜16 で絞る。-1 は全チャンネル |
| `midi_switch` | `on_retract` | `on_retract`: 正しい音が鳴った後、腕が戻り始めた時点 (打鍵の検出) で切り替える / `immediate`: 鳴った時点 |
| `midi_retract_timeout_s` | `1.0` | `on_retract` で、打鍵の検出が来なくてもこの時間で切り替える |
| `midi_stroke_window_s` | `0.6` | 打鍵の検出が音より先に来たとき、この時間以内の音ならすぐ切り替える |
| `count_only_when_running` | `true` | `false` にするとポリシーが止まっていても数える (手で叩いて動作を試すとき) |
| `note_topic` | `/scara/sampler/note_on` | 鳴ったノートを `std_msgs/Int32` で出す (記録や成功率の集計に使える) |

- `on_retract` が既定なのは、学習データの指示文が「腕が戻り始めた時点」で切り替わっているから。音は突いた瞬間に鳴るので、`immediate` だと学習時より 0.3 s ほど早く次の指示になる。
- START / L3 / R3 での手動の進め・戻しは midi モードでも使える。数え間違えたら手で合わせる。
- 動作確認: `ros2 run my_scara_force_control_calculator scara_sequencer --ros-args -p mode:=midi -p count_only_when_running:=false` を起動して手でキーを叩くと、ログの指示が曲の順に進む。
