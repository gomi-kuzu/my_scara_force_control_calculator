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
| `single_task` | `Press the key 5 on the sampler` | タスク文。動作中も `ros2 param set /scara_policy single_task "..."` で変えられる |
| `device` | `cuda:0` | 推論に使う GPU |
| `dry_run` | `false` | `true`: 予測を `/scara_policy/dry_run_reference` に出すだけで、ロボットは動かさない |
| `with_robot` | `true` | `false`: `scara_policy` だけ起動する |

そのほかの設定は [config/policy.yaml](../config/policy.yaml)。

### ロボットと推論を別の PC で動かす

ロボット・FSR・カメラ・ゲームパッドはノート PC、推論はデスクトップにする場合。
アドミッタンスの制御はノート PC の中で完結するので、手先の柔らかさはネットワークの遅れに影響されない。

```bash
export ROS_DOMAIN_ID=42      # 両方の PC で同じ値にする

# ノート PC (GPU・lerobot・モデルは不要)
ros2 launch my_scara_force_control_calculator scara_gamepad.launch.py \
  force_source:=fsr use_camera:=true stretch_per_joint:="[10,10,10,12]"

# デスクトップ
ros2 launch my_scara_force_control_calculator scara_policy.launch.py with_robot:=false \
  policy_path:=... single_task:="..."
```

- `scara_gamepad.launch.py` の `stretch_per_joint` の既定値は収集時と違うので、必ず指定する。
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
