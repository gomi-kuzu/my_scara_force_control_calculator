# 学習データの収集 (rosbag)

[README](../README.md) に戻る

SmolVLA などの模倣学習用に、テレオペのデモを **1 エピソード = 1 MCAP bag** で記録する。
方針は lekiwi_ros2_teleop の data_pipeline.md と同じ。

- **raw を落とさず記録する**: 時刻同期、特徴量の選び方、LeRobot 形式への変換は、後段のオフライン処理で何度でもやり直せるようにする。
- **「何のデータか」を必ず残す**: 各トピックの意味 (signal spec)、収集時の環境、コードとパラメータの状態をエピソードと一緒に保存する。

## 1. 記録するもの

### トピック

| トピック | 中身 | 学習での使いどころ |
|---|---|---|
| `/scara/joint_states` | 実測の関節角 J1〜J4 [rad]、50 Hz | **observation.state** |
| `/scara_cartesian_controller/reference_joint_states` | 操作の目標の関節角 [rad]。アドミッタンスのずれを**含まない** | **action (推奨)** |
| `/scara/joint_commands` | サーボへの関節指令 [rad]。アドミッタンスのずれを**含む** | 解析用 |
| `/scara/camera/wrist/image_raw/compressed` | 手先カメラ (JPEG, 640×480, 30 fps) | **observation.images.wrist** |
| `/scara_cartesian_controller/reference_pose` | 操作の目標 x_ref (手先の x, y, yaw) | 解析用 |
| `/scara_cartesian_controller/command_pose` | 実際に送った手先の目標 (x_ref + e) | 解析用 |
| `/scara_cartesian_controller/admittance_offset` | アドミッタンスのずれ e [m] | 接触の解析 |
| `/scara_cartesian_controller/force_base` | アドミッタンスに入れた力 (base 座標) [N] | 接触の解析 |
| `/scara/tool_force` | FSR の力 (tool0 座標) [N] | 接触の判定、state の候補 |
| `/fsr_force_sensor/raw` | FSR の AD 値 (校正前) | 校正のやり直し |
| `/scara/cmd_twist` | ゲームパッドの手先速度指令 | 操作の解析 |
| `/scara/home_request` | 基本姿勢へ戻る指令 | 区間の切り出し |
| `/joy` | ゲームパッドの生入力 | 操作の解析 |
| `/robot_description` | 記録時の URDF 全文 | 運動学の再現 |

各トピックの単位・座標系・意味は [recording_metadata.py](../my_scara_force_control_calculator/recording_metadata.py) の `build_signal_spec()` が唯一の定義で、`session.yaml` の `signal_spec` にも全文が残る。
**単位や意味を変えたら `SIGNAL_SPEC_VERSION` を上げる。**

### action を「アドミッタンスを足す前の目標」にする理由

関節指令 (`/scara/joint_commands`) には、外力で逃げた分 e が入っている。これを action にすると、ポリシーは「当たって逃げる動き」まで真似して学ぶ。
デプロイ時はその上にもう一度アドミッタンスが効くので、逃げる動きが二重になる。
`reference_joint_states` を action にすれば、外力への反応はデモでもデプロイでも同じコントローラが受け持つ。

### メタデータ

```
<output_root>/<session_name>/
    session.yaml            タスク・収集環境・signal spec・URDF の sha256
    software.json           各パッケージの git (commit / branch / dirty)・ライブラリの版
    git_<repo>.diff         未コミットの変更があったときの git diff HEAD
    urdf/                   記録時の URDF
    params_session_start/   起動時の各ノードのパラメータ (ros2 param dump)
    episode_000000/
        bag/                rosbag2 (metadata.yaml + *.mcap)
        episode.yaml        タスク・開始/終了・成否・トピックごとの件数とレート・警告・sha256
        params/             エピソード開始時の各ノードのパラメータ
```

- **パラメータ**: launch の引数で上書きした値 (stretch、関節速度の上限など) も、実際に動いていた値として残る。アドミッタンスの M・D・K、基本姿勢、カメラの露出なども含む。
- **git**: 未コミットの変更があるときは、記録開始時に警告が出て、差分が `git_<repo>.diff` に保存される。
- **sha256**: bag の中身のハッシュ。後で原本が書き換わっていないかを確かめられる。

## 2. 収集の手順

### 起動 (ターミナル 2 つ)

```bash
# ① ロボット・ゲームパッド・FSR・手先カメラ
ros2 launch my_scara_force_control_calculator scara_gamepad.launch.py \
  force_source:=fsr use_camera:=true stretch_per_joint:="[10,10,10,12]"

# ② レコーダー
ros2 launch my_scara_force_control_calculator scara_bag_record.launch.py \
  single_task:="Press the key 5 on the sampler" \
  sampler_model:="EP-1320" sampler_position_mm:="178,6" \
  camera_mount:="棒の上, 下向き" lighting:="天井 LED + デスクライト"
```

`session_name` を省略すると、起動時刻から `session_YYYYmmdd_HHMMSS` を作る。既存の名前を渡すと、そのセッションに追記する (番号は続きから)。

### 記録前の確認

- レコーダーの起動ログに、未コミットの変更の警告が出ていないか (出たら、コミットしてから収集するのが望ましい)。
- 手先カメラのログで `実測 30.0 fps` が出ているか。
- FSR のゼロ点: 起動直後の 0.25 秒間はセンサに触れない。
- ロボットを基本姿勢に置く (L2 + SELECT)。

### 1 エピソードの流れ

| 操作 | ボタン (右手) | サービス |
|---|---|---|
| 基本姿勢に戻る | L2 + SELECT (左手) | |
| 記録開始 | ○ | `/scara_bag_recorder/toggle_episode` |
| デモ (L2 + 十字キー・スティック) | | |
| 記録停止 | ○ | `/scara_bag_recorder/toggle_episode` |
| 成功 / 失敗を付ける | △ / × | `mark_last_success` / `mark_last_failure` |

```bash
# ボタンの代わりにサービスでも操作できる
ros2 service call /scara_bag_recorder/toggle_episode std_srvs/srv/Trigger
ros2 service call /scara_bag_recorder/mark_last_success std_srvs/srv/Trigger
```

- **毎回、基本姿勢から始めて基本姿勢で終える**と、エピソードの始まりと終わりが揃う。
- 成否は停止後に付ける。付けないと `outcome: unlabeled` のまま残る。付け直しもできる (直前のエピソードのみ)。
- タスクを変えるときは、記録していない間に `ros2 param set /scara_bag_recorder single_task "..."`。次のエピソードから反映される。

### 停止後の自動チェック

停止すると、bag の `metadata.yaml` からトピックごとの件数と平均レートを `episode.yaml` の `topic_summary` に書く。
次の場合は `warnings` に残し、ログにも警告を出す。

- 1 件も記録されなかったトピック (配信元のノードが起動していない、など)
- 関節角・関節指令が 40 Hz 未満、カメラが 25 Hz 未満

記録開始時にも、配信されていないトピックと、型が複数あるトピック (rosbag2 が黙って記録しない) を警告し、`episode.yaml` に残す。

### 失敗したエピソードの扱い

- **操作ミス・中断など、学習に使えないもの**: `episode_XXXXXX/` をディレクトリごと削除してよい。各エピソードは独立していて、番号が飛んでも後段の変換は困らない。
- **タスクとしての失敗 (押せなかった、隣のキーを押した)**: × で `failure` を付けて残す。失敗の分析や評価に使える。

## 3. 個人情報について

- `software.json` には、既定ではホスト名・ユーザー名を残さない (`include_host_info:=true` で残す)。
- `operator` や `note` などの自由記述に、個人名を書かないように注意する (データセットを公開する場合)。
- `params*/` のパラメータには、URDF やカメラのデバイスの**絶対パス**が含まれる (ホームディレクトリ名やカメラのシリアル番号が入る)。
  データセットを公開するときは、変換の段階で除くか置き換える。
