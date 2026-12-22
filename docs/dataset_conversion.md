# rosbag から LeRobot Dataset への変換

[README に戻る](../README.md) / [学習データの収集](data_collection.md)

`scara_bag_recorder` で録ったセッションを、LeRobot Dataset (v3) に変換する。
スクリプトは [rosbag_to_lerobot.py](../my_scara_force_control_calculator/rosbag_to_lerobot.py)。
lerobot と rosbag2_py の両方が import できる環境で実行する。

## 1. 中身

1 フレーム = 手先カメラの 1 枚 (30 Hz)。各フレームに、`header.stamp` が最も近い関節角を対応させる。

| feature | 元のトピック | 形 | 単位 |
|---|---|---|---|
| `observation.state` | `/scara/joint_states` の position | (4,) J1..J4 | rad |
| `action` | `/scara_cartesian_controller/reference_joint_states` の position | (4,) J1..J4 | rad |
| `observation.images.wrist` | `/scara/camera/wrist/image_raw/compressed` (JPEG → RGB) | (480, 640, 3) | mp4 (AV1) |

- **action は参照軌道** (操作者の意図した手先の目標を IK したもの)。アドミッタンスのずれ $e$ を含まない。理由は [data_collection.md](data_collection.md) の「action を『アドミッタンスを足す前の目標』にする理由」。デプロイ時もこの値をコントローラの参照として渡し、アドミッタンスを効かせる。
- **時刻は `header.stamp` で合わせる**。rosbag2 の受信が詰まっても、送信側の時刻は正しい。
- `timestamp` 列は LeRobot の規則で `frame_index / fps`。カメラが 30 Hz から外れていたら警告を出す。

## 2. 処理

1. **エピソードの選択**: 既定は `outcome: success` だけ。`--outcomes success failure` や `--episodes 0-20` / `--exclude 3,8` で変えられる。
2. **bag の検証**: `episode.yaml` に記録した sha256 と、今の bag のハッシュを比べる。違えば skip (原本が書き換わっている)。
3. **全トピックがそろった区間に切り詰める**: 記録開始直後の、rosbag2 が購読を終えるまでの区間を落とす。
4. **止まっている区間を落とす** (`--no-trim-idle` で無効): action が最初の値から 0.5° 以上変わる 0.5 s 前から、最後の値に落ち着いた 0.5 s 後までを残す。記録開始後に一呼吸おいた区間などを学習させると、ポリシーが動き出さなくなりやすい。
5. **同期の確認**: 各フレームで、カメラと関節角・action の時刻のずれが `--sync-tolerance-ms` (既定 20 ms) を超えたら捨てる。

## 3. 手順

```bash
S=~/scara_bags/session_XXXXXXXX_XXXXXX

# 1) analyze: dataset は作らず、各エピソードのフレーム数・切り詰め量・時刻のずれを表示する
ros2 run my_scara_force_control_calculator scara_rosbag_to_lerobot --session-dir $S --mode analyze

# 2) convert
ros2 run my_scara_force_control_calculator scara_rosbag_to_lerobot --session-dir $S --mode convert \
    --repo-id local/scara_sampler_v0
```

- 出力先は `~/lerobot_datasets/<repo-id>` (`--root` で変更)。既にあれば止まるので、作り直すときは消してから実行する。
- 複数セッションをまとめるときは `--session-dir` に並べる。
- タスク文は `episode.yaml` の `single_task`。`--task "..."` で全エピソードを上書きできる。
- `--task-mode next_key` にすると、フレームごとに「次に押すキー」の文になる (下の節)。
- 動画のエンコードに時間がかかる (目安: 4 万フレームで約 10 分)。

## 3.1 次に押すキーをタスク文にする (`--task-mode next_key`)

曲を弾くタスクでは、同じキーの前で見える景色がほぼ同じなのに、次に押すキーが場面ごとに違う
(例: レの後はド・ミ・レのどれもある)。今の画像と関節角だけでは次のキーが決まらないので、
「次に押すキー」をタスク文で与える。デプロイ時は `scara_sequencer` が曲の順に同じ文を出す
([policy_deployment.md](policy_deployment.md) の 5 章)。

```bash
# 打鍵の検出結果と、キーごとのフレーム数を確かめる
ros2 run my_scara_force_control_calculator scara_rosbag_to_lerobot --session-dir $S --mode analyze \
    --task-mode next_key
ros2 run my_scara_force_control_calculator scara_rosbag_to_lerobot --session-dir $S --mode convert \
    --task-mode next_key --repo-id local/scara_sampler_v1_nextkey
```

- **打鍵の検出**: 参照関節角 (action と同じトピック) から手先の前後位置 x を求め、3 mm 以上前に出て、最も前の位置から 3 mm 戻った時点を 1 打とする。FSR は柔らかいキーの打鍵をほとんど拾えないので使わない。
- **キーの判定**: 打鍵の頂点での手先の y と J4 を、[config/sampler_keys.yaml](../config/sampler_keys.yaml) のキーの位置と比べる (縦置きのサンプラーは、段を J4 のチルトで選ぶ)。
- **ラベル**: フレームの文は「そのフレームより後に検出が成立する最初の打鍵のキー」。シーケンサーも検出が成立した瞬間に次の文に切り替えるので、切り替わりのタイミングが学習時と一致する。操作者が実際に次に押したキーを使うので、押し直し (同じキーの連続) もそのまま入る。
- 最後の打鍵より後のフレーム (基本姿勢に戻る動き) は使わない。キーを判定できない打鍵があるエピソードは skip する。
- 検出とキーの判定は [strokes.py](../my_scara_force_control_calculator/strokes.py) の同じ関数を、変換とシーケンサーの両方が使う。キーの位置や閾値を変えたら、dataset を作り直す。
- 各エピソードの打鍵 (時刻・位置・キー) は `provenance/conversion.json` の `strokes`、使ったキーの定義は `meta/info.json` の `x_scara.next_key` に残る。

## 4. タイミングの可視化 (`--plot`)

1 エピソードについて、整形前 (bag の生メッセージ) と整形後 (dataset のフレーム) の周期を 1 枚の PNG に描く。
`analyze` でも `convert` でも付けられる。

```bash
# episode_index 9 の先頭 6 秒 (既定の時間窓)
ros2 run my_scara_force_control_calculator scara_rosbag_to_lerobot --session-dir $S --mode analyze \
    --plot --plot-episode 9
# 区間を指定 / 全区間 (--plot-end-s -1)
ros2 run my_scara_force_control_calculator scara_rosbag_to_lerobot --session-dir $S --mode analyze \
    --plot --plot-episode 45 --plot-start-s 20 --plot-end-s 22
```

保存先は `<session>/analysis_plots/timing_<episode>_<区間>.png` (`--plot-dir` で変更)。
全区間だと点が密集して周期が読めないので、既定は先頭 6 秒だけ。

| パネル | 中身 | 見どころ |
|---|---|---|
| 1) BEFORE: header.stamp の間隔 | 送信側が付けた時刻の間隔 (対数軸) | カメラ 33 ms (32/36 ms を交互)、関節 20 ms で水平なら送信は安定 |
| 2) BEFORE: 受信時刻の間隔 | bag に書かれた受信時刻の間隔 | 全トピックが同時に 100 ms 以上跳ね、直後に 0.1 ms 程度へ落ちていれば rosbag2 の受信詰まり (遅れてまとめて届いた)。1) が平らなら欠損ではない |
| 3) ラスター | 各トピックのメッセージ時刻と、dataset に入ったフレーム (最下段) | 緑 = 全トピックがそろった区間、灰 = 止まっていて落とした区間 |
| 4) AFTER: 使った元メッセージの間隔 | dataset の連続フレームに使った、カメラ・関節角・action の元メッセージの時刻の間隔 | カメラは 33 ms。関節は 50 Hz を 30 Hz で拾うので 20 / 40 ms を交互に取る (平均 33 ms) |
| 5) AFTER: ずれ | 各フレームでのカメラと state / action の時刻差、と dataset の timestamp (`frame_index / fps`) と実時刻の差 | 赤破線 (許容幅) より下なら棄却なし。黒線が 1 フレーム (33 ms) に近づくなら、カメラの実レートが `--fps` とずれている |

## 5. 出力に残る情報

- `meta/info.json` の `x_scara`: signal spec 全文、単位、action の意味、元セッション名、変換条件の要約。
- `provenance/conversion.json`: 変換パラメータ、変換したコードの git 状態、エピソードごとの対応 (dataset の episode 番号 ↔ 元の `session/episode_XXXXXX`、uuid、bag の sha256、切り詰めたフレーム数、時刻のずれの分位点)、skip したエピソードと理由。
- `provenance/<session>_session.yaml`: 収集時のセッション情報のコピー。

dataset の episode 番号は 0 から振り直される。元のエピソードは `provenance/conversion.json` の `episodes[].source` で引ける。

## 6. 確認

```bash
python -c "
from lerobot.datasets.lerobot_dataset import LeRobotDataset
ds = LeRobotDataset('local/scara_sampler_v0', root='$HOME/lerobot_datasets/local/scara_sampler_v0')
print(ds.num_episodes, ds.num_frames, ds.features.keys())"
```

公開する前に、`provenance/` と `meta/` に個人情報 (ホームディレクトリのパスなど) が入っていないか確認する。
変換スクリプトはセッション名だけを残し、ホスト名・ユーザー名は記録しない。
