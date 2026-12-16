# atd_sensors

D455 の起動要求を保存し、Jetson の librealsense SDK で実機対応を確認してから ROS driver を起動する。SDK の Python binding は使わない。`atd_realsense_probe` は C++20 の照会 CLI で、stream の列挙と `config.can_resolve()` の検査だけを行い、pipeline を start しない。

[カメラ校正手順](../../../docs/camera_calibration.md)で Stereo / Stereo + RGB の記録と Notebook の `d455_calibrate` を扱う。

## 起動要求と実機対応

| stream | 未保存時の要求 |
| --- | --- |
| infra1 / infra2 | 両方 ON、640×480、90 fps、Y8 |
| color | ON、640×480、30 fps、RGB8 |
| depth | OFF（設定値640×480、30 fps、Z16） |
| accel / gyro | 両方 ON、200 / 400 Hz、MOTION_XYZ32F |

この表は要求する初期値であり、接続済み個体の対応一覧ではない。SDK、firmware、接続状態によっては要求値が対応しない。特に accel 200 Hz も実機照会で検査し、未対応の場合に別の周波数へ自動変更しない。stream ごとの存在確認に加え、全ON構成の同時成立を SDK で検査する。検査成功は実際の配信速度・欠落・USB帯域の実測とは区別する。

ROS driver は左右 Infra に1つの `depth_module.infra_profile` を使う。左右の ON/OFF は独立し、両方 ON の解像度とFPSは共通とする。IMU は既定 `unite_imu_method=0` で生の accel / gyro を別々に配信する。1または2で統合する場合は両方を ON にする。全stream OFF の直接launchはSDK照会もdriver起動も行わない。

赤外線ドットを投影する D455 の IR エミッターは既定で OFF。[起動手順](../../../docs/bringup.md#ftg-で-d455-の-ir-エミッターを切り替える) に従い、今回だけの指定を使う。固定時は `depth_module.emitter_on_off=false` と `depth_module.emitter_enabled` の整数 0（OFF）または 1（ON）を渡す。

### 交互発光の選別

`emitter_enabled:=alternating` は ATD の component 起動専用。左右 IR と Depth を同じ解像度・FPS で有効化する。`infra_profile` と `depth_profile` の一方だけ指定した場合は両方に使い、両方省略時は 640×480 @ 60 Hz。HDR、常時発光、ROS driver の同期を無効化し、`depth_module.emitter_enabled=1`、`depth_module.emitter_on_off=true`、`atd_emitter_split=true` を要求する。機器側が交互に切り替える。Jetson のコンテナで `ros2 param get /camera/camera depth_module.emitter_on_off` により設定を確認できる。

[ドライバー側](https://github.com/carbuncle01/realsense-ros/blob/6a459e9938f8e9cf3b807dbad28620ba62fb926b/realsense2_camera/include/atd_emitter_driver.hpp)で SDK の交互設定を読み返し、Y8 左右 IR と Z16 Depth の組合せを検査する。[選別処理](https://github.com/carbuncle01/realsense-ros/blob/6a459e9938f8e9cf3b807dbad28620ba62fb926b/realsense2_camera/include/atd_emitter_split.hpp) は機器の `FRAME_COUNTER` が等しい 3 入力を SDK ハンドルのまま最大 3 組保持し、全ての `FRAME_EMITTER_MODE` が同じ 0 または 1 の場合だけ採用する。隣接する番号で状態が切り替わった時に、0 なら左右 IR、1 なら Depth を通常の ROS 変換に渡す。開始時・欠番後の最初の有効組は同期確認に使う。欠測時に番号の偶奇から発光状態を推測しない。RGB・IMU は選別対象外。選別後の画像は本来の時刻とドライバーの metadata 配信経路を維持する。

`/diagnostics` の `depth SDK ingress` に選別前の発光履歴と各種累計を追加する。Web 監視は画像購読を追加しない。ドライバーが CPU で縦横 16 画素ごとに、左 IR の水平隣接画素の絶対差と Depth の非ゼロ率を標本集計する。これは発光とメタデータの対応を調べる補助情報。SDK 入口から ROS 配信までのゼロコピーや実機での発光を保証しない。

## 操作

```bash
# Jetson の起動済み ATD Docker を使うホスト入口
./scripts/build.sh --packages-up-to atd_bringup
./scripts/bringup.sh d455
./scripts/bringup.sh manual
```

対話端末かつlaunch引数なしなら、実機の選択→stream ON/OFF・対応モード選択→保存して起動へ進む。fzf がなければ番号選択を使う。対応モードが分からない状態では候補を作らない。複数のD455はserialで選び、保存済みserialが接続されていない場合も別の個体を自動選択しない。

保存先は `/data/results/runs/bringup/d455.yaml`。`camera_config:=絶対パス` で変更できる。保存ファイルはJSON互換のYAMLで、通常のYAMLも `python3-yaml` で読める。C++ SDK CLI、保存用Pythonモジュール、ROS launch は別の処理であり、設定保存だけでは配信は開始しない。

```bash
# 保存設定・指定値で直接起動（非TTYでも可）
./scripts/bringup.sh d455 camera_serial:=SERIAL enable_depth:=false
# 引数があるときも設定TUIを開く
./scripts/bringup.sh manual --configure camera_config:=/data/results/runs/bringup/d455.yaml
# SDK・ROSを使わない実行予定の表示
./scripts/bringup.sh --dry-run d455
```

単独の ROS launch は `ros2 launch atd_sensors d455.launch.py`。`config` / `serial` と `enable_infra1`、`enable_infra2`、`enable_color`、`enable_depth`、`enable_accel`、`enable_gyro`、`infra_profile`、`color_profile`、`depth_profile`、`accel_fps`、`gyro_fps`、`unite_imu_method` を受ける。profile は `640x480x90` の形式。空の引数は保存設定を使う。保存ファイル未作成の既定pathだけは要求初期値を使い、明示した他の欠損pathは失敗させる。

SDKの列挙と検査は、Jetson のDocker内で次のように確認できる。

```bash
ros2 run atd_sensors atd_realsense_probe --list
ros2 run atd_sensors atd_realsense_probe --serial SERIAL --validate --stream infra1:640:480:90 --stream infra2:640:480:90
```

namespace/name は `camera/camera`、topic は `/camera/camera/infra1/...` 等、基準frameは `camera_link`。D455内部のstatic TFは公式driverの `publish_tf=true` / `tf_publish_rate=0.0` に任せ、車両への取付TFは `atd_vehicle_description` が担当する。

## D455 の SDK 入口診断

`d455.launch.py` と ATD の bringup では、既定で毎秒 `/diagnostics` に発行する。`diagnostics_period:=0.0` で停止でき、変更は起動時に適用する。

```bash
# Jetson の ATD コンテナ内
ros2 topic echo /diagnostics
```

有効な左右 IR、RGB、加速度、ジャイロ、Depth の各ストリームに `SDK ingress` の項目が出る。SDK が ROS driver にフレームを引き渡した時点で集計し、画像の加工や ROS メッセージの発行はその後に行う。カウンタは stream を再起動すると初期化される。

Notebook の Web UI で「ライブ観測」→「Jetson（SSH）」を選ぶと、同じ診断からストリームごとの受信 Hz、欠番、時刻の間隔異常を確認できる。Jetson 側で Web bridge を起動する。`manual` には bridge が含まれ、`d455` 単独の場合は別の端末で `./scripts/bringup.sh bridge` を起動する。Web bridge が購読するカメラ由来のデータは `/diagnostics` の集計値のみで、観測による画像・IMU 本体の購読や GPU からの読み戻しは発生しない。

| 主な値 | 見方 |
| --- | --- |
| `callback_frames` | SDK から受け取ったフレーム数。購読者の有無によらず計測する |
| `device_counter_frames` / `missing_counter_slots` | 機器カウンタ付きフレーム数と、連続する機器カウンタで観測した番号の飛び。未取得時は SDK 生成の番号で補完しない |
| `device_timestamp_frames` / `device_timestamp_gaps` | 機器時刻付きフレーム数と、間隔が設定周期の1.5倍以上だった回数。D455 IMU のように機器カウンタがない場合にも使えるが、時刻の間隔から欠落数は確定できない |
| `counter_regressions` / `device_timestamp_regressions` | 逆行の回数。周回・リセット等で基準を取り直し、欠落数には加えない |
| `last_callback_age_ms` | 最終 SDK コールバックからの経過時間。無受信が1秒続くと ERROR |

記録の `mapping` / `calibration` profile では診断も任意トピックとして保存する。同一時間帯で機器カウンタの飛びや時刻間隔の異常が増えていれば、SDK コールバックまでの経路を調査する。SDK 入力が連続し bag 側だけで欠落が見える場合は、ROS driver 内の処理、DDS、recorder、ストレージが候補となる。診断サンプルの間引きや必要なメタデータの欠落がある場合は、切り分けできる範囲が狭まる。

### Jetson Orin で CUDA zero-copy を比較する

Jetson ホストで下記を順に使う。両構成で SDK と driver の固定 commit は共通。切り替える際は運転・記録を終了してコンテナを停止し、同じ名前で再作成する。
Jetson の `atd dev` は新規起動・ビルド時に `zero-copy`、`cuda`、`off` を選べる。既定は `zero-copy`。`--realsense-cuda` に値を渡すと選択を省略できる。起動済みコンテナへの再接続では、引数を省略すると稼働中の CUDA モードを引き継ぐ。

```bash
# A: SDK CUDA 有効、CUDA zero-copy 無効
./scripts/dev.sh --build --realsense-cuda cuda
# B: SDK CUDA と CUDA zero-copy を有効化
./scripts/dev.sh --build --realsense-cuda zero-copy
# SDK CUDA 無効
./scripts/dev.sh --build --realsense-cuda off
```

各構成で同じ D455、firmware、ストリーム設定を使い、`./scripts/bringup.sh d455 diagnostics_period:=1.0` で起動する。コンテナ内の `printenv ATD_REALSENSE_CUDA_MODE` で構成を確認し、`ros2 topic echo /diagnostics` で定常区間の累積値の差分をストリームごとに比較する。試験構成では画像フレームに SDK の `rs2_get_frame_gpu_data` を呼び、検査した `gpu_pointer_checks` と GPU から参照可能な `gpu_mapped_frames` を出す。正の差分は、SDK コールバックで渡されたそのフレームのメモリを GPU から参照でき、ポインタ取得時のアップロードが発生していないことを示す。両構成で受信数と既存の欠落診断も照合する。[SDK API](https://github.com/realsenseai/librealsense/blob/v2.59.2/include/librealsense2/h/rs_frame.h)

CUDA 処理区間の転送削減を測る場合は、別の試験で両構成とも同じ RGB／Depth プロファイルと `align_depth.enable` を使い、対応する出力を購読した状態で CUDA メモリ転送をプロファイルする。SDK 入口の診断値からは、アライメント内部の転送量、USB 取得から SDK 入口までのコピー、ROS メッセージ生成や rosbag 保存でのコピーは測れない。

### 左右 IR の SDK → CUDA を単独で計測する

停車したまま D455 と Jetson Orin を使う。RealSense の bringup を終了し、`zero-copy` モードの ATD コンテナのシェルで実行する。付属の CUDA Toolkit で計測用バイナリを一時ディレクトリにコンパイルするため、自作 ROS package の再ビルドや車両ノードの起動は不要。

```bash
cd /workspaces/atd
python3 scripts/tools/d455_cuda_benchmark.py run --serial SERIAL
```

左右 IR 640×480 Y8 @90 Hz の同じフレーム対を使い、明示コピー後に CUDA で1回読み取る経路と、SDK の GPU ポインタを直接 CUDA で1回読み取る経路を比較する。カーネルは同じ画素反転で、実行順はフレーム対ごとに交互に入れ替える。ウォームアップ450組と計測2700組が既定。各経路の初回出力を元画像と照合する。CUDA の出力は計測終了点で GPU メモリ上にあり、出力検証用の読み戻しは計測区間の外で行う。

- `complete_ms` は SDK フレームを保持した状態から、明示アップロードまたは GPU ポインタ取得を行い、ホスト側で CUDA 完了を確認するまでの実時間。CUDA イベント間の `kernel_ms` とあわせて p50／p95／p99 を見る。`paired.copy_minus_mapped_complete_ms` が正なら直参照の方が短い。`paired.first_on_pair` はそれぞれが先に動いた組の分布を示す。
- 明示アップロードの入力は1組614,400 B、90組/sなら約55.3 MB/s。直参照では、このベンチの明示アップロードが0 B。Jetson の DRAM アクセス量と、USB から SDK のフレーム対受け取りまでの経過時間は別の指標。
- 左右のどちらかで GPU ポインタを取得できない組には、直参照の時間を付けない。出力の `mapped_frames` と `paired_samples` で比較範囲を確認する。計測中に SDK が返した片眼のみのフレームセット数、左右のフレーム番号の飛び、計測ループが消費した組数/s も保存する。マッピングが一部または全部で使えない場合も結果を保存し、終了コード2を返す。
- `--path copy` は明示コピーのみ。CUDA モードでも実行できるので、SDK ビルドを変えた明示コピー同士を比べる際に使う。直参照そのものの効果はまず同一ビルド・同一フレーム対の計測を見る。複数回実行する場合は電力モード、温度、別プロセスの GPU 負荷を揃える。CUDA の実転送を追う場合はプロファイラで別試行として計測する。

この計測は、SDK フレームを直接消費する GPU 処理に適用可能な効果を調べる。ATD の ROS Image → cuVSLAM、Depth のアライメント、記録中の遅延は、それぞれ実際に使う経路で別途測る。以前の停車記録で3モードとも約89.87組/sだった結果は、記録スループットの比較に使える。

Jetson Orin での2026-12-07の停車試験では、左右とも2700/2700フレームがGPUから直参照でき、欠番ゼロで89.876組/sだった。明示コピー／直参照の完了時間は p50 が114.4／116.3 µs、p99 が229.0／163.8 µs。組ごとの「明示コピー時間 − 直参照時間」の中央値は、明示コピーが先の組では +31.7 µs、直参照が先の組では −37.4 µs だった。この試行では実行順に伴う差が大きかった。

直前に同じフレームのもう一方の経路を実行する影響を外すには、`--path interleaved` を使う。4組ごとに「明示コピー、直参照、直参照、明示コピー」の順で、各組につき一方だけ実行する。このモードの `--pairs` は4の倍数。既定の2700組では各経路を1350組ずつ試行し、`copy_all` と `interleaved.mapped` の完了時間の分布を比較する。直参照を試行した件数と計測できた件数は `interleaved` に残る。

```bash
python3 scripts/tools/d455_cuda_benchmark.py run --serial SERIAL --path interleaved
```

同日の停車試験 `20261207-235903-zero-copy-interleaved-umc83906` では、直参照を試行した1350組すべてで左右両方を直参照できた。全2700組で欠番・片眼のみのフレームセットがなく、89.872組/sだった。明示コピー／直参照の完了時間は p50 が123.0／123.3 µs、p95 が157.1／151.1 µs、p99 が578.6／240.1 µs。中央値はほぼ同じで、直参照のp99は338.5 µs短かった。CUDAイベント区間のp99も492.9／103.6 µsであり、完了時間のp99差を明示アップロードの所要時間とは同定できない。2方式とも直参照のp99が短かったが、方式ごとの試行は各1回である。

`/data/results/runs/d455_cuda_benchmark/<run>/` に `samples.json`、`summary.json`、`run.log` を保存する。計測済みのサンプルは Jetson の電源を切った後も Notebook や Mac で再集計できる。

```bash
python3 scripts/tools/d455_cuda_benchmark.py summarize /path/to/samples.json
```

### Jetson の電源を切った状態で検証する

- Mac／Notebook では D455 の保存設定、TUI、launch 構造、Docker モード選択、計測結果の集計を自動テストできる。C++ の要求解析も、SDK や USB を使わずに確認できる。
- Linux Notebook の既存環境では [Gazebo のステレオ配信ベンチマーク](../../../docs/gazebo_monza.md#撮影レートと容量の読み方) で ROS 側の配信・ペアリングを、[保存済み bag の replay](../atd_localization/README.md#notebook-で別の走行-bag-を検証する) で自己位置推定を検証できる。bag に診断と recorder の受信トレースがあれば、`scripts/tools/compare_stereo_recording.py` で SDK 入口、ROS publish、recorder 受信、MCAP 保存も再比較できる。
- Jetson Orin 上での GPU マッピング率と SDK → CUDA の効果量には、実機と D455 での測定が必要。

## 実装と検証範囲

Docker が固定する SDK `v2.59.2` と、公式 driver `4.59.2` をベースとする ATD 向け fork を使う。[SDK config API](https://github.com/realsenseai/librealsense/blob/v2.59.2/include/librealsense2/hpp/rs_pipeline.hpp)・[上流の driver launch](https://github.com/realsenseai/realsense-ros/blob/4.59.2/realsense2_camera/launch/rs_launch.py)・[driver fork](https://github.com/carbuncle01/realsense-ros)

portable tests は設定・不正値・SDK応答・TUI・launch構造をfakeの照会／ROSモジュールで検証する。ホストにはROS・SDK・カメラがないため、C++ SDK CLIの対象SDKとの実build、ROS packageのbuild/install、実USB列挙、組合せ検査、実配信と実TFの検証は別途必要。照会CLIはセンサを開始しないが、driverと同時に実行せず、停止後に設定を変更する。
