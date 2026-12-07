# atd_sensors

D455 の起動要求を保存し、Jetson の librealsense SDK で実機対応を確認してから ROS driver を起動する。SDK の Python binding は使わない。`atd_realsense_probe` は C++20 の照会 CLI で、stream の列挙と `config.can_resolve()` の検査だけを行い、pipeline を start しない。

## 起動要求と実機対応

| stream | 未保存時の要求 |
| --- | --- |
| infra1 / infra2 | 両方 ON、640×480、90 fps、Y8 |
| color | ON、640×480、30 fps、RGB8 |
| depth | OFF（設定値640×480、30 fps、Z16） |
| accel / gyro | 両方 ON、200 / 400 Hz、MOTION_XYZ32F |

この表は要求する初期値であり、接続済み個体の対応一覧ではない。SDK、firmware、接続状態によっては要求値が対応しない。特に accel 200 Hz も実機照会で検査し、未対応の場合に別の周波数へ自動変更しない。stream ごとの存在確認に加え、全ON構成の同時成立を SDK で検査する。検査成功は実際の配信速度・欠落・USB帯域の実測とは区別する。

ROS driver は左右 Infra に1つの `depth_module.infra_profile` を使う。左右の ON/OFF は独立し、両方 ON の解像度とFPSは共通とする。IMU は既定 `unite_imu_method=0` で生の accel / gyro を別々に配信する。1または2で統合する場合は両方を ON にする。全stream OFF の直接launchはSDK照会もdriver起動も行わない。

赤外線ドットを投影する D455 の IR エミッターは、ATD の起動時に `depth_module.emitter_enabled=0` で無効にする。Depth の配信は `enable_depth` で個別に指定できる。必要な場合は Jetson の Docker 内で `ros2 param set /camera/camera depth_module.emitter_enabled 1` を実行すると、その起動中は投影を有効にできる。現在値は `ros2 param get /camera/camera depth_module.emitter_enabled` で確認できる。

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

## 実装と検証範囲

Docker が固定する SDK `v2.59.2` と、公式 driver `4.59.2` をベースとする ATD 向け fork を使う。[SDK config API](https://github.com/realsenseai/librealsense/blob/v2.59.2/include/librealsense2/hpp/rs_pipeline.hpp)・[上流の driver launch](https://github.com/realsenseai/realsense-ros/blob/4.59.2/realsense2_camera/launch/rs_launch.py)・[driver fork](https://github.com/carbuncle01/realsense-ros)

portable tests は設定・不正値・SDK応答・TUI・launch構造をfakeの照会／ROSモジュールで検証する。ホストにはROS・SDK・カメラがないため、C++ SDK CLIの対象SDKとの実build、ROS packageのbuild/install、実USB列挙、組合せ検査、実配信と実TFの検証は別途必要。照会CLIはセンサを開始しないが、driverと同時に実行せず、停止後に設定を変更する。
