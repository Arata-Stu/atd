# 通信・性能モニター

Jetson で計測と記録を行い、Notebook の ATD Studio「ライブ → 通信・性能」で見る。監視の初期値は `off`。Studio や SSH が切断されても Jetson での集計・記録は続く。監視から車両指令は送らない。

## 準備と起動

1. Jetson と Notebook で旧コンテナ内の作業を終了し、各ホストで `./scripts/dev.sh --build` を実行する。共通依存に LTTng、Docker イメージに Fast DDS 診断 CLI を追加した。初回はオンラインで構築する。
2. 両方のコンテナで `atd-build --packages-up-to atd_bringup` を実行する。ホストからの入口は `./scripts/build.sh --packages-up-to atd_bringup`。Notebook の Web 環境では [初回準備](../apps/web/README.md)も行い、画面の更新後は `atd-web prepare` を実行する。
3. Jetson ホストで `atd bringup` の構成選択後に監視モードを選ぶ。初回は走行指令を出さない FTG 評価での確認が可能。

   ```bash
   ./scripts/bringup.sh ftg monitoring:=light
   ```

4. Notebook コンテナで `atd-web` を起動し、[ライブ画面](http://127.0.0.1:8766/#live)の「Jetson 接続設定」で SSH 接続先と地図保存先を確認する。「通信・性能 → Jetson（SSH）」で計測点または通信経路を選ぶ。計測開始直後の数秒は未受信のことがある。
5. 終了は Jetson の Ctrl-C。「通信・性能 → 保存記録」でセッションと時点を選び、前後の移動か順次表示で確認する。走行系と Web bridge が停止した後も SSH で取得できる。

`input`、`joy-drive`、`manual`、`vslam`、`localization`、`autonomous`、各 FTG 構成に対応する。`d455` は単独では bridge がないため、ライブ表示には別端末で `atd bringup bridge` を使う。既に bridge を含む構成には重ねて起動しない。`bridge` と `esc-trial` 単独からは監視を開始しない。引数でモードを指定すると既存の D455 設定画面を省略する。開く場合は `--configure` を併用する。

`atd bringup vslam monitoring:=light` では、`vo_odom` の Hz と Age で相対位置の出力受信頻度と、画像由来のヘッダー時刻から監視コンポーネント受信までの経過時間を確認する。露光開始からの実測値ではない。処理時間は `vo_callback`（cuVSLAM ノード全体）と `vo_track`（そのうち追跡処理）に表示し、両者は合算しない。監視用に購読するのは odometry と status で、画像や IMU の購読は増やさない。`vo_odom` の IPC 件数は出力側の受信経路のみを表し、画像の転送方式やコピー回数は判定できない。

| 起動引数 | 内容 |
| --- | --- |
| `monitoring:=off` | 計測用 Publisher、集計スレッド、監視プロセス、記録を起動しない |
| `monitoring:=light` | C++ 計測、ROS graph の接続候補、既存の D455・jtop 診断、約 1 Hz の記録 |
| `monitoring:=diagnostic` | Light に Fast DDS 統計と経路解析を追加する。送受信ノードの負荷が増える |
| `monitoring:=trace` | Light に LTTng の ROS 2 UST イベント記録を追加する。記録開始前の初期化や GPU 完了時刻は対象外 |
| `monitoring_discovery:=true` | Light / Trace に Fast DDS Discovery の経路推定を追加する。既定は false |

導入バージョン、統計の粒度と制約、Trace の確認方法は [通信・性能の詳細診断](monitor_transport.md) を参照。診断ツールが使えない場合は画面の「診断」に理由が出る。経路の推定やプロセス内通信の受信実績からゼロコピーの成立は判定しない。

## 何を測っているか

各 C++ ノードは既存の受信処理や発行処理で時刻・件数・バイト数だけを記録する。計測点ごとに 2,048 件の固定長バッファを使い、満杯または書き込み競合時は計測サンプルを破棄する。処理側で JSON 化、GPU 同期、ディスク書き込みを行わない。計測のための画像・Depth・点群の追加購読はない。

集計スレッドはプロセス単位で共有する。各ノードが約 1 秒ごとに `/atd/monitoring/metrics` へ統計だけを配信する（`std_msgs/msg/String`、JSON、best effort、depth 1、DDS）。独立した監視プロセスが同じ起動 ID の集計を受け、Jetson では既存の `/diagnostics` と `/system/jetson/diagnostics` も参照する。画面には受信できた最新の集計を表示する。集計の欠番や計測バッファ破棄は元のセンサー欠損と区別する。

| 項目 | 区間と注意点 |
| --- | --- |
| 経過 | 元の header 時刻から受信処理入口、Publish 直前、またはホスト指令送信成功直後までの ROS 時刻差。無効な時刻、未来時刻などは除外する。各行を足し合わせない |
| 処理 | 計測範囲の開始から終了までの単調時計の差。受信行は対象 Callback、配信行は主に publish 呼び出し。非同期 GPU の実行完了時間は含まない場合がある |
| 配信遅延 | DDS の source_timestamp から受信 Callback 入口まで。実行待ちを含む。ホストの実時間で 0〜60 秒の差のみを採用。rclcpp IPC、送信元時刻不明は未計測 |
| 周期・Hz | 計測点の前回開始から今回開始までの間隔と、実時間の窓あたりの実行回数。再生倍率の影響を受ける |
| MB/s | 画像・既存のシリアライズ済みデータなど、サイズを取得できた区間での論理データ量。実際の回線使用量やメモリコピー量とは異なる |
| 受信経路 | 対象 Callback の MessageInfo から rclcpp IPC と DDS の実績を集計。受信側の合計であり、複数の送信元を個別に特定しない |
| SDK 受信 | D455 の SDK 入口でのフレーム数差分。機器カウンタの欠番・時刻間隔異常は累積。DDS 受信件数や recorder 保存件数と区別する |

### 主な計測点

| 系統 | 計測点 |
| --- | --- |
| Pico、EKF | `pico_telemetry`、`ekf_pico`、`ekf_gyro`、`ekf_model_speed`、`ekf_odom`。Pico の stamp はホスト受理時刻 |
| 自己位置、計画 | `vo_odom`、`localization_status`、`planning_input`、`plan`。cuVSLAM 内部の画像受信は直接計測しない |
| 操舵、速度 | `steering_input`、`steering`、`speed_input`、`speed` |
| FTG | `ftg_depth`、`ftg_odom`、`ftg_update`、`ftg_target`、`ftg_drive_target`、`ftg_drive_speed` |
| 走行指令 | `pose_to_drive` は照合に使った姿勢の元観測、`ftg_to_drive` は進路の元観測、`joy_to_drive` は Joy 入力から、対応するホストの drive 成功まで。Pico の受理や PWM 反映・物理応答は未計測 |
| 録画 | `recorder_infra1/2` は録画中に既存の writer に渡された件数と書き込み呼び出し時間。キャッシュやファイル確定までは測らない |
| Notebook | `bag_infra1/2`、`bag_depth`、`bag_imu`、`gazebo_infra1/2`、`gazebo_imu`、`gazebo_gyro`、`gazebo_accel`。発行処理を計測し、元の記録時刻と実時間の差を経過時間にしない |

### 警告の設定

[既定 YAML](../ros2_ws/src/atd_bringup/config/monitoring.yaml) では許容値は未設定。以下は試験用の例であり、車両の許容値ではない。コンテナから読める YAML に保存し、`monitoring_config:=/data/results/runs/bringup/monitoring.yaml` のように指定する。

```yaml
reserve_mib: 512
limits:
  ftg_depth: {min_hz: 28, age_p99_ms: 30}
  ftg_update: {duration_p99_ms: 10}
  ftg_drive_target: {delivery_p99_ms: 3}
```

計測点の 1 集計区間の P99 が上限を超えた場合、または Hz が下限を割った場合に警告する。時間閾値については個々の有効サンプルの超過数と割合も表示する。10 秒・60 秒・開始以降の値は同じノード・PID・計測点について受信した集計を使う。直近の窓は集計終了時刻を基準にする。無効・未受信は合格扱いにしない。警告は走行条件や停止判定に介入しない。

## 保存と接続

- 保存先は計測したホストの `/data/results/runs/monitoring/<日本時間>_<構成>_<監視モード>_<識別子>/`。例は `2026-12-16_14-25-30_vslam-vo-640x480x30_light_0123456789ab`。従来の UTC 名も読み取り、両形式を開始時刻順に表示する。各セッションに `session.json`、圧縮済みの `frames.zlib`、位置を示す `index` を作る。書き込み終了後に索引を追記する。異常終了時には末尾の集計が失われる場合がある。既存記録は上書きも自動削除もしない。
- 空き容量が既定 512 MiB を下回ると監視プロセスが終了する。監視プロセスの終了は走行停止条件にしない。ROS の実行や rosbag の空き容量を保証する設定ではない。
- ライブは同じ Jetson の Web bridge を SSH 経由で読み取る。集計が 2.5 秒以上更新されないノードは表示から外し、保存フレーム自体が 3.5 秒を超えた場合や終了済みの場合はライブ表示を解除する。
- 保存記録は最新 200 セッションを一覧にする。Jetson 側のホストパスは Studio の地図保存先 `…/results/maps` の隣の `…/results/runs/monitoring` として解決する。保存先が異なる場合は接続設定とコンテナの mount を確認する。Jetson で標準 Python の読取処理を実行し、選択した集計だけを返す。Notebook から Jetson の DDS には接続しない。

## Notebook での使用と比較

- `atd gazebo closed-loop --web --monitoring light` は地図走行用。Studio の観測先に Gazebo を選ぶ。
- `atd bringup gazebo monitoring:=light`、`atd replay --monitoring light` は観測先に Notebook を選ぶ。通常の cuVSLAM 再生に対応する。保存地図検証、NDT 比較、Gazebo の別系統の FTG 実行はこの起動オプションの対象外。
- 実機の比較ではカメラ・地図・電力・温度・記録条件を合わせ、OFF、Light（画面閉）、Light（画面開）、Diagnostic をそれぞれ複数回実行する。自己位置の比較には両条件で同じ [vslam_latency.py](../scripts/tools/vslam_latency.py) を別端末から `python3 scripts/tools/vslam_latency.py --warmup 5 --duration 30` で使える。画像本体は購読しないが、比較用の観測ノードにも負荷がある。観測件数、マッチ数、P99、CPU・GPU・RAM・電力を併記する。
- 監視前後の画像 Subscriber 数は `ros2 topic info -v /camera/camera/infra1/image_rect_raw` などで確認する。別プロセスで画像の hz や bw を測ると、その購読が転送を追加し得る。Jetson 実機での負荷、完全なゼロコピー、走行性能への影響は未検証。
