# atd_localization

D455 の左右 rectified IR と CameraInfo、実測した車体・カメラ間の静的 TF を使い、後輪軸中央の `base_link` を保存地図上で追跡する。既定では cuVGL が初期姿勢候補を出し、cuVSLAM が保存地図への位置合わせと 6DoF ステレオ VO ＋ Gyro Z を担当する。ライブ・bag 再生ともに `localization.launch.py` を使用する。

cuVSLAM のオドメトリと SLAM は平面拘束を有効にする。使用する保存地図にも作成時の平面拘束が有効と記録されている必要がある。無効または未記録の地図は、元の bag から新しい ID で作成する。[地図作成の手順](../../../apps/web/README.md#map)

## Jetson で手動走行を観測する

Notebook で作った cuVSLAM・VGL 地図と HDMap・Raceline を Jetson に転送し、同じモデル export から Jetson 用 engine を準備する。[起動・転送手順](../../../docs/bringup.md)・[VGL engine の準備](../../../docs/vgl_models.md)

Gyro Z 版は ATD の Docker イメージに同梱する。旧環境からの移行時は Jetson ホストで一度 `atd dev --build` を実行する。ジャイロの受信開始から 1 秒間は静止するか、校正済みの車体 Z 軸のバイアス [rad/s] を `--gyro-bias-rad-s` に指定する。比較用の `--tracking visual` は apt 版を使う。Notebook の `atd replay --validate-map` にも同じオプションを使える。[機器別の準備・入出力・補正](../../../docs/planar_vo.md#保存地図での自己位置推定)

Jetson ホストの ATD checkout で実行する。起動時に地図を選択でき、`map_id:=course_a` で直接指定もできる。

```bash
./scripts/build.sh --packages-up-to atd_bringup
./scripts/bringup.sh localization
```

運転はプロポと Pico が担当する。Notebook の ATD Studio「ライブ」で Jetson に接続し、選んだ地図の Raceline、現在位置・向き、符号付き前後速度、追跡状態を確認する。

Jetson の通常の `atd build` は `ATD_BUILD_OFFLINE_TOOLS=OFF` で、ライブ自己位置推定、RPM＋IMU オドメトリ、VGL の手動要求、Web bridge 用の `observation_node` をビルドする。ステレオ bag 入力、NDT 再生、地図の XY 投影と NDT の C++ テストを省く。共通の Python モジュール、設定、起動ファイルと RPM の比較コマンドは維持する。Notebook と CMake 単体の既定は `ON`。

Jetson で再生用ツールも使う場合は次を実行する。テストも含める場合は `atd build --full --packages-up-to atd_localization` を使う。

```bash
atd build --packages-up-to atd_localization --cmake-args -DATD_BUILD_OFFLINE_TOOLS=ON
```

通常ビルドに戻すと、以前の実行ファイルが install に残ることがある。`replay_ndt` と `validate_bag` は現在の構成を `share/atd_localization/offline_tools` で確認し、無効ならビルド方法を表示する。CUDA・cuNDT の設定は CMake キャッシュに残り、オフライン処理を再度有効にすると適用される。

### D455 から自己位置出力までの遅延を測る

Jetson の標準の `localization` を使う。停車したまま測る場合は、保存地図で初期照合できる場所・向きに車両を置く。別ターミナルから同じ ATD コンテナに接続して実行する。計測用スクリプトは CameraInfo、cuVSLAM の odometry と status、地図上の自己位置の status のみ購読する。画像本体の追加購読や Docker イメージの再ビルドは不要。

```bash
# Jetson ホストの1つ目の端末。稼働中の localization があればそのまま使う。
cd ~/workspaces/atd
./scripts/bringup.sh localization map_id:=course_a joy_drive:=false

# 同じ ATD コンテナ内の別端末。ここから先を実行する。
cd /workspaces/atd
python3 scripts/tools/vslam_latency.py --warmup 5 --duration 30
```

左右 CameraInfo を5 ms以内で組にし、左右のうち新しい方の画像時刻と cuVSLAM／ATD の出力時刻を完全一致で突き合わせる。DDS 発行時刻と観測プロセスの受信時刻を分け、欠測・重複と一致件数も出す。RealSense の画像時刻は driver がホスト時刻系に換算した値で、光学的な露光時刻とのオフセットは校正していない。DDS が発行時刻を提供しない場合は発行までの指標が空欄となり、観測プロセス受信までの指標が別に残る。[cuVSLAM のタイムスタンプ処理](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_visual_slam/blob/e4dc8f59816dfca387bcb92364ecaf9207216475/isaac_ros_cuvslam/src/impl/visual_slam_impl.cpp#L689)・[RealSense driver の時刻変換](https://github.com/realsenseai/realsense-ros/blob/4.59.2/realsense2_camera/src/base_realsense_node.cpp)

| 出力 | 計測する区間 |
| --- | --- |
| `image_stamp_to_odometry_publish_ms` | D455 の画像時刻から cuVSLAM が `/visual_slam/tracking/odometry` を発行するまで。VSLAM パイプラインの比較にはこの値を使う |
| `image_stamp_to_map_pose_publish_ms` | 同じ画像時刻から ATD の `/localization/status` が地図上の有効な自己位置を発行するまで。地図照合済みの `tracking` の観測が対象 |
| `odometry_to_map_pose_publish_ms` | 同一観測で上の2つの出力が発行された時刻差 |
| `cuvslam_callback_ms` / `cuvslam_track_ms` | 同一時刻の cuVSLAM ノード内部の計算時間。Track は VO 計算部分の時間 |
| `camera_info_to_odometry_publish_ms` | 左右の CameraInfo のうち遅い方の発行から odometry 発行までの参考値。CameraInfo は画像本体より後に発行されるため負値もあり得る |

結果は `/data/results/runs/vslam_latency/<run>/summary.json` と `latency.csv` に保存する。`summary.json` には区間ごとの p50／p95／p99、計測件数、地図、SDK CUDA モードが入る。`zero-copy`・`cuda`・`off` を比較する場合は、同じ地図・カメラ設定・シーン・電力設定で、地図照合後の同じ長さの区間を測る。画像対に対応する odometry／地図上の自己位置が出た件数も併せて比べる。

## Notebook で別の走行 bag を検証する

通常は Notebook Docker で下記 build 後に `atd-web` を起動し、[自己位置検証](http://127.0.0.1:8766/#localization) から地図と bag を選ぶ。検証結果の地図で Raceline、区間別の推定軌跡、喪失前と復帰時の観測地点を確認できる。[UI の操作](../../../apps/web/README.md#自己位置検証)

Linux Notebook のホストまたはコンテナで `atd replay` を開き、「保存地図で自己位置を検証」→ 地図補正方式 → RViz または画面なし → 保存地図 → 別走行の bag を選ぶ。等速で再生し、末尾で結果を保存する。地図を指定して RViz を開き、bag だけ選ぶこともできる。

```bash
atd replay --validate-map odaiba_s1_cu --rate 1 --rviz
```

RViz は `map` を固定フレームにし、HDMap に登録された境界・走行ラインと、地図上の推定姿勢（橙の矢印）・走行軌跡を重ねる。追跡を失った区間では線を切り、復帰後の最初の姿勢から描画を再開する。再生の末尾で結果を保存し、ウィンドウを閉じるまで最終軌跡を確認できる。再生中にウィンドウを閉じるとその検証を中止する。直接コマンドで `--rviz` を省略すると画面なしで実行する。

地図補正方式が `cuvslam` のときは、Gazebo の closed-loop と同じ2種類の特徴点群が重なる。灰色の **SLAM landmarks (live)** は走行中のランドマーク、紫色の **Map used for localization** は cuVSLAM が保存地図の照合時に配信するランドマーク。RViz はどちらも `PointCloud2` として直接購読する。`vgl` 方式では cuVSLAM は局所 VO を担当するため、この2種類の SLAM 点群は配信されず、HDMap と推定軌跡を表示する。

TUI と直接指定は同じ通信設定を使う。bag 配信元・cuVSLAM・cuVGL は同一の component container 内でステレオ画像を渡す。別プロセスへの配信は Fast DDS SHM が既定で、探索は UDPv4 loopback を使う。UDP で比較する場合は `ATD_REPLAY_DDS=udp atd replay` と指定する。実行時の DDS プロファイルと左右画像のプロセス内購読数は検証結果に記録される。

ROS のコマンドからも Notebook Docker 内で実行できる。選択を省く場合は `--map course_a --bag session_b/lap_2` のように ID と記録ルートからの相対パスを指定する。

```bash
/workspaces/atd/scripts/build.sh --packages-up-to atd_localization
source /workspaces/isaac_ros-dev/install/setup.bash
ros2 run atd_localization validate_bag
```

既定の隔離 ROS domain は 95。地図作成 bag の識別情報、別走行のステレオ入力、静的 TF、対象 GPU 用 engine を検査する。`/data/results/runs/localization/<run>/report.json` に初期位置確定までの時間・追跡時間率・喪失等、`trajectory.csv` に有効な軌跡と車体速度、`hdmap.json` に検証時の HDMap と Raceline を保存する。絶対位置誤差の評価には別途基準位置が必要になる。

RealSense の右 IR `CameraInfo` は、左光学 frame と右側の基線を含む投影行列を持つ場合がある。D455 の左右トピックではこの形式も受理し、左右の画像 frame・解像度と `base_link` から左右光学 frame への静的 TF はそれぞれ検査する。元の bag や校正行列は書き換えない。

Web UI の自己位置検証で **RPM＋IMU EKF** をオンにすると、記録済みの `/localization/rpm_imu/odom` を地図に重ねる。EKF の各原点は、最初に同時刻で比較できた地図上の姿勢に位置・向きを一度合わせる。cuVSLAM の再照合時も変換を固定し、EKF の観測が途切れたところは線を切る。旧検証結果に追加する場合は、EKF を収録した元 bag で再検証する。

**EKF（地図姿勢で補正）** は、保存地図の TF から得た同時刻の車体姿勢を約 1 秒間隔で使い、EKF の相対移動を保つ項と地図姿勢に近づける項で位置・ヨー角をオフライン補正する。各連続区間の最初と最後の対応も使う。対応が 2 点以上ある区間のうち、地図姿勢で挟める範囲を橙の破線で表示する。紫の破線と同時に表示できる。補正結果は `ekf_corrected.json` に保存し、補正前のデータや実行中の TF は更新しない。

### EKF の地図補正を一時停止した場合のずれを測る

RPM＋IMU EKF の `/localization/rpm_imu/odom` を収録した別走行の bag を使う。ステレオ画像の先頭から 5 秒後を起点に、3 秒間を比較する例を示す。

```bash
atd replay --validate-map course_a --bag session_b/lap_2 --rviz \
  --ekf-dropout-start 5 --ekf-dropout 3
```

`--ekf-dropout 0` では、同じ起点から連続した EKF 観測の末尾まで水色で表示する。再生完了時にステレオ画像の末尾より後の EKF 観測も軌跡に加える。途中で地図追跡が途切れても、EKF 観測が続く区間は描画する。終端の差は、末尾付近のステレオ画像に対応する地図姿勢と EKF を比較できた場合に表示する。

TUI の「走行中の表示」からも、5 秒後から 3 秒間または bag 末尾までの比較を選べる。Web UI では「再生設定」で開始時刻と長さを指定し、結果画面で終端と区間最大の差を確認できる。

指定時刻から 0.2 秒以内で最初に対応した地図姿勢に EKF の位置・ヨー角を合わせ、以降は記録済みの EKF の相対移動だけで進める。cuVSLAM / cuVGL は比較基準の地図姿勢を出すため通常どおり動かす。正の比較時間を指定した場合、終端は、実際の開始から指定時間が経過した後、0.2 秒以内で最初に対応した姿勢とする。結果の位置差は XY 平面の距離、ヨー角差は EKF から地図姿勢を引いた角度である。地図追跡または EKF が区間内で途切れた場合は終端・最大値を確定しない。

RViz の **RPM + IMU EKF**（紫）は、EKF の連続区間ごとに最初の地図姿勢で位置合わせした odometry を表示する。**RPM + IMU EKF (map correction withheld)**（水色）は、指定した比較区間の odometry を表示する。いずれも後輪軸中心の平面姿勢を `map` 座標で描く。終端・最大の差は `report.json` の `ekf_dropout` に入り、時刻ごとの比較は `ekf_dropout.csv` に保存される。

### 地図補正を cuVGL に任せる

Notebook コンテナで同じ地図と bag を指定して比較する。

```bash
atd replay --validate-map odaiba_s1_cu --bag "$BAG" --rate 1
atd replay --validate-map odaiba_s1_cu --bag "$BAG" --rate 1 --map-correction-source vgl --vgl-frequency 1
```

既定では cuVGL の初回候補を受けて cuVSLAM が保存地図に照合し、地図補正を担当する。`vgl` では cuVSLAM は局所 VO と `odom → base_link` を担当し、cuVGL が照合画像と同時刻のオドメトリから `map → odom` を計算して TF を発行する。両者は同じ component container の画像を使用する。

`--vgl-frequency` は画像時刻に対する照合頻度（Hz）。`0` は初回照合に成功すると待機する。検証中に別の Notebook コンテナ端末から次のコマンドを実行すると、次の照合を要求できる。

```bash
atd-shell env ROS_DOMAIN_ID=95 ros2 service call /localization/request_hint std_srvs/srv/Trigger '{}'
```

直接 TF を購読する場合、VGL の補正には照合画像の時刻が付く。`/localization/status` は、確認できた直近の補正をその後の VO に適用して画像時刻ごとの地図上の姿勢を配信する。初回＋手動の設定では、次の照合までに蓄積した局所 VO のドリフトが残る。初回照合に成功しても画像と同時刻のオドメトリがまだなく、補正 TF を取得できなかった場合は、VO の開始後に上記サービスで再照合できる。

## ROS 出力

既定の構成では cuVSLAM が `map → odom → base_link` の動的 TF を発行する。`/localization/pose_hint` は VGL の初期位置候補。C++ の `localization_monitor` は診断、同じ観測時刻の `map → odom`・VO odometry、CameraInfo から `/localization/status`（`atd_interfaces/msg/LocalizationStatus`）を配信する。

追跡中は新しい画像時刻の観測が揃った時点で、その姿勢を1回配信する。計画・制御の更新はこの入力に従い、ステレオ30 Hz・90 Hzの切り替えにモニター側の設定変更は不要。Gazebo の閉ループでは同じ追跡区間内で観測済みの直近の地図補正 TF を使える。追跡喪失は診断の受信時に通知し、入力途絶の検査・有効な姿勢を待つ間の状態通知は100 ms周期で行う。

初回の照合は cuVGL が画像を受け取って開始する。既定の構成では、cuVSLAM は候補を受け取って保存地図に照合し、失敗時には `/localization/request_hint` トピックで cuVGL に次の候補を要求する。ATD の監視ノードは候補・診断・TF・オドメトリを観測し、追跡状態を配信する。bag 検証では候補の購読準備を待ってからセンサー再生を開始する。

`state` は `waiting_hint`、`localizing`、`tracking`、`lost`、`stale`。姿勢と車体 x 方向速度 [m/s] は `tracking` 時だけ有効。地図 ID・cuVSLAM 地図と HDMap の SHA-256・セッション ID を同じメッセージに持たせ、別の地図や追跡区間の姿勢を識別する。

## Hobbywing RPM・D455 ジャイロと地図補正の比較

前進走行用の平面 EKF は後輪軸中心の位置・ヨー角・前後速度・ヨー角速度を推定する。
Hobbywing のパルスには回転方向の情報がない。後退区間は評価から除く。
Jetson で `atd bringup input` を起動し、ATD Studio の「車両設定」から「RPM センサーの距離校正」を開く。
停車して開始カウントを取得し、滑りの少ない区間をプロポで低速直進する。完全に停車してから終了カウントを取得し、
後輪軸が実際に進んだ距離 [m] を入力する。開始・終了は同じ Pico 接続で取得する。
画面は `rpm_edges` の増分を距離で割り、`rpm_pulses_per_meter` を表示する。
測定中は「Pico の累積カウント」で入力を確認できる。新しい Pico テレメトリを受けていても値が変わらなければ、駆動時の RPM 信号線とセンサー入力を確認する。増分が 0 の終了操作は測定を確定しない。
保存先は Jetson の `/data/results/runs/vehicle/rpm_calibration.json`。測定距離・パルス差分・Pico シリアルも保存する。

Eigen 開発ヘッダーを含むプロジェクトの Docker 内で `atd-build --packages-up-to atd_bringup` を実行する。
保存値は `manual` / `localization` / `autonomous` の次回起動時に読み込まれ、校正した Pico の信号を使って EKF を起動する。
地図なしの手動走行では `atd bringup manual` で `/localization/rpm_imu/odom` を確認できる。
換算値をその回だけ上書きする場合は `localization` / `autonomous` で `rpm_pulses_per_meter:=実測値` を指定する。
校正ファイルがなく、明示指定もない場合は RPM EKF を起動しない。地図上の VSLAM と比較するための記録例を以下に示す。

```bash
atd bringup localization recording_profile:=calibration
```

ジャイロの既定入力は `/camera/camera/gyro/sample`。D455 の統合 IMU を使う場合は
`rpm_gyro_topic:=/camera/camera/imu` を指定する。後輪軸中心から実測した
カメラ取付 TF とカメラ内部 TF が必要。成分はメッセージのフレームから車体に回転して使う。
Pico の基板時刻差とエッジ数の差から区間の平均速度を求め、同じ受信時刻区間に対応するジャイロを積分する。
実車の RPM EKF は起動時に車体 Z 軸のジャイロバイアスを自動推定する。起動後は Pico と D455 の両方が届く状態で 1 秒以上静止させ、ログの `RPM EKF: stationary gyro Z bias` で採用値 [rad/s] を確認できる。
初回パルスを検出する前でも校正できる。走行中の起動などで条件を満たさない場合は従来の未補正 odom を配信しながら次の静止を待つ。推定が成功すると、その区間から角速度の平均値よりバイアスを引き、過去の姿勢は変更しない。値はノードの再起動まで固定する。ジャイロの欠測で odom 座標系が切り替わっても同じ値を使う。

- Pico の連続した受信区間（各 50 ms 以内）で 1 秒以上パルス増分がなく、ジャイロの標本が 100 件以上であること。接続切替や 30 ms を超えるジャイロの欠測は推定中の区間を破棄する。
- 車体座標の角速度の大きさが最大 0.050 rad/s、平均ベクトルの大きさが 0.015 rad/s 以下、かつ各軸の標本標準偏差が 0.010 rad/s 以下であること。極低速や RPM 信号の断線を静止と区別できない場合がある。
- ノードの起動パラメータ `startup_gyro_bias` は既定で `true`。`false` にすると従来の未補正動作に戻る。`model_speed_topic` を使う模擬車速では自動校正を行わない。cuVSLAM の Gyro Z 校正とは独立している。記録済みの odom は変化しないため、過去の bag で補正を比較するときは Pico、ジャイロ、静的 TF から再計算する。

初回の回転検出後、Pico テレメトリの各区間に対応するジャイロがそろうごとに EKF を更新し、`/localization/rpm_imu/odom` を配信する。更新済み Pico では両 topic とも最大約 100 Hz、旧ファームウェアでは約 50 Hz となる。Jetson の Docker 内で計測する。

```bash
ros2 topic hz /vehicle/pico/telemetry
ros2 topic hz /localization/rpm_imu/odom
```

10 ms 区間では低速時にパルス数が 0 または 1 になりやすい。EKF は区間が短くなるほどパルス数の量子化に由来する速度分散を大きく扱う。
RPM のヘッダーは Jetson の受信時刻なので、画像や IMU との比較には USB 転送の遅延が含まれる。
空転は車速の過大推定になり、回転検出後のセンサー断線はエッジ数だけでは停止と区別できない。
計測ノイズと速度変化の分散は初期設定で、車両での同定が必要。

EKF は RPM で速度、ジャイロで旋回速度を更新する。絶対位置・絶対方位の観測がないため走行距離とともにずれが蓄積する。
比較用の独立した原点を使い、地図 TF と走行指令は既存ノードが担当する。Pico 再接続・入力途絶などで積分できない区間は
新しいフレーム名で再開する。mapping または calibration で記録した bag を Notebook に転送して次を実行する。

```bash
ros2 run atd_localization compare_rpm_imu "/data/record/rosbags/${BAG_NAME}" > "/data/results/runs/${BAG_NAME}-rpm-imu.csv"
```

CSV の1行は VSLAM の画像時刻。区間最初の共通観測で位置・向きを一度合わせ、その変換を固定した
`aligned_ekf_*`、`aligned_vo_*` と地図補正込みの `map_*` を比較できる。EKF は前後の観測から時刻補間する。
`correction_left_m` は直前の地図補正で今回の VO を進めた車体を基準に、今回の地図補正によって
後輪軸中心が左に何 m 動いたかを示す。`correction_forward_m` は前方向、`correction_yaw_deg` は向きの変化（左正）。
同じ地図で VSLAM が再照合した際も、EKF が連続していれば最初の位置合わせを保持する。
再照合後の推定差は地図姿勢と EKF の列で確認できる。地図または EKF の原点が変わった場合は EKF を再度位置合わせする。
追跡区間の先頭や欠測後は、連続観測間の補正量を空欄にする。
この比較で分かるのは推定同士の差で、地図照合の正誤や実車の絶対位置誤差には別の基準が必要。

実車 CSV の `steering_command_rad` は同じ地図・追跡区間・画像時刻の `/control/status` が報告した計算舵角 [rad]。対応する計算がない行は空欄となる。Gazebo は模擬車両の実速度を同じ EKF に入力し、Web の結果画面で GT と操舵指令を比較できる。[Gazebo の比較手順](../../../docs/gazebo_circuits.md#地図補正と車速ジャイロ-ekf-を比較する)

## D455 Depth の bag で CPU と GPU の NDT を比較する

地図作成時とは別の走行で、Depth、同じ光学フレームの CameraInfo、`base_link` までの `/tf_static`、`/localization/rpm_imu/odom` を記録する。Jetson で次の構成を起動し、校正済みの RPM＋ジャイロ EKF が動き、オドメトリの配信が始まってから記録を開始する。Depth のプロファイルは D455 の実機に合わせる。既存 bag にこの4トピックがあればそのまま使える。

```bash
atd bringup manual enable_depth:=true joy_drive:=false \
  recording_config:=/workspaces/atd/ros2_ws/src/atd_recording/config/ndt_replay.yaml
```

`libpcl-dev` が入っていない既存 ATD イメージは `atd dev --build` で再ビルドする。CPU 版の初回は ATD コンテナ内で `atd build --packages-up-to atd_localization --cmake-args -DATD_BUILD_OFFLINE_TOOLS=ON` を実行する。依存先がビルド済みで、NDT の変更を反映するだけなら `--packages-up-to` を `--packages-select` に置き換える。CPU 版だけで再生するには `atd replay ndt --backend pcl` を使う。

ATD のビルドは `--symlink-install` と `Release` が既定。一部の Python・設定ファイルの編集をリンク経由で反映できる。NDT の C++ ソースを更新した場合はコンパイルが必要。

### ATD CUDA NDT をビルドする

初期設定では `ATD_ENABLE_CUDA_NDT=OFF` のため、`--full` だけでは CUDA 版は追加されない。`atd` → `ros2-build` → `ndt-cuda` で依存先を含めてビルドできる。`ros2 pkg executables atd_localization` に `ndt_bag_replay_cuda` が表示されたら、`atd replay ndt --from-run <結果ディレクトリ> --backend cuda` で失敗時の bag・地図・初期姿勢を再利用できる。

CUDA Toolkit（`nvcc` を含む）が入った ATD コンテナでビルドする。Arata の RTX 4060 は `sm_89`、Jetson Orin は `sm_87`。GPU に合わせて `CMAKE_CUDA_ARCHITECTURES` を指定できる。過去に cuPCL を指定したビルドキャッシュでも、下の例は ATD の CUDA 実装を単独で追加する。

```bash
atd ros2-build --full --packages-select atd_localization --cmake-args \
  -DATD_ENABLE_CUDA_NDT=ON -DCMAKE_CUDA_ARCHITECTURES=89 \
  -DATD_CUNDT_LIBRARY= -DATD_CUNDT_INCLUDE_DIR=

ctest --test-dir "${ISAAC_ROS_WS:-/workspaces/isaac_ros-dev}/build/atd_localization" \
  -R '^ndt_cuda_(map|matcher)_test$' --output-on-failure
```

GPU テストは既知の6自由度変換を合成点群から復元し、対応がない入力を棄却することを確認する。実 bag は `--backend pcl-cuda` で PCL と比較し、`--backend cuda` で ATD CUDA NDT だけを実行できる。

ATD CUDA NDT は地図を起動時にボクセル化する。6点以上あり広がりを持つセルの平均・共分散を CPU で求め、正則化した逆共分散を含むハッシュ表を GPU に一度転送する。各スキャンは GPU に一度送り、点ごとに現在のセルと6面隣接セル（DIRECT7）を探索する。点からガウス分布への距離と正規方程式を GPU で集計し、評価ごとに116バイトを CPU に戻す。CPU で6自由度の減衰付き Gauss–Newton 更新を求める。PCL とは目的関数と最適化が異なるため、同じ入力・共通の採否判定・独立参照軌跡で比較する。

### NVIDIA cuNDT をビルドする

cuNDT 版もビルドする場合は、依存先を準備したうえで同一配布の `cudaNDT.h` と `libcudandt.so` を指定する。Jetson Orin で試す候補は `sm_87` を含む NVIDIA の `jp6.x` 配布版。ATD の JetPack 7.2 での実行は未確認。Notebook では対象の CPU・GPU に合う配布物を選ぶ。[NVIDIA の Jetson 向け配布](https://github.com/NVIDIA-AI-IOT/cuPCL/tree/3d6f740a95e7b80a4d37fa50edc60866a74bbebe/cuNDT/lib) [JetPack 7 対応の状況](https://github.com/NVIDIA-AI-IOT/cuPCL/issues/66)

```bash
atd_cundt_dir=/workspaces/atd/.cache/cupcl/jp6.x-3d6f740
atd_cundt_url=https://raw.githubusercontent.com/NVIDIA-AI-IOT/cuPCL/3d6f740a95e7b80a4d37fa50edc60866a74bbebe/cuNDT/lib
mkdir -p "$atd_cundt_dir" &&
  curl -fLsS "$atd_cundt_url/cudaNDT.h" -o "$atd_cundt_dir/cudaNDT.h" &&
  curl -fLsS "$atd_cundt_url/libcudandt.so" -o "$atd_cundt_dir/libcudandt.so" &&
  printf '%s  %s\n' \
    303c49886a12a98e3680c89dbbd3a44512e1b17c564747483be5e6a39ff13488 "$atd_cundt_dir/cudaNDT.h" \
    d34859911e7d2d6bd6dad335c314f0b11d7062377cdc03f8428c022bf7305a49 "$atd_cundt_dir/libcudandt.so" |
  sha256sum --check &&
  atd ros2-build --packages-select atd_localization --cmake-args \
    -DATD_CUNDT_INCLUDE_DIR="$atd_cundt_dir" \
    -DATD_CUNDT_LIBRARY="$atd_cundt_dir/libcudandt.so"
```

### Bag replay

Notebook または Jetson の ATD 環境で、`atd` → `replay` →「NDT 比較」を選ぶ。`atd replay` で再生メニューを直接開ける。直接指定する場合、`BAG` は `metadata.yaml` のあるディレクトリ。FoundationStereo の `PCD` は `dense_pointcloud/pointcloud_map.pcd` または `dense_pointcloud_ranges/<距離>m/pointcloud_map.pcd`、RealSense Depth の `PCD` は `dense_pointcloud_realsense/<距離>m/pointcloud_map.pcd` に保存される。`--initial-pose` には指定区間の最初の有効な Depth に対応する `map` 座標の後輪軸中心 X、Y [m] とヨー角 [rad] を指定する。地図の高さに合わせて必要なら `--initial-z` を指定する。

`--max-depth`（既定 4 m）は D455 画像から照合用点群へ投影する奥行き上限。地図生成時の「Nvblox 統合距離」と独立して指定できる。小さくすると遠方の入力点が照合に入らない。PCD 全体は読み込み、対応する地図の索引を作る。

TUI の「PCD 地図」では各 PCD の Nvblox 統合距離も表示する。「D455 の照合に使う最大奥行き」では 4 m（既定）などの候補を選ぶか、「距離を入力」で任意の値を m 単位で指定する。直接 `--max-depth` を指定すると、その値を使う。

```bash
atd replay ndt BAG PCD --initial-pose X Y YAW --start 0 --duration 20
atd replay ndt BAG PCD --initial-pose X Y YAW --duration 20 --backend pcl-cuda --visualization off
```

既定の `--visualization on` では、PCD 地図（灰）、オドメトリ初期値で置いた Depth 点群（橙）、NDT 照合後に採用した点群（青緑）または棄却した候補点群（赤）を `map` 座標の `PointCloud2` として配信する。画面出力と `rviz2` が使える ATD コンテナでは、同じ ROS domain で専用の RViz が開く。初期姿勢の付近を中心に表示し、Displays でレイヤーを個別に切り替え、Views の `Overhead` で俯瞰表示にできる。画面出力のない環境では、可視化が有効な間は同じホスト内の ROS domain に点群を配信する。

橙・青緑・赤は同じフレームの Depth を異なる姿勢で置いたもの。赤は候補姿勢全体の棄却を表す。有効な候補が得られないフレームには照合後の点群がない。

性能計測や画面なしで実行するときは、TUI と同じ入口に `--visualization off` を渡す。点群メッセージの生成・配信と RViz の起動を省く。C++ ノードの起動パラメータ `visualization` は既定 `false` で、`atd replay ndt` が有効にする。可視化の有無は `summary.json` に残る。

```bash
atd replay ndt --visualization off
```

既定は `--backend both`。CPU 版だけの事前確認には `--backend pcl` を指定する。cuNDT が利用できなければ失敗理由を保存し、`both` は比較未完了で終了する。両方式を別プロセスで順に起動し、同じ記録時刻の Depth に対して、同じ CameraInfo、点群生成、地図、オドメトリ初期値を使う。初期姿勢と記録済みオドメトリから毎フレームの初期値を作る。オドメトリの区間をまたぐ補間と各方式の照合結果のフィードバックは行わない。`--help` で点群距離・間引き・NDT 解像度・採用条件を確認できる。

共通判定では変換の妥当性、オドメトリ予測からの姿勢差、地図上の点との重なり率、および対応面の法線から求めた平面内の幾何拘束を検査する。各方式に同じ判定を適用した結果は `common_gate` に残す。最終採否では PCL と ATD CUDA NDT の収束フラグも確認する。ATD CUDA NDT が初期値で有効な評価を作れない場合は `insufficient_ndt_support` で棄却する。cuNDT の公開 API で取得できない収束フラグは欠測として残す。閾値の初期値はコースに合わせて検証する。

結果は `/data/results/runs/ndt_replay/<run>/` の `summary.json`、各方式の `samples.csv`・`manifest.json` とログに保存する。`--reference-tum` には、Depth と同じ時刻、同じ `map` 座標、同じ後輪軸中心で表した独立参照軌跡を指定できる。参照付きの場合は XY・ヨー角誤差を集計し、両方式が採用した共通フレームでも比較する。参照なしの場合はバックエンド間の差と地図への残差を確認できる。

- 既定の等速再生では記録受信時刻に合わせて進み、一つのフレームの判定を完了してから次を渡す。処理が追いつかない場合の遅れは `replay_age_ms` に現れる。計算負荷で決まる処理能力も調べる場合は、同じ区間を `--rate 100` で再生する。
- `publish_to_result_ms` は、型付き Depth の発行直前から判定完了までの経過。bag の CDR 復元時間、投影、照合、共通採否判定も個別に記録する。点群の配信は判定後に行い、可視化を有効にした等速再生の実効 Hz には描画・配信負荷の影響がありうる。カメラ露光時刻からの実機遅延は別途測る。
- Depth 発行側と購読側を同一プロセスに置き、intra-process 購読者数、メッセージと画素バッファのアドレス一致数を記録する。現段階では Depth の CDR 復元と XYZ への変換はホストで行う。cuNDT では静的地図を初回に転送し、各フレームの間引き済み点群・初期姿勢を送って変換行列を読み戻す。バイト数はアダプターが実行した明示的な転送分を表す。
- ATD CUDA NDT の `solve_ms` は GPU 評価、評価結果の読み戻し、CPU の姿勢更新を含む。CUDA イベントで計測した `download_ms` はその内数。ホストからの点群転送は `upload_ms` に記録し、姿勢はカーネル引数で渡す。

### 地図と照合の設定を比較する

`atd` → `replay` →「NDT 条件比較」で、最大奥行き、NDT のボクセル幅、生成済み PCD のいずれかを選ぶ。比較は同じ bag、オドメトリ、開始姿勢で順番に実行する。通常の「NDT 比較」は引き続き RViz が既定で、条件比較では RViz を起動しない。条件比較のバックエンドは既定で ATD CUDA NDT。PCL や cuNDT で試す場合は `--backend pcl` または `--backend cundt` を指定する。

以下の `RUN` は元の `summary.json` を含む NDT replay の結果ディレクトリ。既存の設定を読み、追加の引数で変更できる。地図の比較は元の PCD を基準にする。別々に作った地図を指定するときは同じ map 原点・向きであることを確認する。

```bash
atd replay ndt --from-run "$RUN" --sweep-max-depth 4 5 6
atd replay ndt --from-run "$RUN" --max-depth 4 --sweep-resolution 0.25 0.35 0.50
atd replay ndt --from-run "$RUN" --max-depth 4 --sweep-maps "$OTHER_PCD"
atd replay ndt --pcd-report "$PCD"
```

`experiment.csv` に、地図の統合距離・PCD 間引き幅（地図のメタデータにある場合）、比較条件、採用率、採用 Hz、採否の内訳、遅延、重なり率と幾何拘束の指標を並べる。採用率の分母は Depth 発行件数。補正なしの最長区間は、最初・最後の Depth 時刻を含む bag 時刻で集計する。各条件の `summary.json` と `samples.csv` も保存する。基準と同じ Depth フレームで再生できたかは `same_frames_as_first` を見る。

Web の地図作成では、保存ステレオから FoundationStereo が奥行きを推定し、Nvblox に統合する。比較用 PCD は同じ地図で「Nvblox 統合距離」を変えて生成する。保存された PCD には、メッシュ頂点を 5 cm の空間格子ごとに最大 1 点残す。実際の点間隔はメッシュ頂点の分布に依存する。

`--pcd-report` は ATD 生成の binary XYZ PCD から最近傍距離の p50/p90 と占有セルのうち 6 点以上ある割合を出す。ホストから読める PCD は ROS や bag の準備なしで確認できる。最近傍は最大 2,048 点を抽出し、各点から 25 cm 以内を PCD 全体で探索する。範囲内で得られない分位値は `null`。6 点は ATD CUDA NDT の地図分布を作るための最低点数で、平面内の移動やヨーを拘束できるかは照合時の幾何指標を確認する。

D455 の再生では照合の上限 4 m を基準に、5 m・6 m で重なりや補正の空白が改善するかを見る。メーカーの推奨動作範囲は 0.6〜6 m。4 m 以下の深度品質仕様は HD 解像度の中央 80% ROI に対する工場条件の値なので、車載設定での精度は既知距離の平面を撮って確認する。車両と照明条件を固定して距離を変え、有効率、奥行きの偏り、平面残差とフレーム間のばらつきを測る。 [RealSense D450 シリーズ](https://www.realsenseai.com/products/450-series/) · [D400 データシート 表4-15](https://www.realsenseai.com/wp-content/uploads/2026/03/RealSense-D400-Series-Datasheet-Mar-2026.pdf#page=85)

### 地図上で NDT が弱い区間を確認する

保存済みの NDT replay 結果から俯瞰図を作る。既定は 0.5 m 格子で、`--map-cell-size` で変更できる。比較 replay の図では、各バックエンドを同じ縮尺と範囲で並べる。

```bash
atd replay ndt --map-report RUN
```

結果ディレクトリの `localization_map.svg` をブラウザで開く。灰色は PCD の XY 投影で、赤から緑は格子内で照合を試みたうちの採用率を示す。格子にカーソルを合わせると採用件数、棄却理由と `geometry_ratio` の中央値を確認できる。同じ情報と有効な幾何指標の欠測数は `localization_cells.csv` にも保存する。塗りのない区間は集計対象の観測がない。

位置は `samples.csv` の `prior_x,prior_y` に保存した照合前オドメトリの後輪軸中心を使う。未照合や位置が得られない行は地図上の棄却率に含めず、件数を図に表示する。更新前の `--odom-tum` を使った結果は、その run に保存された `odom_prior.json` と開始姿勢から位置を復元する。照合前の位置を記録していない旧 bag オドメトリ結果には再生が必要。距離と採用率は各 replay の走行軌跡・設定に基づき、地図全体の絶対位置精度を表すものではない。

### cuVSLAM と EKF odom＋NDT を比較する

地図作成とは別の走行を記録する。比較用の bag には左右 IR と CameraInfo、Depth と CameraInfo、`/tf_static`、`/localization/rpm_imu/odom` が必要。既存の `experiment_full.yaml` を録画設定に使う場合は Depth と RGB を有効にし、記録開始前に校正済み RPM＋ジャイロ EKF の配信を確認する。

まず `atd replay --validate-map MAP_ID --bag BAG_ID` で cuVSLAM の保存地図検証を実行する。`BAG_ID` は記録ルートからの相対パス。表示された検証結果のディレクトリを `VSLAM_RUN` に指定して、同じ bag と保存地図の dense PCD で NDT replay を実行する。

```bash
atd replay ndt "$BAG" "$PCD" --vslam-run "$VSLAM_RUN" \
  --initial-pose "$X" "$Y" "$YAW" --backend cuda --max-iterations 60 --visualization off
```

`--vslam-run` は同じ bag の metadata ハッシュ、保存地図、`map` と `base_link` を検査する。NDT replay の初期位置は通常どおり指定し、計測中の cuVSLAM 姿勢は照合の初期値・補正には使わない。NDT を採用した時点で `map → odom` の XY・ヨーを更新し、以降の照合初期値にも使う。棄却や画像入力欠測の間は直近の補正を保ち、連続した EKF odom が取得できる範囲で姿勢を進める。RPM＋IMU EKF の状態と共分散は変更せず、replay 内で地図座標への変換を更新する。通常の PCL／CUDA の同条件ベンチマークでは既定の固定初期変換を使う。

各バックエンドの `vslam_vs_ekf_ndt.csv` に Depth の観測時刻ごとの両姿勢、採否、最後の NDT 補正時刻、XY・ヨー角差を残す。cuVSLAM は同じ追跡区間内でのみ時刻補間する。`summary.json` では対応数、位置・ヨー角差の分布、NDT 補正時と EKF odom で進んだ時の差を確認できる。独立した `--reference-tum` がある場合は、両方式がそろう同じ時刻でそれぞれの誤差も集計する。

### オドメトリを収録していない bag を再利用する

Depth・CameraInfo・`/tf_static` の入った既存 bag は、同じ bag から作った連続軌跡を `--odom-tum` で指定すると再生できる。軌跡は Depth と同じ ROS 時刻で、後輪軸中心 `base_link` の `odom` 座標の姿勢を表す TUM 形式を使う。地図生成や校正用 VO で同じ bag の `nvidia/poses/odom_poses.tum` が保存済みなら、生成元の `mapping.json` で bag と `source.odom_poses.frame` を確認して再利用する。CPU と GPU は同じ軌跡を補間する。TUM は各フレームの照合初期値で、絶対精度評価には別の独立した `--reference-tum` を用意する。

保存済みの軌跡がない場合は、Notebook の ROS/CUDA コンテナで既存の `generate_vo` を使う。初回に `atd ros2-build --packages-up-to atd_vehicle_calibration` で導入する。以下の `bag` は既存 bag の絶対パス、`pcd` は生成済み PCD の絶対パスとする。`camera_config` は既存地図の `camera_topics.json` を使い、今回の bag と左右 IR のトピック・光学フレームが同じことを確認する。

```bash
vo_output="$(mktemp -d /data/results/runs/ndt-vo.XXXXXXXX)"
ros2 run atd_vehicle_calibration generate_vo \
  --bag "$bag" --output "$vo_output" --camera-config "$camera_config" --base-frame base_link &&
  atd replay ndt "$bag" "$pcd" --backend pcl --odom-tum "$vo_output/poses/odom_poses.tum" --duration 20
```
