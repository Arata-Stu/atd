# D455 の Gyro Z 地図作成・自己位置推定と 3DoF・6DoF VO 比較

## Notebook での VO 比較

Linux x86_64 の Notebook と NVIDIA GPU を使うオフライン評価。左右の IR 画像で得た車体の姿勢と移動を、画像のみの `visual` と、ジャイロを角度のソフト拘束に加える `gyro` で比較する。このコマンドでは SLAM、ループ閉じ込み、RPM、車輪速、EKF、加速度積分は使わない。

## Web の地図作成

[地図とライン → rosbag から地図を作成](../apps/web/README.md#map) では、初期選択の「6DoF ＋ Gyro Z」で SLAM と保存地図生成も実行する。上の CLI 比較とは別の処理。ATD がソースからビルドした cuVSLAM を使用する。

1. 標準 D455 の角速度を静的 TF で `base_link` に変換する。冒頭の静止を確認した 1 秒の平均か [保存した校正値](camera_calibration.md#ジャイロ校正) を車体 Z 軸の角速度から引く。加速度・角速度 X/Y の拘束は使わない。標本のある `gyro/sample` を優先し、なければ `imu` の角速度を使う。
2. 校正入力の検査後に、ステレオ画像の VO と SLAM を一度実行する。6DoF PnP に Z 回転の拘束（σ = 0.0001 rad）を加え、30 ms を超える標本の空きなどで積分できない画像区間は画像だけで追跡する。適用区間数を記録する。全区間で適用できない場合、または追跡喪失がある場合は新しい地図を公開しない。
3. VO に対する cuVSLAM の地面拘束と、SLAM の平面拘束は別に処理する。SLAM は 6DoF の状態を入力とし、同期モードかつ保持数の上限なしで実行する。保存した左右キーフレームに最終軌跡を対応付けて `map_frames/rectified/` に保存する。編集用特徴点を `cuvslam_map/data.mdb` から直接抽出する場合に、VGL 準備や 2 回目の VSLAM は不要。
4. 地図の `source.mapping_options.gyro` に補正値、校正元、標本数、ASIC 温度、適用区間数、画像対数等を記録する。API の `POST /api/maps/build` では `gyro_z` に `{"stationary_start":true}` または `{"calibration_id":"保存済みの候補ID"}` を指定する。省略時は従来の画像のみ。直接抽出は `extract_landmarks: true` で選択する。

| 地図の `nvidia/` 以下 | 内容 |
|---|---|
| `poses/odom_poses.tum`、`gyro_raw.csv` | 地面拘束前の連続 6DoF VO。Z 方向のドリフトを含む |
| `poses/ground_poses.tum`、`gyro.csv` | 地面拘束後の連続 VO |
| `gyro_slam.csv` | 走行中の各時点で得た SLAM 姿勢 |
| `poses/keyframe_pose_optimized.tum`、`gyro_final.csv` | 終了後に取得した最適化済み SLAM 軌跡。全画像対の時刻を保持 |
| `gyro_loops.csv` | キーフレーム、ループ適用と診断値 |

### マッピング時に旋回角・移動距離でキーフレームを追加する

Notebook の `planar_vo_bag --slam planar` では、`--mapping-kf-yaw-deg 5` を追加すると、直近のキーフレームから左右いずれかに 5° 以上旋回したときにもキーフレームを選ぶ。指定範囲は 0〜180°。引数を省くと環境変数 `ATD_MAPPING_KF_YAW_DEG` を使い、未設定または 0 なら従来の自動選択だけを使う。自己位置推定側の選択条件は変わらない。

直前の VO 方位（地面拘束ありなら拘束後）に最新の画像間の Gyro Z 積分値を加えて判定する。ジャイロが使えない区間は直前の VO 方位を使う。通常の自動選択も含め、採用のたびに基準を更新する。閾値は最適化後の地図での最大角度差を保証しない。ログの `yaw_requests` は角度条件による要求回数で、自動選択と重なる場合がある。実際のキーフレーム総数は `slam_keyframes` で確認する。

移動距離にも条件を付ける場合は、同じコマンドに `--mapping-kf-distance-m 0.5` を指定する。引数を省くと環境変数 `ATD_MAPPING_KF_DISTANCE_M` を使用する。単位は m、有限の非負値で、0 または未設定なら無効。既存の自動判定、角度、距離のいずれかで選択する。いずれの採用でも角度と位置の基準を更新するので、基準地図と同じキーフレームがすべて残る保証はない。

距離は直近の実キーフレームからの車体の XY 直線距離。画像選択時に現フレームの VO はまだないため、直近 2 時刻の位置（地面拘束ありなら拘束後）から等速で現時刻まで予測する。欠測時の外挿は直前の時間間隔の 2 倍まで。予測距離が設定値以上になったフレームを選ぶため、画像の離散化、速度変化、SLAM 最適化などで確定後の間隔は設定値を超えることがある。`distance_requests` は距離条件による要求数、`both_requests` は角度条件も同時に成立した内数。いずれも Notebook の地図作成用で、保存地図を使う走行時の選択条件には影響しない。

## 保存地図での自己位置推定

ATD Studio の自己位置検証、Notebook の `atd replay --validate-map`、Jetson の `localization` と地図を使う `autonomous` は、既定で **6DoF ＋ Gyro Z** を使う。地図作成と同じ 6DoF PnP に車体 Z 軸の角度差を加え、連続 VO には cuVSLAM の GroundConstraint を、地図補正には既定で平面拘束付き SLAM を使う。加速度は積分しない。地図なしの `vslam`、比較用の通常再生、Gazebo の既存の VO / VIO は従来どおり。

### 初回のイメージ更新

既存の環境を移行するときは Notebook と Jetson の各ホストで一度、開発コンテナを終了してから次を実行する。

```bash
atd dev --build
```

以後は通常の `atd dev` を使う。起動・再接続・同じイメージからのコンテナ再作成・走行開始時の cuVSLAM ビルドは不要。通常の ROS パッケージの更新は `atd build --packages-up-to atd_bringup`、Notebook の Web の更新は `atd-web build` を使う。VGL の TensorRT engine はモデルと対象機に応じて別途準備する。

- Docker のビルド時に必要なソースを取得し、Notebook は RTX 4060 用の SM 89、Jetson は Orin Nano 用の SM 87 を指定する。GPU が見えないビルド環境でも CUDA をコンパイルできる。Jetson は並列数 2 で自己位置推定用のコンポーネントを作り、Notebook では地図作成と特徴点抽出のツールも用意する。
- 実行ファイルはイメージ内の `/opt/atd/planar_vo` に置く。ホストのビルドキャッシュを転送する必要はない。起動するコンポーネントだけに検索パスを追加する。従来の画像のみの推定器は `--tracking visual` で選ぶ。
- cuVSLAM のパッチ、推定器の C++、ビルド定義や依存の更新時にはイメージを更新する。Web UI や通常の ROS launch だけを編集しても cuVSLAM の再コンパイルは発生しない。イメージや Docker のビルドキャッシュを削除するとビルドが必要になる場合がある。
- RS の左右 CameraInfo は両方とも `camera_infra1_optical_frame` でよい。右 P 行列に負の Tx を持ち、基線長は `-Tx/fx`。左右の画像フレームと静的 TF から外部パラメータを設定し、基線長との一致を確認する。トピックや frame_id の書き換えは不要。

### 走行時

1. ジャイロの受信開始から 1 秒間静止する。bag の場合は記録冒頭の静止が必要。100 標本以上、間隔 30 ms 以下、角速度の大きさ 0.050 rad/s 以下、各軸の標本標準偏差 0.010 rad/s 以下を確認し、車体 Z 軸の平均を引く。一定速での直進などは角速度だけでは識別できない。動き始めた記録では同じ機器・近い温度の静止校正値を `--gyro-bias-rad-s` に指定する。地図作成時の値を別走行に引き継がない。
2. 実車ではその起動に限って D455 の `enable_gyro:=true unite_imu_method:=0` を使う。bag では `gyro/sample` を優先し、なければ `imu` の角速度を使う。ジャイロが届かない間は新しい姿勢を発行しない。積分できない短い区間はジャイロ拘束を省き、時刻の逆転、1 秒を超える途絶後の再開、校正や静的 TF の変更では再起動を求める。
3. 連続 VO は `odom → base_link`。既定では VGL の候補を撮影時刻から現在まで VO で移し、cuVSLAM が保存地図への照合に成功した後で `map → odom` を発行する。保存グラフを読み込むため、上限を保存キーフレーム数 ＋ 300 にする。旧地図では保存フレームのメタデータから数を求め、件数不明なら 300 とする。補正元が `vgl` のときは VGL が `map → odom` を担当する。
4. Web の検証結果には車体 Z バイアスと Gyro Z 適用区間数、`report.json` にはさらに入力トピックと画像対数が残る。追跡時間率は有効姿勢が得られた時間の割合で、位置精度の指標には正解軌跡など別の基準が必要。

### cuVSLAM の最適化結果を反映する条件

保存地図での自己位置推定で、姿勢グラフ最適化（PGO）後のキーフレームを出力側の保持姿勢に反映する条件を選べる。Gyro Z と cuVSLAM の組み合わせで使う。変更後のイメージを一度ビルドすれば、条件の切り替えに再ビルドは不要。

保存地図を使う Gyro Z ＋ cuVSLAM の既定設定では、初期位置合わせ後、走行用のキーフレームを追加する前に読み込んだキーフレームの 6 自由度の姿勢を固定する。平面拘束による移動やノード削減による保存キーフレームの統合も防ぐ。走行中に追加する姿勢は最適化し、特徴点の観測関係は更新する。保存ファイルの形式、地図作成時のループ閉じ込み、VO の処理は変わらない。

Jetson の [追跡方式の選択](bringup.md#jetson-の追跡方式を選ぶ) で、比較用に保存姿勢の固定や地面拘束を外せる。

地面拘束付き最適化では、疎行列が縮小したときに余分な確保領域を解放して再配置の負荷を抑える。固定と高速化は Notebook・Jetson のイメージビルドに含まれる。更新時は各ホストで一度 `atd dev --build` を実行する。保存地図を使った検証で `fixed_map_poses` の診断がない旧コンポーネントを検出した場合は停止する。

| `--slam-correction` | 反映条件 |
|---|---|
| `legacy` | 従来の 4×4 姿勢行列の相対比較 `isApprox(0.01f)` で一致しないとき |
| `A` | 毎回 |
| `B` | 1 cm 以上、または 0.1° 以上 |
| `C`（既定） | 2 cm 以上、または 0.2° 以上 |
| `D` | 5 cm 以上、または 0.5° 以上 |

B〜D は同じキーフレームの保持姿勢と最適化後の姿勢で、3 次元の並進距離と最短回転角を比較する。高さをゼロにする前の値を使うため、ピッチやロールの差だけでも反映される。両方がしきい値未満なら保持姿勢を引き続き使う。しきい値は補正開始の条件で、1 回の補正量には上限を設けていない。VO、初期位置合わせ、ループ照合と最適化は共通で、平滑化も加えない。

```bash
atd replay --validate-map 7f-gyro-z --bag "$BAG" --rate 1
```

`BAG` には `/data/record/rosbags` から見た対象 bag の相対パスを指定する。省略して対話的に選ぶときは `--bag "$BAG"` ごと外す。上の例では `C` を使う。検証結果の `report.json` には反映条件が `slam_correction`、保存姿勢の固定が `fixed_map_poses` として残る。Jetson の地図走行、Web からの地図検証、`localization.launch.py` の直接起動でも既定は `C`。従来条件との比較には `atd bringup` または `atd replay` で `--slam-correction legacy`、ROS 2 の直接起動で `slam_correction:=legacy` を指定する。`--tracking visual` または `--map-correction-source vgl` と組み合わせる場合は指定できない。

## Notebook で VO 比較を実行する

Notebook の開発コンテナで同梱の推定器を使用する。

```bash
cd /workspaces/atd
scripts/atd replay planar-vo --bag 12-16/7f-mapping
scripts/atd replay planar-vo --bag 12-16/7f-high-speed
```

ホストの `atd replay planar-vo` からも稼働中の開発コンテナを使える。対話端末で `--bag` を省くと bag を選択できる。絶対パスはコンテナ内でのパス。相対パスは `/data/record/rosbags` 基準で、直下または子ディレクトリの一つに `metadata.yaml` が必要。

```bash
# 今回の 7F 2 記録で試した候補。別の記録では先に静止バイアスを確認する。
for bag in 7f-mapping 7f-high-speed; do
    common=(--bag "12-16/$bag" --bias-rad-s=-0.00377809 --gyro-sigma-rad 0.0001)
    scripts/atd replay planar-vo "${common[@]}" --dof 3
    scripts/atd replay planar-vo "${common[@]}" --dof 6
    scripts/atd replay planar-vo "${common[@]}" --dof 6 --mode gyro --gyro-axes xyz \
        --bias-x-rad-s=-0.001032371 --bias-y-rad-s=0.001642299
done
```

| 引数 | 既定値 | 意味 |
|---|---|---|
| `--dof` | 3 | 3 で平面、6 で高さ・ロール・ピッチも推定 |
| `--ground-constraint` | 無効 | 6DoF の出力に cuVSLAM 標準の GroundConstraint を適用し、適用前と適用後を両方保存 |
| `--gyro-axes` | z | z は車体 Z 軸。xyz は 6DoF の 3 軸角速度拘束 |
| `--bias-x-rad-s`、`--bias-y-rad-s` | 0 | xyz で車体 x、y の角速度から引く定数。単位 rad/s |
| `--mode` | `both` | 同一 bag を順に処理。`visual` または `gyro` で単独実行 |
| `--bias-rad-s` | 0 | 車体 z 軸の角速度から引く定数。単位 rad/s |
| `--gyro-sigma-rad` | 0.01 | 1 画像区間の角度の標準偏差。小さくすると拘束が強くなる |
| `--max-gap-s` | 0.03 | 積分に使う隣接ジャイロ標本の最大間隔 |
| `--reference-tum` | なし | 画像と同じ時計で記録した独立の world_from_base_link 軌跡。TUM の時刻は秒 |
| `--reference-max-gap` | 0.2 | 参照軌跡の補間を許す最大間隔。単位 s |
| `--output` | 自動採番 | 新規の出力ディレクトリ。既存結果には上書きしない |

この 5 条件では両記録で同じバイアスを使用。先頭の左 IR 画像から 1 秒間の各軸平均を 2 記録で平均した。角度の標準偏差は比較用の設定で、センサーの保証値ではない。別の温度・個体では [カメラ校正のジャイロ画面](camera_calibration.md) から静止時のバイアスを取得できる。

## cuVSLAM の地面拘束を使う

`--dof 6 --ground-constraint` では、元の 6DoF のフレーム間の運動を `cuvslam::GroundConstraint` で地面上に積算する。画像のみ、Z 軸ジャイロ、3 軸ジャイロのどれにも適用できる。

```bash
for bag in 7f-mapping 7f-high-speed; do
    common=(--bag "12-16/$bag" --dof 6 --ground-constraint
            --bias-rad-s=-0.00377809 --gyro-sigma-rad 0.0001)
    scripts/atd replay planar-vo "${common[@]}"
    scripts/atd replay planar-vo "${common[@]}" --mode gyro --gyro-axes xyz \
        --bias-x-rad-s=-0.001032371 --bias-y-rad-s=0.001642299
done
```

* 地面は初期車体座標の XY 平面とする。各時刻の 6DoF 出力から前フレームに対する変換を求め、直前の平面姿勢に適用して高さ・ロール・ピッチを除く。絶対姿勢を各時刻で個別に平面へ投影した場合とは XY や yaw も変わり得る。
* [軸変換](../ros2_ws/src/atd_localization/planar_vo/ground_constraint.hpp) では、車体基準の前・左・上を OpenCV の右・下・前に合わせる。並進は `(-y, -z, x)`、回転は同じ基底変換の共役。追跡喪失後は初期化し直し、欠測をまたいで積分しない。
* 地面拘束の結果は PnP や SBA に戻さない。深度による床の検出・姿勢の再推定も行わない。3DoF では最初から PnP と SBA の姿勢更新を平面に制限する。既存の ROS パイプラインの SLAM 用地面拘束はこの評価とは別に設定される。
* 拘束前は `visual_raw.csv` と `gyro_raw.csv`、適用後は `visual.csv` と `gyro.csv`。`summary.json` の `raw_modes` と `modes` を比較する。入力時刻、状態、ジャイロ使用と Track 時間が一致することを検査する。点群作成には適用後の姿勢を使用する。高さ・ロール・ピッチのゼロはモデルの仮定。

## 入力と推定

* [入力処理](../ros2_ws/src/atd_localization/planar_vo/bag_input.cpp) は rosbag2_cpp のフィルタで `/camera/camera/infra{1,2}/image_rect_raw`、左右の `camera_info`、`/tf_static` を読む。ジャイロ使用時は `/camera/camera/gyro/sample`、そのトピックがない場合は `/camera/camera/imu` の角速度を読む。DDS 再生は不要。
* 左右の画像は共通の内部パラメータで平行化済みの mono8 に限定する。各画像は一度だけ使い、時刻差は厳密に 1 ms 未満、推定時刻は左画像の header stamp。光学フレームは画像から取得し、P 行列の基線長と TF の一致を検査する。車体 TF が欠けている場合は停止する。
* rig は後輪軸中央の `base_link`。x 前、y 左、z 上。角速度を static TF で車体座標に変換し、バイアスを引いてから画像間を台形積分する。端点は線形補間し、外挿しない。初期化・直前の喪失・標本欠測時はジャイロ項を加えない。全区間で一度も拘束を使えなければ評価を未完了として報告する。
* cuVSLAM の Multicamera で GPU 特徴追跡・ステレオ照合を使う。3DoF の [PnP](../ros2_ws/src/atd_localization/planar_vo/planar_solver.hpp) は `base_from_world` に左から平面変換を掛ける。更新変数は車体座標の `[ωz, vx, vy]` で、2×3 ヤコビアン、Huber 損失、勾配、3×3 正規行列を [CUDA](../ros2_ws/src/atd_localization/planar_vo/planar_normal.cu) でブロック単位に集計する。CPU で部分和の結合・ジャイロ項の追加・3×3 の LM 求解と採否判定を行う。
* 逆変換の yaw を φ とすると、角度残差は `wrap(φ_k − φ_{k−1} + Δθ_gyro)`。画像の損失の総和に `r²/(2σ²)` を一度加え、コスト・勾配・正規行列を同じ有効観測数で割る。候補姿勢にも同じコストを適用。既存 API の情報行列は随伴変換で右摂動に戻し、固定軸には正の対角要素を置く。これは API 互換用で、センサー融合に使える校正済み共分散は保証しない。
* [バンドル調整](../ros2_ws/src/atd_localization/planar_vo/sba.patch) は OriginalGPU、`async_sba=false`。3DoF の場合は Schur 消去後の車体姿勢についてロール・ピッチ・z の更新を固定し、ランドマークは 3 次元で解く。GPU の LM 判定用の和を固定順で計算する。ジャイロ項の適用先は毎フレームの PnP。3DoF では出力の高さと傾きを監視し、平面からの逸脱をエラーにする。
* 6DoF は cuVSLAM の既存の CPU 版 6 変数 PnP と、固定軸なしの OriginalGPU SBA を使用。画像のみでは元の静止時の早期終了処理も有効。SBA の計算順固定と初回情報行列の特異性回避は両方式で共通。配布版とのビット一致は前提にしない。PnP の実装、精度、更新方法も異なるため、方式間の差に自由度以外の影響も含まれる。
* 6DoF の [ジャイロ項](../ros2_ws/src/atd_localization/planar_vo/gyro_prior.hpp) は、前回からの逆向き相対回転を D とし、Z 軸のみでは D の車体 Z 軸まわりのねじれ角とジャイロ積分値の和を使う。xyz では各軸の短時間積分を回転ベクトル Δ と近似し、`Log(Exp(Δ) D)` を残差とする。右摂動のヤコビアンを使用。角度分散は全軸共通。毎フレームの PnP にだけ拘束を加えるため、重力による鉛直方向の復元やバイアスの逐次推定は行わない。

## 出力の読み方

`/data/results/runs/planar_vo/<実行ID>/` にモード別の CSV とログ、`summary.json` を保存する。画像・IMU の記録、地図は読み取りのみ。

```text
stamp_ns,status,x,y,yaw,track_ms,gyro_delta_rad,gyro_used
```

* 6DoF では末尾に `z,qx,qy,qz,qw` を追記する。車体から初期座標系への変換。ジャイロの CSV 列 `gyro_delta_rad` は xyz でも Z 軸の値。使用軸、バイアスと自由度は `summary.json` に記録する。XY 経路長・yaw に加えて 3 次元経路長、開始姿勢からの高さ・ロール・ピッチの変化を集計する。
* `ok` の位置は m、角度は rad。`initializing` と `lost` に位置は出力しない。後者をまたぐ相対変位は集計しない。`gyro_used=1` は有効な事前分布を含む PnP で推定に成功したフレーム。画像が途切れた時間や観測できなかった区間の位置精度は評価しない。
* `track_ms` は画像対ごとの Track 呼び出し時間。実効 Hz はプロセスの起動、bag 読み込み、CSV 保存を含む。ディスクキャッシュ、GPU の電源状態にも依存する。経路長は隣接する推定位置の距離の和で、微小な揺れも加算される。
* 始終点距離・方位差には実際の開始と停止のずれが含まれる。方式間の差も正解との誤差とは区別する。独立 TUM がある場合に限り、対応が連続する区間の先頭姿勢を合わせ、縮尺を固定して XY・yaw RMSE、隣接 RPE、参照距離に対する区間終端のずれを計算する。

## 保存した姿勢で D455 点群を作る

深度が記録された bag と完了済みの VO 実行 ID を使う。以下の例は同じ bag から作成済みの地図 `7f-12-16` と比較する場合。実行 ID は手元の結果に合わせる。開発コンテナ内で実行する。

```bash
scripts/atd replay planar-vo pointcloud \
    --run 2026-12-17_00-08-40_8322deb5 --keyframes-from 7f-12-16
```

* `--keyframes-from` は既存地図の左 IR 画像の時刻だけを使う。bag の metadata の SHA-256 と、ns 単位の画像ファイル名・µs 単位の時刻の整合を検査する。省略すると VO に成功した全時刻を対象にする。保存地図も既存の姿勢も不要だが、処理時間と一時ディスク使用量は増える。
* [点群生成処理](../apps/web/processing/atd_processing/planar_vo_map.py) は追跡喪失や再初期化を含む実行、方式間で成功時刻の違う実行を拒否する。記録された D455 Depth と VO の header stamp が ns 単位で一致する画像だけを選び、全方式を同じ入力で処理する。深度が全画素無効の画像を除き、欠測時の補間は行わない。
* `map_from_depth = map_from_base_link @ base_link_from_depth_optical` で各画像の姿勢を求める。Depth の P 行列と静的 TF は bag の記録値を使う。左右 IR の光学校正候補は未適用。Nvblox による統合距離は `--distance-m` で指定できる（既定 4 m）。3DoF・6DoF ともに姿勢をそのまま使い、Nvblox の `fuse_cusfm` で初回統合のみを行う。床面補正前のメッシュから 5 cm ボクセルごとに頂点を選び、色なし XYZ PCD（m）を出力する。
* `/data/results/runs/planar_vo_maps/<実行ID>/` または `--output` で指定した新規ディレクトリに保存する。`summary.json` に入力のハッシュ・件数・時刻、各方式の下に `pointcloud_map.pcd`、統合時の車体姿勢 `base_link.tum`、光学フレーム姿勢 `frames_meta.json`、`metadata.json`、`nvblox.log` を出力する。中間画像とメッシュは一時ファイル。既存地図の登録・更新、ループ閉じ込み、VGL の生成は行わない。
* 廊下は高さ 0.2〜1.2 m の断面を真上から見ると比較しやすい。床より低い外れ点も PCD に残る。壁が一枚に見えても統合過程で一方の観測が薄れることがあるため、始終の各観測を別に投影して横ずれを測る。地図の絶対精度には別途、独立した測量値や参照軌跡が必要。

## ビルドとテスト

[cuVSLAM 18.0.0 の固定版](https://github.com/nvidia-isaac/cuVSLAM/tree/a3896cc6b0dd4daf713320c81e58944254d87358) を SHA-256 照合後に Docker のビルドキャッシュへ展開する。変更は [VO パッチ](../ros2_ws/src/atd_localization/planar_vo/vo.patch)、SBA パッチと追加ソースで管理する。[NVIDIA Community License](../ros2_ws/src/atd_localization/planar_vo/LICENSE.cuVSLAM) を参照。cuNLS と TensorRT は無効、ATD の cuVSLAM は静的リンク。SBA の変更はこの専用ビルド全体に適用される。

以下は推定器自体を開発するときの追加テスト。Notebook の開発コンテナ内でローカル版を作り、必要なコマンドに限って `ATD_PLANAR_VO_DIR` で実行先を切り替える。通常の起動操作には含まれない。

```bash
cd /workspaces/atd
scripts/tools/build_planar_vo.sh
export ATD_PLANAR_VO_DIR="$PWD/.cache/planar_vo/build"
ctest --test-dir .cache/planar_vo/build -R '^(sba|ground_constraint|gyro_prior|planar_pnp|planar_alignment)_test$' --output-on-failure
.cache/planar_vo/build/bin/planar_pnp_test --benchmark
PYTHONPATH=ros2_ws/src/atd_localization:ros2_ws/src/atd_mapping \
  python3 -m unittest discover -s ros2_ws/src/atd_localization/test -p test_planar_vo.py
```

合成 540 観測のベンチマークは、観測配列から始めて CUDA の転送・起動・同期と CPU の LM 反復を含めた平均時間を示す。実 bag のパイプライン全体の高速化率とは区別する。
