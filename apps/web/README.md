# ATD 共通 Web アプリ

Notebook の Chrome から使う React + TypeScript / Vite と FastAPI のローカルアプリ。地図・転送・車両校正・ライブ・コントローラ・車両設定を扱う。Jetson では観測・設定用の ROS bridge と入力ノードを実行する。

「セットアップ」では、Jetson の車両 TF・前進 FF 表・出力校正と、Notebook の接続設定・bag・地図の準備状況を確認できる。各欄の「再確認」で状態を読み直す。[判定内容と操作](../../docs/setup/README.md#進捗と次の作業)

## 起動

オンラインで Notebook の Docker を起動し、初回はコンテナ内で Web UI を準備する。

```bash
# Notebook ホストから初回のイメージをビルドして入室
./scripts/dev.sh --build
# ここから Notebook の Docker 内
atd-web prepare
# bag 解析・地図作成に使う自作 ROS package は初回・更新時にビルド
atd-build --packages-up-to atd_control atd_vehicle_calibration atd_web_bridge
```

`atd-web prepare` は Web API と Raceline 用の Python 依存を同期し、画面をビルドする。Python 環境は選択した workspace の `.atd-python/`、フロントエンドの `node_modules` と `dist` は `.atd-web/frontend/` に残る。以前の自動インストール版から更新した場合も、このコマンドを一度実行する。その後は Web・Raceline の依存やフロントエンドを更新したときに、現地へ行く前に同じ workspace で再実行する。

現地では Notebook の Docker 内で次を実行し、Notebook ホストの Chrome で [Web UI](http://127.0.0.1:8766) を開く。

```bash
atd-web
```

通常起動は準備済みの環境・画面を使い、依存の取得やビルドを行わない。インターネット接続は不要。実車のライブ監視とデータ転送には Notebook と Jetson の間の接続が必要になる。

Gazebo の閉ループ走行は Notebook だけでライブ観測できる。`atd gazebo closed-loop --web` をホストで起動し、「ライブ」の観測先を「Gazebo（Notebook）」に切り替える。Notebook API は同じマシンの `127.0.0.1:8791` に接続する。走行中の速度・操舵・スロットルをグラフで確認できる。「車両を一時停止」してから「走行設定」で調整し、「走行を再開」で同じ試行を続けられる。[耐久走行の手順](../../docs/gazebo_circuits.md#耐久走行を-web-ui-で観測調整する)

```bash
# Notebook の Docker 内
atd-web check                     # Web / Raceline 環境と、地図作成・自己位置検証・車両校正用の ROS package を確認
atd-web build                     # frontend を明示的に再build
atd-web dev                       # 開発用 UI: http://127.0.0.1:5173
atd-web --port 8769                # 通常 UI / API の port を変更
atd-web --dry-run                 # 起動予定を表示
```

Notebook ホストから準備する場合は、コンテナを起動してから `./scripts/setup.sh --action web` または `./scripts/webui.sh prepare` を実行する。ホストからの通常起動は `./scripts/webui.sh` を使う。いずれも同じコンテナ内の `atd-web` に委譲する。

コンテナ・センサ・車両・記録はこの入口では自動起動しない。API は loopback 待受。通常利用はビルド済み frontend と API を同じ origin で配信する。

初回は上記の ROS build で Notebook の workspace に `atd_control`（`atd_planning`・`atd_localization`・`atd_mapping` を含む）、`atd_vehicle_calibration`、手動走行 bag の読取に使う `atd_web_bridge` を準備する。`atd-web check` は ROS と workspace の setup を読み込んで package の導入状態を確認する。環境や package が未準備なら `FAIL` と表示する。

## 保存済み bag の診断

「ライブ → 通信・性能」で Jetson の通信経路・遅延・処理時間、保存した集計を確認できる。Jetson で `atd bringup manual monitoring:=light` などを起動する。保存記録は bringup 終了後も SSH で参照できる。[準備と使い方](../../docs/communication_monitor.md)

「rosbag解析」で bag を選び、「Jetson 負荷解析」の「bag 全体を解析」を押すと、記録済みの `/system/jetson/diagnostics` から RAM 使用率・RAM キャッシュ・Swap 使用量・CPU/GPU 使用率を表示する。時間軸は bag に記録された時刻を使い、bag 先頭を 0 とする。長時間の bag でも時間枠ごとの最大・最小を残し、診断が 2.5 秒を超えて途切れた箇所や指標の欠測を線でつながない。スライダーまたはグラフのクリックで共通時刻を選べる。実行には Notebook のコンテナで `atd-build --packages-up-to atd_web_bridge` と `atd-web prepare` が必要。

「rosbag解析」で Notebook に保存した bag を選び、「ステレオ欠落診断」で録画時の IR fps を指定する。左右の D455 IR 画像の `header.stamp` から推定欠落数、ギャップの位置、時刻の重複・逆行、左右ペアの不一致を表示する。推定は画像の時刻差に基づく。更新後は Notebook のコンテナで `atd-build --packages-up-to atd_web_bridge` と `atd-web prepare` を実行する。

## 履歴・地図・解析結果の整理

「ジョブとログ」で、終了したジョブの所要時間を確認できる。対象を選び「工程別の所要時間」を開くと、車両校正や地図作成などで記録した内訳を確認できる。「履歴を整理」でも、直近一覧から外れたジョブの所要時間と内訳を確認できる。旧ジョブは、実行の開始・終了時刻が保存されていればその差を表示する。

| 画面 | 操作 |
| --- | --- |
| ジョブ → 履歴を整理 | 終了したジョブを複数選択するか、開始日時の範囲または全件を選ぶ。日時はブラウザーの現地時刻で、日付だけでも指定できる。表示された対象と件数を確認して、履歴とログを削除する。 |
| 地図とライン | 「地図を削除」を開き、「地図全体を削除」または「HDMap 編集内容を削除」を直接押す。地図全体には Notebook 上の cuVSLAM・VGL・点群・HDMap・走行ラインが含まれる。HDMap 編集内容を削除した場合は、同じ地図と背景点群で編集をやり直せる。HDMap だけの複製は独立した編集用地図になる。 |
| 走行評価 | Gazebo 閉ループ、2D シミュレーターのコース別評価、VSLAM 軌跡誤差、自己位置検証の保存履歴にある「結果をまとめて削除」から、個別のチェックまたは全選択で対象を指定する。件数を確認して削除する。Gazebo 閉ループはホストの終了記録がある試行が対象となる。自己位置検証では、前方軌道や速度比較の計算結果だけを削除することもできる。 |
| 車両校正 | 保存履歴から実行結果を選んで削除する。 |
| 手動走行の記録 | 選んだ bag から抽出した操作・PWM・IMU の時系列を削除する。必要になれば元の bag から再度読み出せる。 |

ジョブ履歴と成果物は別々に管理する。これらの削除は Notebook に保存した対象へ適用され、元の rosbag や Jetson に転送済みの地図は引き続き使用できる。

新しい前方軌道・速度比較の SQLite は自己位置検証の実行フォルダー内に保存される。旧版の共有フォルダーにあるものは、ジョブ履歴から対象の走行を確認できた分を一緒に削除する。先にその履歴を消した場合、所属を特定できない旧版の内部インデックスが残ることがある。

## Gazebo 閉ループの走行結果

「走行評価」から Gazebo 閉ループ、2D シミュレーター、VSLAM 軌跡誤差、自己位置検証を選べる。Gazebo で接触した走行を見返すには、[Gazebo 閉ループ](http://127.0.0.1:8766/#closed-loop)でコース・地図・ラインを確認して走行結果を選ぶ。コース図とグラフは共通のシミュレーション時刻を使う。記録済みの結果は Gazebo や ROS を再起動せずに閲覧できる。[指標と走行ログ](../../docs/gazebo_circuits.md#走行後に接触直前を確認する)

## 2D 走行シミュレーター

Notebook で[シミュレーター](http://127.0.0.1:8766/#simulation)を開き、同じコースを固定先読みと速度連動先読みで走らせる。軌跡、横ずれ、目標・模擬速度、操舵と、仮定した遅延による違いを確認できる。[モデルと比較手順](../../docs/simulation.md)

「コース別評価」と「走行比較」では、同梱のお台場（1/5）と「地図とライン」で保存した閉路の HDMap を選べる。お台場サンプルは Centerline と Raceline を生成済みで、初回から評価できる。編集する場合は「地図とライン」→「HDMapを作成」で作成元にお台場を選び、新しい地図 ID にコピーする。選択したラインを持つ全地図をまとめて評価するか、1つの地図を選べる。保存した評価結果はコース・試行ごとに閲覧できる。[操作と指標](../../docs/simulation.md)

## 自己位置検証

「姿勢推定」の初期選択は地図作成と同じ **6DoF ＋ Gyro Z**。検証用 bag の冒頭 1 秒が静止していたことを確認するか、校正した車体 Z 軸のバイアスを rad/s で指定する。結果には実際の補正値と適用区間数が表示される。「6DoF 画像のみ」で従来の方式も比較できる。[各機器のビルドと校正](../../docs/planar_vo.md#保存地図での自己位置推定)

「再生設定」で `map → odom` の地図補正元を選ぶ。既定の cuVSLAM は初期位置候補を cuVGL から受け取り、保存地図で追跡する。cuVGL を選ぶと cuVSLAM は局所 VO を担当し、cuVGL が照合した地図姿勢で補正する。照合頻度の既定は 1 Hz。0 Hz では初回成功後、次の手動トリガーまで照合を待つ。

「地図補正を止めた間の EKF のずれを測る」を選び、ステレオ観測開始からの時刻と比較時間を指定できる。区間の開始時に地図姿勢で位置・ヨー角をそろえ、その後の RPM＋IMU EKF の推定を同時刻の地図姿勢と比較する。結果画面に終端と区間最大の差を表示する。[RViz での比較手順](../../ros2_ws/src/atd_localization/README.md#ekf-の地図補正を一時停止した場合のずれを測る)

Notebook の [自己位置検証](http://127.0.0.1:8766/#localization) を開き、cuVSLAM・VGL 準備済みの地図と、地図作成に使った走行とは別の bag を選んで検証を開始する。前方軌道を試したい Raceline・Centerline・Customline は、検証前に地図画面で生成・保存しておく。同じ名前の bag は親ディレクトリを含むパスで選択できる。ジョブのログと停止操作は同じ画面から開ける。

結果の地図には、選んだラインと追跡できた区間ごとの推定軌跡を重ねる。中断を選ぶと、最後に有効だった位置と、復帰した場合は最初に再取得した位置を確認できる。区間間の空白は位置が得られなかった範囲を表し、経路の補間は行わない。初期位置が一度も確定しなかった場合は、状態遷移と追跡率で確認する。

検証結果は `/data/results/runs/localization/<run>/` に保存される。既存の CLI 結果も履歴から開ける。新規検証では当時の全保存ラインを含む `hdmap.json` を一緒に保存する。過去にこのファイルを保存していなかった検証では、現在の地図の識別情報が結果に一致するときに重ねる。[検証用 ROS パッケージ](../../ros2_ws/src/atd_localization/README.md)

検証結果の「基準ライン」を選んで前方軌道を計算すると、時刻を選択・再生して、投影点から先の軌道・横ずれ・目標速度・推定速度を確認できる。同じ走行のライン比較には保存済みの姿勢・速度を再利用する。横ずれはラインの進行方向を向いて左側が正。Customline は編集後に速度付きのラインを生成しておく。[前方軌道の計算](../../ros2_ws/src/atd_planning/README.md)

「この bag で先読み設定を試す」で最小距離・先読み時間・最大距離を変更すると、同じ走行時刻の Pure Pursuit の追従点と曲率を比較できる。実測ホイールベースを mm で入力すると等価操舵角 [°] も表示する。bag の自己位置推定は一度でよく、設定はこの画面での再計算に使う。ライブ画面の「Jetson の追従設定」では、Jetson 起動時に適用した値を確認できる。[先読みと舵角の定義](../../ros2_ws/src/atd_control/README.md)

## 車両校正

「データ転送」で手動走行の bag を受信したら、「この bag を車両校正へ」→「解析を開始」と進む。Notebook が連続した VO 軌跡を準備し、プロポ入力・IMU と同期して速度、加速度、操舵応答を求める。同じ走行から作成した軌跡を再利用できる。進行中のログ、過去の解析、応答グラフと CSV／JSON をこの画面から確認できる。[記録から解析までの操作](../../docs/vehicle_calibration.md)

「車両校正」で走行結果を開くと、Raceline の曲率・横加速度・加減速の候補と前進スロットルのフィードフォワード表を確認できる。採用する制限と地図を選び、その地図で Raceline を生成すると反映される。速度フィードフォワード表は JSON で保存できる。[候補の算出条件と採用手順](../../docs/vehicle_calibration.md)

### 速度制御を手動入力と比較する

1. 「車両校正」で校正結果のスロットル表と速度域を確認し、「速度比較に採用」を押す。複数の走行から採用した表は出典と版で選び分けられる。
2. **別 bag** は「自己位置検証」で地図作成と別の走行を選び、Notebook の GPU で自己位置を推定する。保存済みの結果があればそのまま開く。Raceline・Centerline・Customline から試したいラインの前方軌道を計算し、校正表と Kp・Ki・Kd を選んで「この設定で速度制御を計算」を押す。スライダー・再生に連動して、その時刻までの直近 5 秒間を表示する。速度比較を再計算するときは保存済みの姿勢・速度と元 bag の手動入力を使う。
3. **ライブ** はプロポ走行なら Jetson で `./scripts/bringup.sh localization`、DualSense で運転しながら比較するなら `./scripts/bringup.sh localization joy_drive:=true` を起動する。DualSense は Jetson に Bluetooth 接続し、「コントローラ → 操作の役割」で操舵・スロットルの割り当てと入力状態を確認する。Notebook の「ライブ → Jetson の FF 表と PID 設定」で同じ校正表を選び、「Jetson の観測に適用」を押す。

「スロットル表示」の初期値では、計算スロットルと実プロポ入力を CH2 raw、DualSense の割り当て後の入力を正規化値で表示する。「共通正規化」または「PWM 相当」を選ぶと、3 系列を同じグラフで比較できる。目標・推定速度 [m/s] と操作経路も同じ時間軸で読める。

換算は Rev6 の既定値を使う。CH2 raw の 172／992／1811 は、順に正規化 +1／0／−1、PWM パルス幅 1000／1500／2000 µs に相当する。Pico の S.BUS 校正値や CH2 反転を変更した場合、プロポ入力の表示用換算と基板の出力値に差が生じうる。制動・後退の判定には ESC の状態も必要になる。

操作元は Pico が報告した経路と `/teleop/command` の入力を照合する。プロポ経路でも DualSense を操作した時刻には両方の入力が見える。HOST 経路で Joy を観測した場合、Pico のテレメトリから確認できるのは HOST 経路が有効だったところまで。Joy だけを記録した bag では正規化スロットルを表示し、操作経路は不明とする。[速度制御の計算条件](../../ros2_ws/src/atd_control/README.md)

### Pico 校正と Jetson の既定ファイル

「コントローラ → プロポ・Pico → 受信機の PWM 校正」で入力 3 点・不感帯・直進位置・出力端点を編集する。下書き、RAM の一時設定、Flash の保存値は別々に扱う。設定変更は USB 給電を維持し、走行用 ESC/BEC を切ってから行う。保存結果を照合するまでは電源を維持する。受信機だけの手動操作は Pico 内で完結する。

「車両校正 → 自動走行の出力校正」で既存 YAML を読み込み、収録時の校正を使って FF 表を正規化できる。FF 表を選択して YAML を生成すると「Jetson の保存状態を確認」が表示される。配置操作は次回起動用の設定を 2 ファイル一緒に保存する。現在の速度比較に使う「ライブ」の操作とは適用時期が異なる。[測定・設定・保存手順](../../docs/vehicle_calibration.md#収録前に-pwm-の基準を合わせる)

## Map

「地図とライン」の右欄「地図を編集する準備」から各工程を開ける。完了した工程にはチェック、次に進める工程には濃い緑のボタンが付く。前工程待ちはグレー、実行中は青で表示する。

Notebook ホストで `atd gazebo bag --course odaiba --speed 3 --laps 2` を実行して作成した2周分の bag も、実車の記録と同じ「rosbag から地図を作成」から選べる。[Gazebo の記録手順と所要容量](../../docs/gazebo_circuits.md)

1. **cuVSLAM 地図を作成**。「rosbag から地図を作成」で `/data/record/rosbags/` の bag と新しい地図 ID を指定する。初期設定は **6DoF ＋ Gyro Z** と「編集用の特徴点も抽出する（再生は1回）」。地図と保存画像は `maps/<id>/nvidia/` に置く。特徴点の抽出だけ失敗した場合は、地図を残して抽出をやり直せる。

   - **6DoF ＋ Gyro Z** では、Notebook の Docker イメージに同梱された推定器と抽出器を使う。旧環境から移行する場合はホストで一度 `atd dev --build` を実行する。D455 の標準左右 IR・CameraInfo、静的 TF、角速度を使う。車体の静止を確認できる記録は「記録の冒頭1秒は車体が静止していました」を選ぶ。走行中から始まる場合は [カメラ校正 → ジャイロ](../../docs/camera_calibration.md#ジャイロ校正) で保存した Live または rosbag の候補を選ぶ。別記録の候補には同一個体を示すシリアル番号が必要。取り付け角とセンサー座標系も照合する。静止確認を省略した推定や無補正への自動切り替えは行わない。
   - **6DoF 画像のみ** では、従来の `isaac_mapping_ros/create_map_offline.py` を実行する。画像・CameraInfo の topic と base / optical frame を指定できる。ジャイロのない bag ではこちらを選ぶ。
   - どちらも平面拘束付きの SLAM を使う。Gyro Z では補正値と全画像区間のうち何区間に適用できたかを地図の準備欄で確認できる。[軌跡と補正の詳細](../../docs/planar_vo.md#web-の地図作成)
2. **編集用点群**。未取得の地図では「特徴点を直接抽出」を選ぶ。Notebook のイメージに同梱された `map_extractor` を使う。抽出時には保存済みの `nvidia/cuvslam_map/data.mdb` の作業コピーと `nvidia/poses/keyframe_pose_optimized.tum` を使用する。全キーフレームの位置・姿勢で軸を照合し、map 座標の特徴点と最終軌跡を保存する。元の bag、VGL、Depth は抽出には不要。取得済みの点群は置き換えない。
3. **HDMap を編集**。点群を背景に左右境界と Custom 点列を編集し、走行ラインを生成する。Canvas 下部の「点群」の横で高さ別の青〜橙・Viridis・Plasma、2色のグラデーション、単色を選べる。色の範囲は地図の Z 座標の −1〜3 m。配色はブラウザに保存する。直接抽出で「SLAM 最終軌跡」、再生取得で「Odom 軌跡」の表示を切り替えられる。未保存の編集を保持したまま配色を変更できる。
4. **VGL 地図を準備する**。自己位置検証や従来の再生取得で使う。「VGL地図を作成」で Notebook に export 済みのモデルを選ぶ。入力解像度と export ID を確認して「VGL地図の準備を開始」を押すと、この PC の GPU 用 engine を検証・再利用し、該当する engine がなければ生成する。公式 `create_cuvgl_map.py` で地図の `cuvgl_map/` を作成する。地図を選ぶ前でも「VGLモデル一覧」で export 済みのモデルを確認できる。[モデルの準備手順](../../docs/vgl_models.md)
5. **Occupancy Grid（任意）**: 右側の「05 Occupancy Grid（任意）」から、保存したステレオ画像と姿勢を使って FoundationStereo 深度推定と Nvblox のグリッド生成を実行する。地面合わせ前の `map` 座標のラスタを使用し、同じ処理で得た地面合わせ前のメッシュも `occupancy/` に保存する。生成後は Canvas 下部の「点群」「Occupancy Grid」を個別に切り替えられる。グリッドは既定で非表示で、手順 03 の編集開始・ライン生成の条件に含まれない。
6. **NDT 用 3D 点群（任意）**。「05 Occupancy Grid」の下にある **Nvblox 統合距離 [m]** を指定して、「06 NDT 用 3D 点群」で作成する。既定は **4 m**。同じ設定は新規 Occupancy Grid にも使う。設定値と入力姿勢が一致する保存済みメッシュは再利用し、一致を確認できない場合は FoundationStereo と Nvblox で再構築する。

   「NDT 地図の深度ソース」から、保存した左右画像を使う FoundationStereo（既定）または元 bag の記録済み RealSense D455 Depth を選ぶ。D455 版では `/camera/camera/depth/image_rect_raw`、対応する `/camera/camera/depth/camera_info`、光学フレーム間の `/tf_static` が必要。「NDT に使う Depth 画像」で次の選択方式を指定できる。cuVSLAM のキーフレームや VGL 地図は変更しない。

   | 選択方式 | 採用条件 | 保存先の例（統合距離 4 m） |
   |---|---|---|
   | A（D455 の既定） | 左 IR キーフレームごとに時刻差 10 ms 以内の最も近い有効画像 | `dense_pointcloud_realsense/4m/` |
   | B | 直前の採用時から平面移動 10 cm 以上、またはヨー角の変化 5°以上 | `dense_pointcloud_realsense/4m-motion_10cm_5deg/` |
   | C | 直前の採用時から平面移動 5 cm 以上、またはヨー角の変化 2°以上 | `dense_pointcloud_realsense/4m-motion_5cm_2deg/` |
   | D | 姿勢を求められる全ての有効画像 | `dense_pointcloud_realsense/4m-all/` |

   B〜D は保存地図の `nvidia/poses/keyframe_pose_optimized.tum` から Depth の撮影時刻の車体姿勢を取得する。時刻が一致しなければ前後の姿勢の間隔が 60 ms 以内のときだけ補間する。範囲外への外挿は行わない。左 IR の取り付け姿勢と静的 TF を使い、Depth カメラの姿勢に変換する。採用枚数の分母は、A ではキーフレーム数、B〜D では記録された Depth 枚数。D は保存する中間画像が多くなるため、作業用の空き容量を確認する。

   点群は地面合わせ前のメッシュから `map` 座標の XYZ PCD を作り、5 cm ボクセルで間引く。保存先は `/data/results/maps/<id>/` 配下で、FoundationStereo の 4 m 版は `dense_pointcloud/`、例えば 8 m 版は `dense_pointcloud_ranges/8m/` を使う。ソース、選択方式、距離の組み合わせごとに `pointcloud_map.pcd` を保存し、画面からダウンロードできる。`metadata.json` に深度ソース、統合距離、点数、D455 の選択条件と対応結果を記録する。B〜D は姿勢の補間件数と軌跡の SHA-256 も記録する。

   遠い形状も取り込みたい場合は地図の統合距離を広げ、D455 入力を照合する距離は `atd replay ndt --max-depth` で別に指定する。既定は 4 m。統合距離を広げた地図と、入力を短距離に絞った照合を組み合わせられる。

Occupancy Grid と NDT 用点群の再構築では、歪み補正済みの保存画像と姿勢を作業ディレクトリに複製する。「ジョブとログ」でコピーと公式再構築それぞれの所要時間を確認できる。

Occupancy Grid の新規作成や、メッシュを再利用せず FoundationStereo で NDT 用 3D 点群を作る場合は、Notebook の Docker 内で公式の FoundationStereo `low_res` engine を事前に準備する。D455 Depth の場合は元 bag と保存地図を用意する。モデル導入コマンドの `--eula` は NVIDIA の利用条件に同意する場合に指定する。インストーラー未導入のイメージは Notebook の Docker イメージを更新する。[Isaac ROS 5 の導入手順](https://nvidia-isaac-ros.github.io/v/release-5.0/concepts/visual_global_localization/tutorials/tutorial_map_creation.html#build-isaac-mapping-ros)

```bash
ros2 run isaac_ros_foundationstereo_models_install install_foundationstereo_models.sh --eula --model_res low_res
```

地図を開いたときと「全体を表示」を押したときは、編集済みの境界・ラインに倍率を合わせる。未編集の地図では保存した走行軌跡と点群の集中範囲を使い、遠方の孤立点を倍率の計算から除く。未編集の地図で点群を非表示にしてグリッドを表示している場合は、「全体を表示」でグリッド全体に倍率を合わせる。元の点群は保持され、ホイールで縮小すると周囲も確認できる。

直接抽出した地図の `hdmap/captures/<id>/manifest.json` は `atd.landmarks.v1` を使う。`localized_in_existing_map=false` とし、再ローカライズを確認した記録とは区別する。自己位置推定を評価するときは、VGL 地図を準備して自己位置検証で別走行の bag を指定する。直接抽出では VGL が参照する保存地図と最適化済み軌跡の hash を検査する。自己位置検証と実車の保存地図走行も Gyro Z が既定。地図作成時のバイアス値は自動転用しない。

従来の再生取得を使う場合は、直接抽出を選ばず地図を作成し、VGL 地図を準備して「VGL で再生して取得」を選ぶ。元の保存地図を作業用に複製し、元 bag の画像を再生する。[atd_mapping](../../ros2_ws/src/atd_mapping/README.md) が VGL の姿勢 hint と保存地図への localize 成功を確認し、その成功区間の非空点群・軌跡と TF を採取する。点群が既に `map` frame なら再変換せず、それ以外では確認した TF を一度だけ適用する。TF 不足や自己位置未確定を原点・identity 変換で補わない。点群は全地図の landmark 網羅性を保証せず、採用時刻・入力末尾との差等は provenance に残す。

再生取得で成功した snapshot と manifest を `hdmap/captures/<capture_id>/` に保存し、revision と `source.pointcloud_status=ready` を更新してから編集可能にする。公式地図の生成成功と、表示用点群の取得成功は別の状態である。NVIDIA 地図は点群取得前の編集・ライン生成を禁止する。空の HDMap は手動編集を開始でき、任意の背景として `map` 座標・メートル単位の JSON 点群を読み込める。

cuVSLAM のオフライン地図生成では平面拘束を有効にし、`mapping.json` の `source.mapping_options.ground_constraint` に記録する。点群取得・保存地図での自己位置推定では、平面拘束を有効にして作成した地図を使う。作成時の平面拘束が無効または未記録の地図をこれらの処理で使うには、元の bag から新しい ID で地図を作成する。cuVSLAM 地図の内容 hash や、VGL 地図・保存画像・モデルの対応情報が不足する場合も、開始前の検査で再生成を案内する。

Notebook の地図作成では `cuvslam.cfg_slam_max_map_size=0`、点群取得では `slam_max_map_size=0` を指定する。どちらも姿勢グラフの保持数が無制限になる。新規地図の作成値は `mapping.json` の `source.mapping_options.slam_max_map_size`、点群取得時の値は `snapshot.json` の `provenance.parameters.cuvslam.slam_max_map_size` で確認できる。すでに縮約された旧地図を全入力から比較し直すには、同じ bag を使って新しい地図 ID で作成する。[NVIDIA の release-5.0 地図作成設定](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_mapping_and_localization/blob/release-5.0/isaac_mapping_ros/configs/map_creation_config.yaml#L42-L46)

### ライン生成

| ライン | 採用する方式 | 初期値・条件 |
| --- | --- | --- |
| Centerline | 領域・等距離線（`region`）のみ | 格子間隔 0.02 m、点数上限 800、閉路のみ。方式の選択欄は設けない |
| Raceline | 最小曲率（`mincurv`）、反復最小曲率（`mincurv_iqp`）のみ | 既定は `mincurv`。保存済みの領域方式 Centerline を参照し、閉路で生成する |
| Customline | 編集点列から生成 | 開路・閉路に対応。指定した車体・余裕を検査し、曲率から速度を制限する |

左右境界の弧長対応を使う旧 Centerline（`paired`）と、簡易平滑化の旧 Raceline（`local`）は生成方式から除外した。依存不足や最適化失敗で別方式へ切り替えない。旧生成線の表示は可能だが、旧 Centerline を Raceline の参照に使う場合は領域方式で再生成する。

自己交差・領域外・車幅と余裕・長方形車体を検査し、Raceline には曲率上限も適用する。各線の曲率と加減速制約から目標速度を付ける。点間隔の初期値は 0.10 m。車幅・全長・余裕・速度・加速度の初期値は実測値として確定したものではなく、車両・走行条件に合わせて設定する。最短ラップや実車の操舵・制動性能の検証を意味しない。

補正 `tph_full_curvature_jacobian_v1` は、[TPH 原実装](https://github.com/TUMFTM/trajectory_planning_helpers/blob/master/trajectory_planning_helpers/opt_min_curv.py)の接線・分母を固定する曲率近似が円環を内側へ縮める場合を修正する。TPH の spline・quadprog・[IQP 反復](https://github.com/TUMFTM/trajectory_planning_helpers/blob/master/trajectory_planning_helpers/iqp_handler.py)と幅・曲率制約を維持し、曲率の完全な一次微分を用いた基準弧長重みの曲率二乗 QP とする。出力は点数に依存する単純和ではなく3点曲率と弧長の台形和による近似 `∫κ² ds` [1/m] で保存済み Centerline と比較し、増加する候補を拒否する。単純閉路の符号付き `∫κ ds ≈ ±2π` はこの最小化目的とは異なる。補正 ID・目的・比較指標・検査による縮小倍率を metadata に記録し、IQP の検査縮小は最終反復だけでなく初期 spline からの累積移動全体へ適用する。いずれも局所近似と保守的な検査を経た候補であり、大域最適解は保証しない。

編集正本は `hdmap/map.json`、生成物は `lines/`。revision で保存競合を検出し、境界変更で既存ラインを失効させる。QP / IQP は `docker/python/raceline/` の独立した uv 環境の別プロセスで計算し、Web API・ROS の依存へ混在させない。

Raceline の色は、保存された目標速度の最小値が青、中間値が緑、最大値が赤。凡例に各速度を m/s で表示する。全周が等速なら緑一色で「一定」と表示する。

## Transfer

全画面の右上にある「Jetson 接続設定」で USB（`192.168.55.1`）または Hotspot（`10.42.0.1`）を選ぶ。普段使う Wi-Fi の IP も名前を付けて登録できる。追加したプリセットは Notebook の同じブラウザで次回も選べる。「接続設定を保存」で選んだ宛先をライブ・コントローラ・データ転送に適用する。

SSH ユーザーの初期値は `atd`。「Jetson のデータディレクトリ」で変更できる Jetson ホスト上の bag ディレクトリは `/home/atd/workspaces/atd/data/record/rosbags`、地図ディレクトリは `/home/atd/workspaces/atd/data/results/maps` が初期値で、実際の配置に合わせて変更できる。地図ディレクトリが未作成の場合は、親ディレクトリがあれば初回送信時に作成する。Jetson で結果保存先を変更した場合は、コンテナ内の `/data/results` にマウントした Jetson ホスト上のディレクトリに `/maps` を付けて指定する。

Jetson からは一覧で選んだ停止済み bag を受信し、Notebook からは保存済みの地図を送信する。USB 用 IP 以外の宛先では、いずれも開始前に接続先を確認する。判定には転送先のホスト名・IP を使う。Notebook のネットワークインターフェースや実際の経路は検出していない。

bag 受信は SSH 経由の `rsync`、地図送信は SCP を使う。鍵認証と既存の `known_hosts` を使い、password・秘密鍵をアプリ設定に保存しない。転送前後のファイル内容 SHA256 を照合してから新規ディレクトリへ公開する。既存 ID は上書きしない。転送完了と Jetson が地図を読み込み走行に適用したことは別である。

bag 受信を中止したり通信が切れたりした場合は、同じ bag を選んで受信を開始すると、受信先の `.atd-pull-*` に保存されたデータを再利用する。転送元のファイル内容が変わった場合は前回分を破棄して受信する。正常に公開した bag の作業領域は削除する。`rsync` は Notebook の開発コンテナと Jetson ホストの SSH 接続先で使い、既存の Docker 依存とホストセットアップで導入する。

ジョブの状態・入力・ログ・中止要求は `/data/results/runs/web/` に保持する。UI や API サーバーの終了だけでは独立 worker を停止せず、再接続で状態を復元する。worker が異常終了した場合、実行プロセスが残る間は「要確認」と表示する。状態の再取得時や次のジョブ開始時に終了を確認できれば「中断」に変わり、同じ地図の処理を再試行できる。Docker 停止や OS 再起動後も、再実行は操作者が開始する。

ジョブを開始すると右下の「ジョブ」に実行件数が反映される。「ジョブ」または対象の「実行ログ」を押すとログを開ける。「ログをすべてコピー」で、画面外の先頭部分も含め、押した時点までのログをクリップボードにコピーできる。

転送中は「データ転送」とジョブの実行ログ欄に、転送済み容量・割合・概算速度と、表示できる場合は残り時間の目安が出る。bag 受信ではコピー後に Notebook の受信ファイルと Jetson の元ファイルを照合する。Jetson の照合は進捗がある間は継続し、120 秒間進まない場合にタイムアウトする。bag の一覧はフォルダをその場で開閉できる。複数の階層を開いたままチェックを入れ、「選択した件数を順次受信」で1件ずつ転送する。途中で受信に失敗した場合も、次の bag に進み、失敗理由はジョブに残る。

## カメラ校正

「カメラ校正」(`#camera`) で D455 の Live 撮影支援と転送済み bag の再解析を行う。[画像の準備・校正・比較](../../docs/camera_calibration.md)。観測と録画は独立しており、画面の一時停止で Jetson の記録は停止しない。

「ジャイロ」は Live と rosbag で車体座標の角速度を 1 秒単位で選別し、静止確認後に候補を保存する。[設定と使い方](../../docs/camera_calibration.md#ジャイロ校正)。API は `/api/camera-calibration/gyro/`、Jetson の観測は `GET /camera/gyro` を使用する。

## Live / Input

### 手動走行の操作元と PWM を確認する

「コントローラ → プロポ」の役割配置では、Pico が報告した操作権チャンネルを「プロポ／Jetson 切替」と表示する。標準車両では CH5 を使う。操作権チャンネルは [Pico のビルド設定](../../ros2_ws/src/atd_vehicle_interface/firmware/pico_rev6/README.md#ビルド時の設定) で変更する。直進 PWM は受信機の校正画面で設定する。

Jetson で `./scripts/bringup.sh joy-drive` を起動し、Notebook の [コントローラ](http://127.0.0.1:8766/#input) を開く。Joy とプロポのどちらの設定タブでも、操作権スイッチの位置、Pico が選んだ経路、割り当て後の DualSense の操舵・スロットル、サーボ・ESC の基板報告値を同じ画面で確認できる。

操作権スイッチを Jetson 側にした直後は、Joy の中立確認が済むまで待機する。運転元「DualSense」は、Pico が HOST 経路を報告し、Jetson の手動走行 node もその経路で運転中のときに表示する。PWM の数値は Pico の制御ポートが返した出力パルス幅 [µs]。個々の Joy 入力への応答を特定したり、物理端子の波形を計測したりするものではない。制御ポートの報告が途切れた区間は欠測になる。[Jetson の起動と操作](../../docs/bringup.md#dualsense-で手動走行する)

走行後は「rosbag解析」で転送済みの bag を選び、「時系列を読み出す」を押す。操作権スイッチ・操作元・DualSense とプロポのスロットル・ESC の PWM に、VSLAM の前後速度と IMU の前後加速度を同じ時刻で照合できる。「次の切替」で後退に移った時刻へジャンプできる。VSLAM 速度には走行中の記録、同じ bag の解析結果、Notebook GPU で新たに生成した連続 VO 軌跡を使える。[減速・停止付近・後退の確認手順](../../docs/recording.md#減速停止付近後退を確認する)

### 自動走行の指令と基板出力を比較する

Jetson で `./scripts/bringup.sh autonomous`、Notebook の Docker 内で `atd-web` を起動する。右上の「Jetson 接続設定」で SSH 接続先を設定し、[ライブ画面](http://127.0.0.1:8766/#live)を開く。「走行モード」の「自動」は、Pico が HOST 経路を報告し、自動走行ノードの状態と新しい USB 送信指令が一致したときに表示する。発進待ち・制動・停止要求・情報不足は区別して表示する。

「走行モニター」の上段には、走行モード、Bluetooth コントローラ、rosbag 記録と Jetson 負荷が並ぶ。負荷は CPU・GPU 使用率、RAM 使用量、センサーの最高温度、Jetson の瞬時総電力について、現在値・直近 60 秒の折れ線・区間最大を表示する。CPU は稼働コアの平均、複数 GPU の場合は最大使用率を表示する。Jetson bridge は jtop の診断ごとに履歴を保持するため、画面の取得間に発生した観測済みのスパイクも残る。地図と走行グラフの表示領域はウィンドウに合わせて調整する。D455 のストリーム別診断は「詳細・設定」で確認できる。

「ライブ」の観測先を選び「走行設定」を開く。速度付きで保存済みの Centerline・Raceline・Customline から参照ラインを選び、速度上限 [m/s]、先読みの最小・最大距離 [m] と時間 [s]、速度 PID の Kp・Ki・Kd を調整できる。「変更を適用」で編集項目を一括送信し、接続先から値を読み戻す。「計画中のライン」には planner で観測したラインが表示される。再起動後は起動設定から始まる。

Jetson の地図走行モニターでは「更新」で 2 / 5 / 10（既定）/ 20 / 30 Hz を選べる。要求は重ねず、右側に直近の受信頻度を表示する。SSH の読み取り接続を再利用する。bridge は連続する自己位置を最大240点まとめて返す。ブラウザは同じ追跡区間の新しい点を時刻順に追加し、最大6000点を表示する。0.25秒を超える観測の空白や追跡の切り替わりでは軌跡を分ける。短い欠測では速度・指令・PWM の直前の数値を元の時刻から最長1秒まで「前回取得」と表示する。操作権・出力・制御の判定には使用しない。

### Jetson 走行中のライン編集

1. 「ライブ」→「Jetson（SSH）」→「ライン編集」を開く。Notebook には起動時と一致する地図が必要。編集はこの画面の作業コピーで行う。
2. Centerline・Raceline・Customline を選ぶ。「形状を維持して速度を再計算」で速度・横加速度・加減速度を調整できる。「区間上限」はラインの始点からの弧長で指定する。閉路では開始より終了を小さくすると始点を跨ぐ。
3. 「形状と速度を再生成」では Centerline の境界点や Customline の編集点を動かせる。Raceline は保存済みの領域中心線から再最適化する。編集後の候補は元の境界でも車体の収まりを確認する。
4. 「候補を生成」で現在のラインと速度色分けした候補を重ねて確認する。「走行に反映」を押すと Jetson がその候補と選択ラインをまとめて受け付ける。計画の版が一致すると「計画と一致」と表示する。通信断などで結果が不明な場合は「再取得」で確認する。
5. 一時編集は同時に1種類。別の種類を編集して反映すると先の種類は保存版に戻る。「直前の版に戻す」は同じ走行・ライン・版で使える。bridge 再起動で復帰用の履歴は消える。自動走行ノードの再起動で起動地図に戻る。

上限は生成点2000点、編集データ512 KiB。前進 FF 表の下限を下回る速度は拒否される。現在の走行上限を上回る計画速度は走行時に制限される。地図転送・自己位置推定用地図の更新は行わない。Gazebo では既存の「走行設定」を使用する。

### ラインの実験履歴と正式採用

Jetson 側は Docker 内で `./scripts/build.sh --packages-up-to atd_bringup` を実行して bringup を再起動する。Notebook 側は Docker 内で `atd-web prepare` 後に `atd-web` を再起動する。

1. 「走行に反映」または「直前の版に戻す」の結果を読み戻すと、Notebook の `/data/results/runs/web/line-history.sqlite3` に版ごとのラインと設定が残る。同じ版の再取得では重複しない。保存警告が出た場合は次の変更や終了の前に再取得する。
2. 比較したい区間ではライブ表示を続ける。有効な計画と版が一致した観測点から、軌跡・推定速度・横偏差を記録する。反映要求は Jetson の要求時刻、計画の初回観測は保存できた最初の計画の ROS 時刻。手動走行・停車中も含み、通信断や画面を閉じた区間などは欠測し得る。記録中に確認できた rosbag 名も残す。録画は別途開始する。
3. 「地図」で元の地図を開き「実験履歴・比較」で最大2件を重ねる。評価・お気に入り・メモは選択中の版に保存する。元の地図や HDMap の内容が実験時と異なる場合は重ね合わせと採用ができない。
4. 採用する版を選び、新しい地図 ID を入力して「新しい地図に正式採用」を押す。元の地図は保持する。境界を変更した場合は Raceline と Customline、中心線形状のみを変更した場合は Raceline を必要に応じて再生成する。
5. 作成完了後に「採用地図の転送へ」で送信内容を確認して転送する。次の bringup で新しい地図 ID を選ぶ。

### 走行時の速度制限

実車の地図走行中に制御器が速度を制限すると、ライブ画面の上部に「速度制限中」と表示する。目標速度の制限では元の計画値と適用上限を、前進スロットルの制限では出力が達した校正上限を示す。短い制限は直近15秒の履歴から観測時刻付きで表示する。推定速度が起動時の上限を超えた場合は「過速度で停止要求」と判定時の速度を表示し、手動に戻した後も直近の停止要求を確認できる。Gazebo では取得した制御サンプルで計画速度が引き下げられたとき、計画値と適用値を表示する。

調整値を繰り返し使うには、「ライブ」→「パラメータプリセット」を開く。

1. 「Pure Pursuit の先読み」「速度 PID」「参照ライン・速度上限」のいずれかを選ぶと、その組の現在値が入る。「ノードから項目を選ぶ」では、同じノードの変更を許可された項目を自由に組み合わせられる。
2. 値を編集し、プリセット名を入力して「Notebook に保存」を押す。Jetson 用と Gazebo 用は Notebook の `/data/results/runs/web/` に別々に保存される。
3. 使うときは保存した名前を選び、「一括適用」を押す。ノード選択・全項目の取得を省き、選んだ項目だけを一度の ROS 更新で反映する。確認表示は対象ノードからの読戻しに基づく。タイムアウト後は「現在値を再取得」で反映結果を確認する。

同じブラウザで次に開くと、最後に選んだ保存済みプリセットが表示される。適用前に値を調整でき、その組み合わせを残す場合は別名で保存する。「Notebook に保存」はプリセットを登録する操作で、走行中の値の変更には「一括適用」を使う。ノードの再起動時には起動設定が読み込まれる。

直近 15 秒の折れ線で目標速度、VSLAM 推定速度、RPM＋ジャイロ EKF の速度 [m/s] を比較する。操舵・スロットルは Jetson が USB に送った正規化値で、スロットルの負側は自動走行中のブレーキを表す。PWM [µs] は送信指令に対応するパルス幅と Pico が報告した値を照合する。横軸はそれぞれ速度の元観測、指令の送信、基板報告の受信に対応する Jetson 上の時刻。基板報告は車輪・サーボ角の実測ではない。追跡喪失による停止要求は縦線で示し、プロポに戻した後も理由と時刻が残る。未受信区間は折れ線が途切れ、前回取得した値には時刻を付けて表示する。

「車両状態」や「詳細・設定」の「走行データの時系列」でも、EKF と VSLAM を同じ軸に重ねる。RPM 校正済みの `manual` で EKF が発行されていれば、VSLAM の停止中も EKF の線を表示する。RPM パルスは回転方向を持たないため、車速の比較は前進区間で行う。[RPM EKF の起動条件](../../ros2_ws/src/atd_localization/README.md#hobbywing-rpmd455-ジャイロと地図補正の比較)

### Notebook でライブプロットを画面収録する

「ライブ」の「走行モニター」では、自動走行中の車両と Pure Pursuit の先読み点を、速度・操舵・スロットルのグラフと同時に確認できる。紫の丸が先読み点、破線の起点がその制御計算に使った後輪軸の位置。凡例の距離はこの2点間の直線距離 [m]。選択した Centerline・Raceline・Customline と有効な制御観測に従って表示し、追跡喪失や観測の失効時は先読み点を消す。Jetson の手動走行中に追従計算を起動した場合は、自動操舵のプレビューとして読める。

観測先を「Gazebo（Notebook）」にすると、緑の自己位置推定の矢印に加えて、接触判定に使う車体外形を青枠で表示する。青枠は Gazebo の正解姿勢（GT）で動き、前端の印が進行方向を示す。「GT 追従」を押すと車体周辺が拡大され、Raceline を走るときのコーナー内側の余裕を確認しやすい。最初に同時刻の GT と推定姿勢で座標系を合わせるため、初期位置合わせが済むと表示される。その後は推定を失っても、新しい GT が届いていれば青枠が動く。

「ライブ」→「録画用表示」を開き、Notebook の画面収録ツールで Chrome のウィンドウを選ぶ。地図上の車両の位置・向きと、速度・操舵・スロットルの直近 15 秒のグラフを一画面に表示する。操作権スイッチの位置、操作元、停止要求の理由も同じ画面で確認できる。[録画用表示を直接開く](http://127.0.0.1:8766/#live?view=capture)

地図は観測先で走行に使っている地図を自動選択する。Notebook に保存した HDMap のコース境界と選択ラインを背景に使い、地図を照合できたら追跡中の自己位置を矢印で重ねる。矢印の先が車両の前方。追跡喪失や地図の版違いは地図欄に表示し、現在位置の矢印を消す。「通常表示に戻る」→「詳細・設定」で点群を含む地図やパラメータも確認できる。

- **取得往復**は、Notebook のブラウザが最新状態を要求してから JSON を読み終えるまでの時間。SSH、Jetson の応答処理、Notebook 側の処理を含む。
- **基板報告の経過（受信時）**は、Jetson が Pico の PWM 報告を読み取ってから、その報告を含む JSON を Notebook が読み終えるまでの推定範囲。Jetson で読み取ってから応答用に採取するまでが 20 ms、取得往復が 80 ms の場合は 20〜100 ms になる。両端末の時計は独立でよい。速度や PWM の折れ線には引き続き信号ごとの元時刻を使う。

画面収録は、運転中に見えた状態や停止までの経緯を映像で確認する用途に使える。通信が途切れると画面の更新も止まる。数値を残したい走行では、Jetson の起動時に `./scripts/bringup.sh autonomous recording_profile:=inputs` を選ぶと、カメラ画像を除いた操作・制御・推定状態などをボタンで記録できる。後で画像から VSLAM を再実行する走行には、左右 IR・CameraInfo・TF などを含む `mapping` を使う。[記録プロファイル](../../docs/recording.md)

### 入力監視と設定

Jetson で自作 ROS package を build し、入力・teleop 操作要求・bridge を明示的に起動する。

Pico 対応を初めて取り込むときは、Jetson の利用中の処理を終了して `./scripts/dev.sh --build` で image とコンテナを更新する。USB の後付け・再接続用 mount と通常ユーザーの serial group を起動時に準備するため、旧コンテナへの再接続だけでは反映されない。

```bash
# Jetson の起動済み ATD コンテナを利用
./scripts/build.sh --packages-up-to atd_web_bridge
./scripts/bringup.sh input
```

入力 node が既に起動済みなら `./scripts/bringup.sh bridge`。bridge の設定は [atd_web_bridge](../../ros2_ws/src/atd_web_bridge/README.md) を参照する。既定 topic は実際の bringup の topic・型へ合わせる必要がある。bridge の設定ファイルを用意して `./scripts/bringup.sh input config:=/absolute/path/bridge.yaml` で指定できる。
`input` profile は Joy・teleop・Pico 受信・プロポ役割処理・bridge、`bridge` profile は bridge だけを起動する。`input` では `teleop:=false` で Joy の役割処理、`propo:=false` で Pico とプロポ役割処理を除外できる。起動 profile は `./scripts/bringup.sh --list` で確認し、引数なしの対話端末でも選べる。Notebook では `./scripts/bringup.sh --dry-run input` による確認だけを行い、実際の起動は Jetson の既存 Docker 内で行う。いずれも基板出力・bag 記録は実行しない。[bringup の操作](../../docs/bringup.md)も参照する。

ライブ画面では Jetson が使用中の地図を自動選択する。地図 ID、cuVSLAM 地図と HDMap の SHA256 を照合し、追跡中に同じ時刻で得た位置・向き・車体前後速度と実走軌跡を Jetson で選択したラインに重ねる。前方軌道と横ずれ、同じ観測時刻の目標速度と推定速度を表示する。追跡喪失、通信途絶、地図不一致の理由も確認できる。[別 bag の検証と Jetson の起動](../../docs/bringup.md#プロポ手動走行中に自己位置を確認する)

Notebook backend は SSH 経由で Jetson の `127.0.0.1:8790` へ接続する。Notebook は車載 DDS に参加しない。Live では地図・pose・軌跡・速度の観測と ROS parameter の読書きを扱い、欠落・古いデータは表示で区別する。

parameter の閲覧は node prefix、変更は node と parameter 名の allowlist で指定する。既定では変更許可なし。descriptor の型・範囲・read_only を検査し、atomic 変更後の値を再取得する。変更を永続 YAML へ自動保存しない。

ライブ・入力・車両の状態は、パラメータの ROS サービス応答を待っている間も取得できる。D455 のストリーム診断は Jetson 上の元タイムスタンプと bridge 受信後の経過時間で鮮度を判定する。遅れて届いた診断は残りの有効時間だけライブに表示し、期限切れを示す。ブラウザでは取得に要した往復時間も差し引く。

Input は Jetson に Bluetooth 接続した DualSense の生入力・正規化入力・接続状態と、物理配置・操作の役割を同じ画面で扱う。Bluetooth のペアリングは Jetson ホスト側で行う。ブラウザの Gamepad API や Notebook 接続のコントローラは使わない。

1. Jetson のホストでコントローラを Bluetooth 接続し、Docker 起動後に上記の build と `scripts/bringup.sh input` を実行する。
2. Notebook の Docker で `atd-web` を実行し、Notebook ホストの Chrome で `http://127.0.0.1:8766` を開く。右上の「Jetson 接続設定」で SSH 接続先を設定する。
3. 「コントローラ」のモニターで Jetson が受け取った信号を確認する。「軸・ボタンの配置」は evdev 入力から標準軸・ボタンへの物理配置を設定する。設定開始 → 保存 → 再読込 → 全入力を離して Joy 出力を再開する。
   「ボタンの配置」では、設定モードに入り、登録したい行の「押して登録」を選んでから、実機のボタンを1つ押す。十字キーも同じ手順で方向を登録できる。割り当てを確認してから保存する。
   「軸の校正」中は、生入力と編集中の校正値からスティック・トリガーを画面にプレビューする。生入力には Linux の軸コード・名前・現在値を表示する。
4. 同じ画面の操作割り当てで操舵・スロットル・操作要求の役割を設定する。こちらも設定開始 → 保存 → 再読込 → 全入力を離して操作要求の出力を再開する。二つの設定モードは独立しており、Joy 側が設定中なら teleop の要求も無効になる。

物理配置は `/data/results/runs/input/dualsense.yaml`、役割設定は `/data/results/runs/input/teleop.yaml` に永続保存する。役割の初期値はすべて未割り当て。操舵・スロットルは標準軸と差し引く軸、倍率（負値で反転）を選択でき、ボタンは出力許可・記録開始・記録終了・VGL再照合の要求へ割り当てる。保存済みと node への反映済みを区別し、未保存の編集中に監視更新で内容を置き換えない。接続先や bridge が変わった場合は設定を再取得してから操作する。[VGL再照合の起動と操作](../../docs/bringup.md)

`atd_teleop` は正規化した運転要求と操作イベントを配信する。DualSense 走行時は `atd_joy_drive` が操作権スイッチ、Joy の入力状態、Pico の操作経路を確認して CDC0 に運転指令を送る。記録ボタンのイベントは `atd_recording` が rosbag の開始・停止へ接続する。記録ボタンだけを割り当てた場合も記録操作は利用でき、運転用軸が未設定の間は運転要求が無効になる。詳細は [atd_joy](../../ros2_ws/src/atd_joy/README.md)、[atd_teleop](../../ros2_ws/src/atd_teleop/README.md)、[atd_interfaces](../../ros2_ws/src/atd_interfaces/README.md)を参照する。

「コントローラ」→「プロポ・Pico」では、受信機 → S.BUS → Pico → USB → Jetson で受け取った入力の PWM 相当値（µs）と raw 値（0〜2047）、USB・S.BUS・操作経路・電源・異常・受信カウンタを監視する。CH1〜CH6を既定表示し、表示数を6／10／16chに切り替えられる。表示数は Notebook のブラウザに保持し、高いCHに役割があれば表示を自動で広げる。受信・ROS・APIでは常に全16chを保持するため、10chプロポへの変更で通信の型を作り直す必要はない。現在のUSB監視データから使用中のch数は判別できないため、表示数を送受信機の自動検出結果とは扱わない。Pico の CH1 は操舵、CH2 はスロットルに固定される。操作権の欄には基板が報告したチャンネルを表示する。

「Pico USB 通信品質」では、CDC1 の受信レート・連番欠落率と、Pico 報告／Jetson 受信間隔の P95・最大を最大直近 5 秒分表示する。「累積カウンタ」には再接続・基板再起動の検出・Pico 送信破棄・Jetson の受信エラーを表示する。Jetson の受信間隔には USB 読み出し周期が含まれる。これらはテレメトリの観測値で、ケーブルの電気的な品質測定には USB 計測器を使う。

µs は参照 Rev6 firmware の既定換算に合わせた参考値で、raw 172／992／1811 を1000／1500／2000 µsに対応させ、区間ごとに補間・整数丸めし端点で制限する。受信入力を見やすくする換算表示であり、ESC・サーボへの実出力や実測波形ではない。役割の判定閾値は引き続き raw 単位を使う。未受信・期限切れの値を1500 µs等で補完しない。

Jetson 側の「記録の開始・停止」「予備1」「予備2」は CH3〜CH16 のうち操作権を除くチャンネルへ割り当てられ、初期値は全て未割り当て。低側・高側の raw 閾値、反転、位置の確認時間を設定できる。使用するプロポが送信できるCHを選ぶ。設定開始 → 保存 → 再読込 → 操作要求を再開の順で反映し、保存先は `/data/results/runs/input/propo.yaml`。既存の version 1 の設定も利用できる。設定開始は役割イベントだけを停止し、Pico の基本手動操作は継続する。再開には正常で新鮮な RC 入力が必要で、現在のスイッチ位置を基準に取り直す。通常は安定した低側→高側で記録開始要求、高側→低側で停止要求となる。中間位置とチャタリングでは要求を出さない。予備2枠は状態表示のみ。記録要求は `/rc/events` から `atd_recording` へ渡し、Joyと同じ記録セッションを開始・停止する。

`atd_vehicle_interface` は Rev6 の監視用 CDC1 / if02 を USB 属性と Pico 固有 serial で識別し、`INFO` と `STREAM ON` を送信する。v0.3.0-cal には JPC1 の読出しと条件付きの設定変更を行う。複数 Pico があれば自動選択せず、`./scripts/bringup.sh input pico_serial:=<ID>` で選ぶ。必要なら `pico_sensor_path:=/dev/serial/by-id/<CDC1>`・`pico_config:=<YAML>`・`rc_profile:=<YAML>` を指定できる。DualSense で実際に運転する場合は Jetson の `joy-drive` または `manual` を起動し、操作権スイッチが HOST のときに別 node から CDC0 / if00 へ操作値を送る。firmware ソースは [Pico firmware](../../ros2_ws/src/atd_vehicle_interface/firmware/pico_rev6/README.md) として同じ ROS package 内で Git 管理する。詳細は [Pico 受信](../../ros2_ws/src/atd_vehicle_interface/README.md)、[プロポ役割](../../ros2_ws/src/atd_rc_input/README.md)、[要件3.10節](../../docs/project_requirements.md#310-rev6-pico-firmware-の確認2026-11-18)を参照する。ホスト検証と Jetson Docker・実 USB・実機の確認は別である。

## rosbagの記録状態

コントローラ画面のJoy／プロポに共通のカードで、記録待機・開始処理・記録中・終了処理・エラーを観測する。開始停止はJetsonに接続したJoy・プロポの割当操作で行い、Webの記録操作endpointは追加しない。直近の要求受付、保存先、状態時点の経過、前回の保存確定と件数・サイズを区別して表示する。

`GET /api/recording/status` はSSH経由でmanagerの状態を観測する。元stampからの経過時間にbridgeとbrowserの経過を加え、受信が止まった状態を現在の「記録中」として保持しない。未受信・古い状態・Jetson接続断は停止済みと補完しない。UI／SSH接続が切れても記録は継続し、Jetson側の入力操作で停止できる。[ボタン割当と記録手順](../../docs/recording.md)

## 車両設定

Jetson で `./scripts/build.sh --packages-up-to atd_bringup` 後、`./scripts/bringup.sh manual` を起動する。D455・車体static TF・入力・bridgeが起動する。センサだけの `d455` profile を使う場合は `bridge` を別ターミナルで起動する。

「車両設定」では上面図・側面図に寸法線を表示し、入力欄と図の対応箇所を強調する。ホイールベース、前後トレッド、車体外形、後輪軸から後端までの長さと、D455の取付位置・姿勢を mm／度で編集する。寸法を説明する模式図と、入力値の同一縮尺プレビューを区別する。原点は後輪車軸中央（+X前／+Y左／+Z上）で、床面ではない。

空欄は未測定として保持し、印刷フレームのCAD参考寸法を車体外形や取付TFへ自動転記しない。カメラ取付TFを有効にするには位置・姿勢の全6値が必要。RealSense内部TFはdriverが管理する。

設定はSSH経由でJetsonの `/data/results/runs/vehicle/layout.yaml` に保存する。保存と適用は別で、static TF nodeを再起動するまで配信値は変わらない。画面では未保存・保存済み・再起動待ち・適用未確認・適用済みを区別し、通信断や古いnode状態を適用済みとして表示しない。接続先変更時も編集中の値を保持し、再取得してから保存する。走行操作やnode再起動はこの画面から行わない。[実測・TF確認の手順](../../docs/vehicle_layout.md)

## 構成と依存

| 配置 | 責務 |
| --- | --- |
| `frontend/` | React / TypeScript / Vite。依存は pnpm lock で固定 |
| `backend/` | FastAPI、資産・設定・ジョブ管理、rsync / SCP、公式 ROS CLI、Jetson 接続 |
| `processing/` | Web に依存しない HDMap 幾何処理・ライン生成 |
| `../../ros2_ws/src/atd_planning/` | 手動走行・別 bag 共通のライン投影と前方軌道・速度計算 |
| `../../ros2_ws/src/atd_control/` | 速度適応 Pure Pursuit、速度 FF＋PID、プロポと DualSense の入力・操作経路との時刻照合 |
| `../../ros2_ws/src/atd_localization/` | 別走行 bag による保存地図での自己位置推定と追跡区間の検証 |
| `../../ros2_ws/src/atd_mapping/` | 保存地図の localize と点群 snapshot の取得 |
| `../../ros2_ws/src/atd_web_bridge/` | Jetson の ROS 観測・設定と loopback HTTP |
| `../../ros2_ws/src/atd_joy/` | evdev の入力取得・正規化を行う C++ component |
| `../../ros2_ws/src/atd_teleop/` | 軸・ボタンの役割を設定し、運転要求と操作イベントを生成する C++ component |
| `../../ros2_ws/src/atd_vehicle_interface/` | Pico の監視用 USB CDC を受信する C++ component |
| `../../ros2_ws/src/atd_rc_input/` | 操作権を除く補助チャンネルの Jetson 側役割と記録要求を処理する C++ component |
| `../../ros2_ws/src/atd_vehicle_description/` | 車両配置profileと車体・カメラ取付のstatic TF |
| `../../ros2_ws/src/atd_sensors/` | D455の実機対応モード照会・TUI・検査付き起動 |
| `../../ros2_ws/src/atd_bringup/` | D455・車体TF・入力監視の統合起動 |
| `../../ros2_ws/src/atd_recording/` | Joy・プロポのイベントから共通のrosbag2 recorderを管理し、MCAPと終了結果を確認 |
| `../../ros2_ws/src/atd_vehicle_calibration/` | Notebook の bag・VO 軌跡から速度・加速度・操舵応答を解析 |
| `../../ros2_ws/src/atd_interfaces/` | 正規化した運転要求・操作イベントの ROS message 定義 |

Docker の追加 apt 依存は [dependencies.apt](../../docker/dependencies.apt)、追加処理は [Dockerfile.atd](../../docker/Dockerfile.atd)。cuVSLAM・公式 mapping・visual mapping・VGL の apt package を使う。Node / pnpm と Web 用 Python 環境は Notebook 専用で、Jetson の通常起動では Web 依存を同期しない。

Docker の Web 用 Python は `docker/python/web/` の独立した uv project / lock と、workspace の `.atd-python/<architecture>/web` を使う。最小曲率 helper は `docker/python/raceline/` と `.atd-python/<architecture>/raceline` の Python 3.12 環境を使う。API は ROS の `PYTHONPATH` を引き継がず、公式 CLI を実行する子プロセスでだけ ROS 環境を読み込む。ローカル開発用には `backend/pyproject.toml` と `uv.lock` があり、`processing` をローカル依存として参照する。

モデルのダウンロードや対象 GPU の engine build は、apt インストール成功とは別の操作・検証である。公式手順: [cuVSLAM](https://nvidia-isaac-ros.github.io/v/release-5.0/repositories_and_packages/isaac_ros_visual_slam/isaac_ros_cuvslam/index.html)、[地図作成](https://nvidia-isaac-ros.github.io/v/release-5.0/concepts/visual_global_localization/tutorials/tutorial_map_creation.html)。

## 検証の境界

ローカルの API・保存競合・capture の資産整合と成功条件・geometry・worker・SSH 引数・入力 profile の単体テスト、実際の QP / IQP solver を使う小規模閉路テスト、frontend の型検査・build を確認した。teleop の C++ 単体検証、役割設定・bridge/API の単体テスト、疑似 Jetson データを使ったブラウザの保存・再読込・要求出力再開も確認した。車両配置のnull・単位換算・保存競合・適用判定、純粋C++のTF計算と、疑似APIによる上面／側面の寸法選択・保存・通信断時の編集保持も確認した。実 GPU と実 bag による地図作成・localize・点群取得、ROS package の build / install・型生成・service 結合、Docker image build、実 SCP、Bluetooth / evdev、実走行は未検証であり、対象機で別に確認する。

## ESC 試験

「ESC 校正」は TBLE-04SR のハイポイント登録用。電源を切ってピニオンを外し、車体を固定する。DualSense は不要。プロポの HOST 許可と本体の SET 操作は必要。予約後、各段階で基板報告と本体 LED を確認する。[手順と中止条件](../../docs/bringup.md#esc-校正tble-04sr)

Studio の [ESC 試験](http://127.0.0.1:8766/#esc) で前進・制動・停止確認・中立・後退を順番に配置し、出力と時間を設定する。Jetson で `atd bringup esc-trial` を起動すると、Notebook で予約内容を確認して「試験を開始」を押せる。目視モードでは実車の駆動輪が停止したことを確認して UI の「車両の停止を確認」を押す。基板報告 PWM、指令、推定 ESC 状態と履歴も同じ画面で確認できる。[準備・操作手順](../../docs/bringup.md#タミヤ-esc-の手順試験)
