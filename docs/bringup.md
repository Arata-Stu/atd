# Jetson と Notebook の bringup

`scripts/bringup.sh` で ROS 起動 profile を選び、対象ホストの起動済み ATD Docker 内で実行する。車載 profile は Jetson、Gazebo 用のステレオ VO は Notebook を使う。先に `scripts/dev.sh` でコンテナを起動し、必要な package を build する。

```bash
# Jetson ホスト、プロジェクト直下
./scripts/build.sh --packages-up-to atd_bringup
./scripts/bringup.sh
```

引数なしでは fzf（未導入時は番号）で profile を選ぶ。Jetson の最初の画面は「手動走行・地図用の記録」「自動走行」「手動走行・自己位置確認」「地図なし cuVSLAM」「設定・試験」。カメラのみ、カメラなしのDualSense手動、入力監視、bridge、ESC試験は「設定・試験」から選ぶ。どの profile も従来どおり名前で直接指定できる。

通信・性能を計測する場合は構成選択後に Light などの監視モードを選ぶ。既定は OFF。直接起動は `./scripts/bringup.sh manual monitoring:=light`。Notebook の Studio で「ライブ → 通信・性能」を開く。[計測・保存・起動モード](communication_monitor.md)

「自動走行」から「地図走行」「FTG評価」「FTG低速走行」を選ぶ。地図走行ではプロポ／DualSense、記録プロファイル、保存地図、走行ラインの順に選ぶ。記録は [記録手順](recording.md) に従って別途開始する。`manual` / `d455` ではストリーム設定、`localization` では保存地図と走行ラインを選ぶ。

| profile | 起動する処理 | 起動先 |
| --- | --- | --- |
| `joy-drive` | DualSense 手動走行、入力監視、入力記録待機、bridge。カメラ不要 | `atd_bringup joy_drive.launch.py` |
| `manual` | DualSense 手動走行、D455、車体static TF、Joy・Pico入力、校正済みの場合は RPM＋IMU オドメトリ、地図用記録待機、bridge | `atd_bringup manual.launch.py` |
| `vslam` | D455 で車体またはカメラの相対移動を推定。保存地図・車両入力不要 | `atd_bringup vslam.launch.py` |
| `localization` | センサ・入力と cuVGL・cuVSLAM・前方軌道・制御計算を監視。DualSense 走行は `joy_drive:=true` で有効 | `atd_bringup localization.launch.py` |
| `autonomous` | 低速・前進限定の自動走行。プロポ／DualSenseの切替操作を選択 | `atd_bringup autonomous.launch.py` |
| `ftg` | 地図なしFTGの実機センサー評価。車両はプロポで手動操作 | `atd_bringup ftg.launch.py` |
| `ftg-depth` | FTG評価にDepth可視化を追加。Jetsonから走行指令を出さない | `atd_bringup ftg.launch.py` |
| `ftg-eye` | 光学中心と同じ高さの帯で進路を選び、全高で干渉確認。Depth可視化あり、車両出力なし | `atd_bringup ftg.launch.py` |
| `ftg-floor-imu` | 停車状態で床面を Depth 単独と Depth＋IMU で比較。目線スキャン、車両出力なし | `atd_bringup ftg.launch.py` |
| `ftg-scan` | 1フレームの高さ集約スキャンとDepth可視化を評価。車両出力なし | `atd_bringup ftg.launch.py` |
| `ftg-drive` | 目標車速とスロットル上限を指定する、地図なし FTG の低速前進 | `atd_bringup ftg.launch.py` |
| `ftg-drive-depth` | FTG低速走行にDepth可視化を追加。速度とスロットル上限の両方が必要 | `atd_bringup ftg.launch.py` |
| `ftg-drive-eye` | 目線スキャンでFTG低速走行。Depth可視化あり、目標車速とスロットル上限の両方が必要 | `atd_bringup ftg.launch.py` |
| `d455` | D455 と車体static TF | `atd_bringup d455.launch.py` |
| `esc-trial` | ESC 試験用 bridge と Jetson での手順実行 | `atd_bringup esc_trial_session` |
| `input` | Joy・Pico入力、役割処理、入力記録待機、jtop、bridge | `atd_bringup input.launch.py` |
| `bridge` | 観測・設定bridgeのみ | `atd_web_bridge bridge.launch.py` |
| `gazebo` | Notebook で Gazebo の左右画像・CameraInfo・TF を使い、`/clock` に同期して cuVSLAM のステレオ VO を実行 | `atd_bringup gazebo.launch.py` |

実車の記録 manager は待機しており、Joy・プロポの割当操作で記録を開始・停止する。プロポの基本走行は Pico 内で完結する。Notebook のシミュレーションはホストで `atd gazebo serve --wait-for-stereo`、別端末で `atd bringup gazebo` を実行する。[シミュレーションの起動と時刻の確認](gazebo_monza.md#gazebo-の時刻で-cuvslam-を起動する)

### Jetson の追跡方式を選ぶ

`atd bringup vslam`、`atd bringup localization`、`atd bringup autonomous` の「地図走行」で追跡方式を選ぶ。選択は今回の起動だけに適用する。FTG にはこのメニューを表示しない。選択をキャンセルすると起動を中止する。

| 選択内容 | 表示条件 |
|---|---|
| 車体基準の 6DoF ＋ Gyro Z または 6DoF 画像のみ、それぞれ地面拘束あり／なし | 3 構成共通。先頭は Gyro Z ＋ 地面拘束 |
| カメラ基準 VO または VIO | 地図なしの `vslam` のみ |
| 起動時の静止 1 秒から推定、保存済み校正、手入力 | Gyro Z のみ |
| 保存キーフレームの姿勢を固定する（既定）／固定しない（比較用） | 地図使用かつ Gyro Z ＋ cuVSLAM 補正のときのみ |

保存校正は Jetson の結果保存先の `runs/camera_calibration/gyro/` にある Web 校正 JSON から、個体番号と車体 Z 軸の校正値を確認できる候補を表示する。選択した個体番号を D455 の起動にも指定する。Notebook からの自動転送は行わない。手入力と `--gyro-bias-rad-s` の単位は rad/s。静止推定を選んだ場合はジャイロ受信開始から 1 秒間静止する。

非対話、`--dry-run`、または起動引数を指定した場合は追跡方式の質問を省く。例外として地図使用時に `map_correction_source` だけを指定した対話起動では補正元に合った質問を表示する。地図使用時の既定は `gyro_z`、地面拘束あり、保存姿勢固定、反映条件 `C`（並進 2 cm 以上または回転 0.2° 以上）。これは反映を始める条件で、1 回の補正量の上限ではない。従来条件との比較には `--slam-correction legacy` を指定する。画像のみの推定器と VGL 補正には保存姿勢固定を指定できない。地面拘束の切り替えは VO と、有効な場合は SLAM の両方に適用する。地図自体は従来どおり平面拘束付きで作成したものを使う。

```bash
atd bringup localization --tracking gyro_z --ground-constraint true --fixed-map-poses true
atd bringup localization --slam-correction legacy
atd bringup localization --tracking visual --ground-constraint false
```

Jetson ホストで初回と推定器の更新時に `atd dev --build` でイメージを更新し、コンテナ内で `atd build --packages-up-to atd_bringup` を実行する。以後は選択を切り替えても再ビルドは不要。[ビルド・校正と地図補正](planar_vo.md#保存地図での自己位置推定)

Jetson の `localization` と `autonomous` は D455、cuVSLAM、cuVGL を `/atd_localization_container` にロードする。ステレオ画像は同じプロセス内で渡し、rosbag など別プロセスの購読者には loopback UDP で配信する。保存地図の補正元は `map_correction_source:=cuvslam`（既定）または `map_correction_source:=vgl` で選ぶ。後者は `vgl_frequency:=1.0` で毎秒1回を目安に照合し、`0` で初回成功後は手動要求を待つ。

手動でVGL再照合を要求するには、ATD Studio の「コントローラ」を開く。「プロポ・Pico」なら空いている CH、「Bluetooth コントローラ → 操作の役割」なら空いているボタンを「VGL再照合」に割り当て、保存・再読込・操作要求の再開を行う。プロポは安定した低側から高側への切替、DualSense は新しい押下で、Jetson から `/localization/request_hint` を呼ぶ。サービスの受理は Jetson のログ、実際の照合結果は VGL 診断と ATD Studio の「ライブ」で確認する。

初回成功後の地図補正を手動要求で行う起動例。

```bash
./scripts/bringup.sh localization map_id:=course_a map_correction_source:=vgl vgl_frequency:=0
```

Hobbywing RPM と D455 ジャイロの独立 EKF は、Web UI「車両設定」の保存済み RPM 校正値を `manual` / `localization` / `autonomous` の起動時に読み込む。`manual` では地図なしで `/localization/rpm_imu/odom` を確認できる。Pico 入力、D455 のジャイロ、カメラ取付 TF が有効で、最初の回転パルスを検出した後に配信を始める。その回だけ値を上書きする場合は `localization` / `autonomous` で `rpm_pulses_per_meter` を指定する。[校正・記録・比較の手順](../ros2_ws/src/atd_localization/README.md#hobbywing-rpmd455-ジャイロと地図補正の比較)

ATD Studio の「ライブ → 走行モニター」では、配信中の RPM＋ジャイロ EKF を VSLAM と同じ車速グラフに表示する。`manual` では EKF の系列だけで前進時の推定車速を確認できる。

## 保存地図なしで cuVSLAM を試す

Jetson で他の D455 使用中の bringup を終了し、`atd bringup` →「地図なし cuVSLAM」→ 追跡方式 → Gyro Z の場合はバイアス補正 → 左右 IR の周波数 → 通信・性能監視の順に選ぶ。`atd bringup vslam` でも対話端末では追跡方式から選べる。非対話・起動引数ありの場合の既定は従来どおりカメラ基準 VO・640×480 30 Hz・監視 OFF。

```bash
atd bringup vslam monitoring:=light
# 比較する場合は Ctrl-C で終了後に次を実行
atd bringup vslam tracking:=vio infra_profile:=640x480x60 monitoring:=diagnostic
```

左右 IR は 30 / 60 / 90 Hz から選択する。Gyro Z ではジャイロ 400 Hz、VIO では加速度 200 Hz とジャイロ 400 Hz の統合 IMU を使う。RGB・Depth・投光器は OFF。車体基準では車両の取付 TF を読み込んで `odom → base_link`、カメラ基準では `odom → camera_link` を推定する。VGL、地図作成、車両制御、Pico 入力、rosbag 記録は起動しない。

停止中は模様のある静止物が左右カメラに映る状態で、Notebook の「ライブ → 通信・性能」で [出力周期と処理時間](communication_monitor.md) を確認する。追跡未成立時は出力が途切れることがある。停止試験から走行中の推定精度や地図照合性能は評価できない。

## 地図なしFTGを実機センサーで評価する

「自動走行 → FTG評価」または `./scripts/bringup.sh ftg` を使う。D455 の左右IR・Depth・ジャイロを有効にし、左右IRとDepthは既定で640×480 @ 30 Hzを要求する。実機SDKで同時構成を検査する。`infra_profile` と `depth_profile` でモードを指定できる。D455 とFTGは同じcomponent containerに入り、FTGはDepthとCameraInfoを購読する。

実測したカメラ取付TFと車速を使う。既定の車速入力は保存済みRPM校正から起動したRPM／IMUオドメトリで、初回パルス検出後に出力を始める。別のオドメトリは `ftg_odometry_topic` で指定できる。実測の車体寸法・操舵範囲・減速特性は `ftg_config:=コンテナ内の絶対パス` で `depth_ftg` のROSパラメータYAMLを渡す。出力は `/depth_ftg/target_twist` と `/depth_ftg/status`。車両の操舵・スロットルはプロポで操作し、FTGの目標は車両に送らない。[FTGの入出力とパラメータ](../ros2_ws/src/atd_ftg/README.md#ros-2-ノード)

Notebook の ATD Studio「ライブ → 走行モニター」で、Jetson の表示内容を「FTG」にすると、選択経路と障害物を車体基準の平面で確認できる。地図走行を観測していない場合は「自動選択」でも FTG を表示する。Jetson 内で障害物を 10 cm 区画に投影し、最大 5 Hz の `/depth_ftg/preview` から SSH bridge 経由で取得する。Depth 画像は Jetson 内で処理する。
更新途絶や入力待ちの間は、最後に受信した障害物・経路を保持する。「最終フレーム」の表示と計測時刻で、保持中の観測を確認できる。

「FTG 局所経路」の上段では現在の進路判定と走行側の状態を別々に確認する。例えば「進路を選択」でも、走行側が再開待ちなら前進指令は出ない。評価用の `ftg` では走行状態の配信はない。

- 「ライブ」は現在の判定を表示する。入力待ちでは不足した入力や時刻・TF の問題を表示する。平面図の「最終フレーム」は過去の観測で、現在値がない速度や距離は表示しない。
- 「直近の経路消失」は進路選択から入力待ち・全候補除外に変わった直後の判定を表示する。「出力停止時」は走行側が目標ゼロで停止を要求したときの目標と同一時刻の判定を表示する。2つの時刻は異なることがある。一致する判定が欠けたときは他の判定で代用しない。履歴はプロセス内で保持し、再起動後の復元は行わない。
- × は各候補で最初に干渉した障害物の点、または視認できなかった確認位置。後者は障害物の位置とは限らない。過去の判定には現在の障害物や経路を重ねない。全候補除外時の最長通過可能距離は、候補中の最大値。必要停止距離は現在の推定車速から計算した値で、実測の停止距離とは区別する。

Jetson の評価起動でも、既定の `/data/results/runs/vehicle/ftg.yaml` があれば低速走行と同じ設定を読み込む。評価時にこのファイルがない場合も、後輪軸高と停止モデルには下記の標準車両の値を使う。ほかの車体寸法や操舵角でシミュレーション値を使う場合は起動ログに表示する。別の評価用 YAML を明示した場合は ROS パラメータファイルとしてそのまま渡す。

### FTG で D455 の IR エミッターを切り替える

「自動走行」で FTG 評価・床面校正・FTG 低速走行を選ぶと、起動ごとに OFF（既定）・ON・交互 60 Hz・交互 90 Hz を選べる。対話端末でプロファイル名だけを指定した場合も同じ。launch 引数を渡すと選択を省略する。選択は `d455.yaml` に保存しない。

| FTG の指定 | 左右 IR と Depth の入力 | 左右 IR の選別 | Depth の選別 |
| --- | --- | --- | --- |
| `ftg_emitter:=false` / `true` | 既定 640×480 @ 30 Hz | 全フレーム | 全フレーム |
| `ftg_emitter:=alternating` | 640×480 @ 60 Hz | 消灯時、約 30 組/秒 | 点灯時、約 30 枚/秒 |
| 上記に `infra_profile:=640x480x90` を追加 | 640×480 @ 90 Hz | 消灯時、約 45 組/秒 | 点灯時、約 45 枚/秒 |

交互発光は試験機能。初回は Jetson と Notebook で使用中の処理と既存コンテナを終了し、それぞれのホストで `./scripts/dev.sh --build` を実行する。Jetson は続けて `./scripts/build.sh --packages-up-to atd_bringup`、Notebook はコンテナ内で `atd-web prepare` 後に Web を再起動する。

まず同じ場所に停車したまま、車両出力のない床面校正で比較する。切替前に Ctrl+C で終了する。

```bash
./scripts/bringup.sh ftg-floor-imu ftg_emitter:=alternating
./scripts/bringup.sh ftg-floor-imu ftg_emitter:=true
./scripts/bringup.sh ftg-floor-imu ftg_emitter:=false
```

- Notebook の「ライブ → 詳細・設定 → RealSense D455 → 交互発光」で確認する。上の表は選別前の SDK 入口、下の Hz は選別した組数・枚数を診断間隔で割った値。ROS の購読先で受け取った枚数は別途確認する。診断には既定の `diagnostics_period:=1.0` を使う。
- 履歴は右が最新。正常時は `010101…` または `101010…` で、直近区間の切替数が比較数に一致し、両方の Hz が入力の約半分になる。欠番 `-`、状態不明・重複 `?`、組内不一致 `X` の前後は比較しない。未完の組や番号のない入力は累計も見る。機器番号が戻ったまま遅着が増え続ける場合はカメラを再起動する。
- 「交互を確認」はメタデータの判定。平坦で模様の少ない床で、ON の方が左 IR の明暗差や Depth 有効率が大きくなるかを確認する。「走行モニター → FTG → 床＋IMU」で固定 ON 時の床断面とも比較する。照明・材質・露光にも左右される。傾向が逆なら実発光との対応を確認するまで走行には使わない。

「手動走行・地図用の記録」では D455 設定の「IR エミッター（今回のみ）」で OFF・ON・交互を選ぶ。固定 ON でも Depth の有効化と記録プロファイルは別に指定する。交互では左右 IR と Depth を 640×480 @ 60 Hz に上書きし、各 30 Hz を配信する。発光設定は保存しない。

```bash
./scripts/bringup.sh manual camera_emitter:=true
./scripts/bringup.sh manual camera_emitter:=false
```

`manual` / `d455` / `localization` / `autonomous` は既定 OFF。`camera_emitter:=alternating` で同じ選別を明示できる。`d455` 単独に Web bridge は含まれない。自己位置推定で確認する例は `./scripts/bringup.sh localization camera_emitter:=alternating infra_profile:=640x480x90`。交互発光で変わるのはセンサー供給であり、FTG と地図走行のプランナーはそれぞれ従来の構成を使う。左右 IR と Depth の撮影時刻は入力 1 フレーム分ずれる。両方を同時刻として扱わない。

### Depth 可視化と床の高さの確認

Jetson の「自動走行 → FTG評価＋Depth可視化」または `./scripts/bringup.sh ftg-depth` を使う。初回 RPM パルスを待っていても、新しい Depth と対応する CameraInfo、車体 TF がそろえば静止状態で確認できる。車速を仮定して経路を作る処理はない。低速走行も必要な場合は `ftg-drive-depth` を選ぶ。両者はそれぞれ `ftg` と `ftg-drive` に `ftg_depth_preview:=true` を付けた構成。通常起動の可視化用 Depth 転送は無効。

Notebook の「ライブ → 走行モニター → FTG」で表示を選ぶ。

- **2D スキャン** はカメラを起点に方位 0.5° ごとに、床上 12 mm 超から車高＋25 mm 以下の最近点を抽出する。最大 5 m。空白は未確認。車体基準の白点は後輪軸中央、黄点はカメラ。計画は元の Depth で行うため、間引いたスキャンと完全には一致しない。
- **3D 点群** は現在のフレームを車体基準で表示する。ドラッグで回転、±で拡大縮小。緑が設定床付近、橙が車高と余裕の範囲、青が上方、紫が床下。
- **Depth** は光軸方向の奥行きで色分けする。黒は欠測。× は元の判定点を投影した位置。元画像で確認した画素と間引き後の近傍画素の値は異なる場合がある。
- **床断面** は光学中心の左右各 30 cm にある点を前後方向に表示する。緑は設定床、破線は FTG の障害物候補の下限 +12 mm、黄は推定した床を光学中心の横位置で切った線。縦横の縮尺は異なる。

平坦で物のない床に通常の走行姿勢で停車し、複数フレームの値を確認する。設定光学中心高は後輪軸高と、後輪軸から Depth 光学中心までの TF の z 成分を足した値。床のずれが距離によらず正なら設定高が大きい可能性がある。前方ほど高くなる、または左右で変わる場合はカメラ取付角や床の傾きも確認する。光学中心直下の値は観測区間からの外挿。単一の観測から後輪軸高とカメラ取付高のどちらが原因かは区別できない。床の誤認、Depth 誤差、車体姿勢の影響があるため、実測値と照合する。自動補正や保存は行わない。

### 床面を Depth 単独と IMU 併用で比較する

初回は Jetson ホストで `./scripts/build.sh --packages-up-to atd_bringup` を実行する。Notebook コンテナで `atd-web prepare` 後に Web を再起動する。

- **Depth 単独**は従来の `./scripts/bringup.sh ftg-eye` で「床断面」を選ぶ。車速推定に使うジャイロの設定は変わらない。
- **両方式を比較**するには Jetson の「自動走行 → 床面校正 · Depth単独／Depth＋IMU 比較」または `./scripts/bringup.sh ftg-floor-imu` を使う。車両出力はない。D455 の加速度・ジャイロを別々に有効にする。カメラの保存設定は変更しない。ほかの FTG 構成でも `ftg_floor_imu:=true` を付けると Depth 可視化と IMU 観測を有効にする。

通常の装備で水平で平坦な床に4輪を接地し、前方約2 mを空けて停車する。壁は不要。Notebook の「ライブ → 走行モニター → FTG → 床＋IMU」で「5 秒間測定」を押す。初回 RPM 待ちでも測定できる。黄線は従来の Depth 単独推定、桃色の破線は IMU 併用推定。両方が成立した同じ Depth 時刻のフレームで光学中心高・前方と左への床傾斜の中央値と標準偏差を比較する。「床断面」で Depth 単独の5秒測定もできる。フレーム数は Web で観測した異なる Depth 時刻の数で、IMU の生サンプル数とは異なる。

「床断面」「床＋IMU」では経路の表示期限と独立して Depth の更新を確認する。新しい観測が1秒間届かなければ測定を中断し、時刻と数値を「最終観測」として保持する。更新待ちの間は測定を開始できず、補正も保存できない。経路の診断や調整には「FTG」タブを使う。

IMU 併用時は、重力に垂直な床を仮定して床の向きを定め、Depth から高さを求める。坂や段差、一定の加速、IMU の偏りがあると結果がずれる。回転・振動やデータ不足で推定を保留した場合は表示理由を確認する。傾斜値は車体座標で見た床の傾きで、カメラ取付角にそのまま加える値ではない。測定だけでは設定は変わらない。

5秒測定が完了したら「カメラ取付 TF」で適用中の値と補正案を見比べる。「床＋IMU」では Depth＋IMU を初期選択し、Depth 単独にも切り替えられる。後輪軸高、測定の再現性、傾斜の差を確認して「補正を車両設定に保存」を押す。静的 TF は停車した状態で bringup を再起動すると反映される。「車両設定」で適用済みを確認し、もう一度測定して床のずれを確認する。[補正対象と保存条件](vehicle_layout.md#床面測定からカメラ取付tfを補正する)

### FTG の孤立欠測と床面補正を評価する

Jetson の checkout でビルド後、同じ位置で下の2つを別々に起動して比較する。どちらも Pico への走行指令を出さない。表示を更新するには Notebook コンテナでも `atd-web prepare` の後に Web を再起動する。

```bash
./scripts/build.sh --packages-up-to atd_bringup
./scripts/bringup.sh ftg-depth
# Ctrl+C で評価を終了してから、同じ条件でフィルタを有効にする
./scripts/bringup.sh ftg-depth ftg_depth_filter:=true
```

`ftg_depth_filter` は試験用で既定は無効。可視化とは独立して経路判定を変更する。車速などがそろい計画が始まると「ライブ → 走行モニター → FTG」の「Jetson の経路判定」に孤立欠測の通過数、近傍の有効率、床面の採否、支持率と推定光学中心高が出る。床断面の白破線は計画フレームの Jetson 推定、黄線は間引き画像からの表示用推定。表示用のスキャンや点群は元の高さで色分けする。経路判定用フィルタは TF や車両校正ファイルを書き換えない。

平坦な床だけの場合と、箱や細い物を置いた場合で、近傍の手前の点や実際の障害物が残るかを確認する。欠測箇所に実際に物がないとは保証できず、薄い段差や広い台を床と誤認する可能性もある。実車の処理時間や見逃し率は未検証。[判定条件](../ros2_ws/src/atd_ftg/README.md#試験用の-depth-フィルタ)

### 高さ方向に集約したスキャンを試す

Jetson で `./scripts/build.sh --packages-up-to atd_bringup` を実行し、Notebook の Docker で `atd-web prepare` 後に Web を再起動する。Jetson の「自動走行 → FTG評価＋高さ集約スキャン」または次のコマンドで、車両への出力なしで比較できる。

```bash
./scripts/bringup.sh ftg-scan
```

`ftg-depth ftg_vertical_scan:=true` と同じ構成。近傍フィルタ・床推定を自動で有効にする。通常の起動設定と `ftg_depth_filter:=true` 単独の動作は変わらない。高さ集約は可視化とは独立した試験設定で、`ftg-drive` と `ftg-drive-depth` でも明示すれば経路判定に適用される。

「ライブ → 走行モニター → FTG → 2D スキャン」で Jetson の判定に使った最近障害物と高さ帯の有効率・補完回数・除外理由を確認する。車速待ちでは計画用スキャンがなく、間引き画像の参考表示になる。空白は走行可能な領域とは限らない。平坦な床、箱や細い障害物、広い欠測のそれぞれで確認する。[判定条件と診断](../ros2_ws/src/atd_ftg/README.md#単一フレームの高さ方向集約)

### 目線の高さで FTG を評価する

Jetson の「自動走行 → FTG評価＋目線スキャン」または次のコマンドを使う。Jetson のビルドと Notebook の Web 更新は上の高さ集約スキャンと同じ。

```bash
./scripts/bringup.sh ftg-eye
```

`ftg-depth ftg_eye_level:=true` と同じ構成。前方の視認確認と方位別の最近点、通路中央の推定を、光学中心の上下20 mmに限定する。取付角がある場合も車体座標で水平な帯を使う。低い障害物の実測点は車体干渉判定に残る。帯の外の欠測だけでは経路を棄却しないため、低い物体そのものが欠測すると見逃す可能性がある。目標の評価用で、Pico に走行指令は出さない。

同じ場所で `ftg-scan` と切り替え、「ライブ → 走行モニター → FTG」の通過候補数と高さ帯の有効率を比較する。「床断面」の紫色の帯で確認位置を、「2D スキャン」で目線の高さの最近点を、「FTG」で全高の干渉点を確認する。車速待ちの間は計画前なので目線帯の判定は表示されない。[判定の詳細](../ros2_ws/src/atd_ftg/README.md#目線スキャン)

### FTG のリアルタイム調整

初回は Jetson ホストで `./scripts/build.sh --packages-up-to atd_bringup` を実行し、FTG を起動し直す。Notebook コンテナで `atd-web prepare` 後に Web を再起動する。以降の調整では再ビルドも再起動も不要。

1. 初回はプロポ側で停車し、`ftg-eye` で「ライブ → 走行モニター → FTG → FTG 調整」を開く。走行用を含む各 FTG 構成でも使える。現行欄には Jetson がそのフレームに使用した値を表示する。
2. スライダーまたは数値欄で編集し「比較 20 秒」を押す。現在の経路は緑、比較案は紫破線。計画がある間、同じフレームで両設定の通過候補数、計画速度、通過距離を確認する。比較案は走行指令に使わない。比較中は最大 5 Hz で追加の経路計算が発生する。
3. 「RAM に適用」で5項目をまとめて反映する。走行用では次の計画から動作が変わる。まず停車状態で適用し、現行欄の更新を確認する。「適用前の値」「標準値」「保存値を読込」は編集欄に戻す操作で、反映には改めて「RAM に適用」を押す。「適用前の値」は画面を開いてから直前の1回分。
4. 「YAML 保存」は適用済みの設定だけを Jetson の `/data/results/runs/vehicle/ftg_tuning.yaml` へ保存する。次回の評価・走行で共通に読み込む。`ftg.yaml` や車両校正は変更しない。調整ファイルが不正な場合は起動エラーとなる。

| 調整項目 | 保存キー | 標準 | 設定範囲 |
|---|---|---:|---|
| 車体の左右に加える余裕（片側） | `side_mm` | 55 mm | 20〜120 mm |
| 車体の前後に加える余裕（各端） | `longitudinal_mm` | 55 mm | 35〜150 mm |
| 片壁を認識したときの目標距離 | `wall_mm` | 350 mm | 100〜600 mm |
| 経路候補数 | `candidates` | 21 本 | 21〜41 本の奇数 |
| 経路の確認間隔 | `step_mm` | 35 mm | 20〜35 mm、5 mm 刻み |

青枠は車体外形、橙破線は現行の判定範囲、赤丸は干渉した実測点。直進断面の観測幅は車体先端から 1.25 m までを 50 mm ごとに区切り、車両中心線の左右に観測点のある断面で最も狭い間隔を示す。左右がそろわなければ「未観測」。必要幅は車幅＋左右の余裕。旋回時の車体姿勢や欠測によっては、観測幅が必要幅を超えても通過できない。設定範囲は入力制約であり、実車で確認した安全範囲ではない。候補数の増加や確認間隔の短縮は計算負荷を増やす。

### FTG の低速走行

Jetson で `./scripts/build.sh --packages-up-to atd_bringup` の後、`./scripts/bringup.sh ftg-drive` を実行する。対話起動では目標車速 [m/s] と前進スロットル上限（正規化値）を入力する。非対話起動では `ftg_target_speed_mps:=値` と `ftg_throttle_max:=値` を両方指定する。入力範囲は速度が 0 超〜1 m/s、スロットル上限が 0.002〜1。上限は実機で確認した値を使う。0.002 刻みで切り下げた上限が `auto_drive.yaml` の発進下限（既定 0.032）を下回ると、走行ノードの起動を拒否する。

目線スキャンで走行する場合は「自動走行 → FTG低速走行＋目線スキャン」を選ぶ。コマンドからも同じ設定で起動できる。

```bash
./scripts/bringup.sh ftg-drive-eye
```

`ftg-drive-depth ftg_eye_level:=true` と同じ構成で、目標車速とスロットル上限の入力、車両校正、操作権切替は通常の低速走行と共通。Depth 可視化の転送を省く場合は `./scripts/bringup.sh ftg-drive ftg_eye_level:=true` を使う。通常の `ftg-drive` では YAML に `eye_level: true` が残っていても目線スキャンは有効にならない。

**低い障害物そのものが欠測すると、目線の帯が開けていても衝突するおそれがある。** 先に同じ場所で `ftg-eye` を使い、実際の障害物に対して目標速度がゼロになるか、ライブ画面で確認する。目標ゼロの確認と実車の停止距離の検証は別に行う。

`ftg_config` の既定は `/data/results/runs/vehicle/ftg.yaml`。`depth_ftg` の `ros__parameters` に実測の `wheelbase`、`vehicle_length`、`vehicle_width`、`rear_axle_to_rear`、`rear_axle_height`、`body_height` [m]、`steering_limit` [rad]、`speed_tau` [s]、`deceleration` [m/s²] を指定する。`auto_calibration_path` の既定は `/data/results/runs/vehicle/auto_drive.yaml` で、実測の `steering`、`brake_level`、`brake_hold_s` を読み込む。FTG 走行のスロットルは速度誤差の PI 制御で調整するため、前進 CH2 の変換表と速度 FF 表の導入は不要。実車での追従性と停止距離は測定が必要。

実測設定を別の場所に保存している場合は、起動時に `ftg_config:=コンテナ内の絶対パス` を指定する。初回は Jetson のコンテナ内で次のひな型をコピーする。

```bash
mkdir -p /data/results/runs/vehicle
cp --update=none /workspaces/atd/ros2_ws/src/atd_bringup/config/ftg.example.yaml /data/results/runs/vehicle/ftg.yaml
```

空欄の車体寸法5項目は、`vehicle_profile`（既定 `/data/results/runs/vehicle/layout.yaml`）に保存した実測値で補える。`vehicle_length`、`vehicle_width`、`rear_axle_to_rear` は、それぞれ `body_length`、`body_width`、`rear_overhang` に対応する。空欄の `steering_limit` は `auto_drive.yaml` にある左右の実測舵角のうち小さい側の絶対値を使う。`ftg.yaml` に記入した数値を優先する。

次の3項目はキーがない場合や `null` の場合に起動時に補う。既存の `ftg.yaml` は書き換えない。明示した 0、負数、不正な型は起動エラーになる。

| 項目 | 標準車両の既定値 | 根拠 |
|---|---:|---|
| `rear_axle_height` | 0.036 m | 2026年12月4日に測った路面から後輪軸中心までの高さ |
| `speed_tau` | 0.057 s | 低速域の速度減衰時定数。3試行の推定値の最大 |
| `deceleration` | 6.3 m/s² | 制動時の減速度の大きさ。3試行の推定値の最小 |

制動の2値は2026年12月11日の ESC 再校正前の VO 速度履歴から推定した。3試行の中で停止距離を長めに見積もる組合せを選んでいる。現在の路面・車両での停止距離の上限は未確認。走行前に同じ制動条件で確認し、条件の異なる車両では実測値を指定する。

プロポ側で起動し、Pico が最初の RPM パルスを検出して新しい車速が得られてから停車する。停止を確認して操作権スイッチを HOST 側に入れると、切替後の有効な進路・車速と Pico の中立がそろってから発進する。入力した目標速度と FTG が計算した速度の小さい方を目標とし、PI 制御の要求を入力上限まで緩やかに増やす。下限未満の間は中立を保ち、初回の前進出力は下限から始める。推定前進速度が 0.05 m/s を超えると発進下限から維持下限に切り替わる。未計測の車速は発進条件に使えない。

標準車両の CH5 は3段式。プロポ側（1300 µs 以下）で停車し、中央を経て HOST 側（1700 µs 以上）へ切り替える。中央で待っても、受信と電源が正常ならプロポ側を確認した記録は残る。中央から起動した場合や HOST から中央に戻した場合は、改めてプロポ側で停車を確認する。2段式で直接切り替える場合にも対応する。

Rev6 は中央または HOST 側の選択を約 100 ms かけて確定する。中央の確定前は直前の経路が残ることがある。中央は非常ブレーキとして使わない。`atd_ftg_drive` は中央と HOST 確認中には前進指令を出さない。HOST が確定すると進路・車速・中立の確認に進み、条件がそろえば発進する。

「再開するには操作権スイッチをプロポ側へ戻してください」が出たら、その直前のログで停止理由を確認する。車速や FTG 目標の欠落、目標速度が 0 以下の場合はそれぞれ理由を表示する。走行指令の送信中は約 1 秒ごとに FTG 目標、推定車速、スロットル指令、直近の Pico 報告 ESC 値を表示する。報告値は直前の指令より古いことがあり、実際の波形やモーターの回転を保証しない。

進路がなくなる、進路・車速の観測が 150 ms を超える、または車速が起動目標を 0.15 m/s 超過すると前進指令を解除する。新しい車速と Pico の報告で前進中と確認できる場合は校正済みの制動指令を使い、その後 HOST を解除する。再開時は操作権スイッチをプロポ側に戻し、停車して HOST に入れ直す。USB 断時は Pico 側の通信監視が HOST を解除する。

## DualSense で手動走行する

標準車両ではプロポの CH5 で操作権を切り替える。従来版の firmware は CH3 を使う。使用中の基板のチャンネルは、Notebook の「コントローラ → プロポ」で確認できる。操作権チャンネルはビルド設定で変更する。直進 PWM は [Pico の校正画面](#pico-の校正値を設定する) で変更する。

1. Jetson に Rev6 Pico を USB 接続し、Jetson ホストで `./scripts/bluetooth.sh` を実行して DualSense に接続する。初回は駆動輪を浮かせ、プロポの操作権スイッチ をプロポ側、スロットルを中立にする。[DualSense のペアリング手順](setup/jetson.md#dualsense)
2. Jetson ホストで上記の build 後、`./scripts/bringup.sh joy-drive` を実行する。初回の軸設定には Notebook の「コントローラ」で物理配置と「操作の役割」を保存し、全入力を離して「操作要求を再開」を使う。たとえば操舵は左スティック、スロットルは R2 から L2 を引く割り当てにできる。
3. 操作権スイッチ を Jetson 側に切り替え、Joy の操舵とスロットルを一度中立にする。運転許可ボタンを割り当てた場合は、中立のままボタンを押し、運転中は保持する。Jetson の端末で HOST の有効化を確認してから小さく操作し、左右と前進側の向きを確かめる。
4. 操作権スイッチ をプロポ側に戻すと、Pico が受信機の CH1・CH2 でサーボと ESC を直接駆動する。再び Jetson を選択したときや USB・Joy の再接続後は、新しい中立入力から再開する。制動から後退への中立操作は運転者が行う。

D455 も使う日は `./scripts/bringup.sh manual`、保存地図・速度比較を併用する日は `./scripts/bringup.sh localization joy_drive:=true`。D455 を使ってプロポ走行だけを観察する場合は `./scripts/bringup.sh manual joy_drive:=false`。制御用は CDC0（if00）、テレメトリ用は CDC1（if02）。複数の Pico を接続している場合は `pico_serial` で1台に絞る。ESC 手順試験へ移るときは走行の bringup を先に終了する。[基板の操作条件](../ros2_ws/src/atd_vehicle_interface/README.md#dualsense-手動走行)

Notebook の Docker 内で `atd-web` を起動し、[コントローラ](http://127.0.0.1:8766/#input) を開く。操作権スイッチ を切り替えると、スイッチの位置と現在の運転元を確認できる。Jetson 側に切り替えて Joy が中立になるのを待っている間は、運転元が待機になる。DualSense の操舵・スロットルは −1〜+1、Pico が報告したサーボ・ESC のパルス幅は µs で表示する。プロポ側で Joy を動かしても、運転元はプロポのままになる。走行後は「rosbag解析」でこれらの信号を振り返れる。[記録と時系列表示の手順](recording.md#手動走行を-notebook-で振り返る)

### 受信機なしで DualSense を使う

駆動輪を浮かせ、使用中の bringup を停止する。ESC/BEC と Pico の USB 給電を切ってから、Pico につながる受信機の S.BUS 信号線を外し、Pico を電源投入し直す。ESC の PWM 配線は維持し、試験時は ESC/BEC を給電する。Pico は一度でも S.BUS を検出した起動中は受信機なしの許可に戻らない。

`./scripts/bringup.sh joy-drive receiverless:=true` で起動する。「手動運転介入」にボタン（例 △）を設定して再開し、操舵・スロットルを中立にしてからボタンを押す。保持中だけ手動指令を送り、解放・Bluetooth 途絶では HOST 出力を解除する。通常の `joy-drive` は 操作権スイッチ の HOST 選択を使う。[Rev6 の受信機なしモード](../ros2_ws/src/atd_vehicle_interface/firmware/pico_rev6/README.md)

## D455 の TUI

```bash
./scripts/bringup.sh manual          # TUIで設定してからまとめ起動
./scripts/bringup.sh d455            # TUIで設定、D455・車体TFだけ起動
./scripts/bringup.sh --configure manual camera_serial:=SERIAL
./scripts/bringup.sh --dry-run manual # 実行予定と初期設定の確認。Notebookでも可
```

初期設定は次のとおり。保存済み設定がある場合はそれを編集する。

| ストリーム | 初期値 | TUIで変更する項目 |
| --- | --- | --- |
| Infra1 / Infra2 | 各 ON、640 × 480 @ 90 Hz、Y8 | 各ON／OFF、共通の解像度・FPS |
| RGB | ON、640 × 480 @ 30 Hz、RGB8 | OFF または解像度・FPS |
| Depth | OFF | OFF または解像度・FPS、Z16 |
| 加速度 | ON、200 Hz | OFF または対応Hz |
| ジャイロ | ON、400 Hz | OFF または対応Hz |

TUI は Jetson Docker 内の librealsense SDK で接続中の D455 を列挙し、選んだ機器が報告するモードを候補にする。複数台では serial を選択する。各候補の対応だけでなく、保存前・起動前にストリームの同時構成を SDK の `config.can_resolve` で検査する。要求した初期値や保存済み値が実機・firmware・USB接続で利用できなければ理由を表示して止まり、別のHzや解像度へ黙って変更しない。カメラを他の node / Viewer で使用したまま設定しない。

設定は `/data/results/runs/bringup/d455.yaml` に保存する。各ストリームは OFF にでき、無効にしたストリームのtopicは出ない。全OFFの直接起動ではSDK照会とdriver起動を省き、カメラ未接続でも車体TFなどを起動できる。IMUは既定で加速度・ジャイロの別topicを配信し、結合は行わない（`unite_imu_method=0`）。カメラの内部 static TF は RealSense driver が担当する。

`manual` では「記録プロファイル」で `mapping`、`calibration`、`inputs`、負荷比較用の `experiment_full` を選べる。選択は「保存して起動」でその回に適用する。Depth と IMU を収録するには `experiment_full` を選び、左右 IR、RGB、Depth、加速度、ジャイロを有効にする。[記録の起動と操作](recording.md#起動)

対応モードの列挙・同時構成検査の実装と、実カメラでの起動・実効FPS・画像欠落・IMU周期の確認は別である。TUI は実機のSDK応答が必要であり、`--dry-run` は TUI・SDK・ROS を実行しない。

## 引数と保存設定による直接起動

```bash
./scripts/bringup.sh --list
./scripts/bringup.sh input
./scripts/bringup.sh bridge
./scripts/bringup.sh manual camera_config:=/data/results/runs/bringup/d455.yaml
./scripts/bringup.sh d455 enable_color:=false enable_depth:=false
./scripts/bringup.sh d455 infra_profile:=640x480x90 accel_fps:=200 gyro_fps:=400
./scripts/bringup.sh manual pico_serial:=PICO_SERIAL
./scripts/bringup.sh manual vehicle_profile:=/data/results/runs/vehicle/layout.yaml
./scripts/bringup.sh --dry-run        # 従来どおりinputの実行予定
```

TTY で D455 profile を選び、launch引数を付けなかった場合に設定TUIへ進む。`name:=value` を付けた場合と非対話端末では、TUIを経由せず保存設定と上書き値で起動する。引数がある場合も `--configure` を付ければ TUI を開く。非対話では profile の明示が必要で、`--configure` は使えない。

主な D455 引数は `camera_config`、`camera_serial`、`enable_infra1` / `enable_infra2` / `enable_color` / `enable_depth` / `enable_accel` / `enable_gyro`、`infra_profile` / `color_profile` / `depth_profile`（`幅x高さxFPS`）、`accel_fps` / `gyro_fps`、`unite_imu_method`。`vehicle_config` / `vehicle_profile` は車体TF用。詳細は [atd_sensors](../ros2_ws/src/atd_sensors/README.md) と [atd_bringup](../ros2_ws/src/atd_bringup/README.md)を参照する。

`manual` は既存 `input` の引数も受ける。`profile`・`teleop_profile`・`rc_profile` が入力の永続設定、`joy_config`・`teleop_config`・`pico_config`・`rc_config` が各 node の起動設定、`config` がbridge設定。`pico_serial` / `pico_sensor_path` で Pico を選び、`teleop:=false` / `propo:=false` で各入力経路を除外する。`bridge` はbridge用の `config` と `vehicle_profile` を受ける。[bridge package](../ros2_ws/src/atd_web_bridge/README.md)

`d455` はbridgeを含まないため、UIから車体配置を編集する場合は別ターミナルで `bridge` を起動するか、`manual` を使う。`manual` はbridgeを1つだけ起動する。`input` / `bridge` と重複して起動しない。

`atd bringup d455` は `manual` と同じ component 起動経路を使い、D455 を `use_intra_process_comms=true` で車体 static TF と同じコンテナにロードする。カメラと車体TFのみを起動する。

### ROS component container の構成

センサーを使う通常の車載 bringup は、センサー処理用と操作入力用の2つの ROS component container を使う。各 component は型付きの対応経路で intra-process を有効にする。

| コンテナ | 主な component |
| --- | --- |
| センサー処理用 | D455、車体 static TF、Pico テレメトリ受信とプロポ役割処理、有効な RPM＋IMU EKF、プロファイルに応じて cuVSLAM・VGL または FTG |
| `atd_input_container` | Joy、Teleop、プロファイルで許可された DualSense の USB 駆動ノード。カメラを使わない `joy-drive` と `input` では Pico とプロポ役割処理もここに入る |

Pico と RPM＋IMU EKF のテレメトリ経路はセンサー側で完結する。操作入力側は各 component の executor を分け、DualSense 駆動ノードの指令購読は DDS の publisher GID を検査する。recorder、Web bridge、jtop、自動走行用の USB 出力ノードは独立したプロセスで起動する。

## rosbagの記録

`manual` は `recording_profile:=mapping`、`input` は `recording_profile:=inputs` が既定。車両モデル用のプロポ手動走行には `./scripts/bringup.sh manual recording_profile:=calibration` を使う。`recording:=false` でmanagerを除外し、`recording_config:=絶対パス` で独自YAMLを使える。保存先は `/data/record/rosbags/<bag_id>/`、形式はMCAP。開始処理・記録中・終了処理・保存確定をNotebook UIのコントローラ画面で観測できる。[ボタン割当と記録手順](recording.md)

`manual` の D455 は `use_intra_process_comms=true` で ROS component container にロードする。RPM＋IMU EKF を起動する場合は既存の車載 container を共有する。recorder は別プロセスで、左右 IR 画像の購読は `reliable`・深さ10、録画キャッシュは64 MiB が既定。録画 YAML と明示した起動引数で上書きできる。

Jetson の記録対応 profile（`manual`、`joy-drive`、`localization`、`autonomous`、`input`）は Isaac ROS の `/jtop` を既定で1つ起動する。CPU・GPU・温度・電力などを `/system/jetson/diagnostics` に配信し、全標準記録設定でこの topic を収録する。既定の設定周期は0.5秒で、`jtop_config:=絶対パス` で設定を切り替え、`jtop:=false` で配信を止められる。[jtop 設定](../ros2_ws/src/atd_bringup/config/jetson_stats.yaml)

## 車両の配置設定

`atd_vehicle_description` が `base_link`（後輪軸中央）から車軸・D455取付の static TF を発行する。Notebook UIの「車両設定」で mm / 度を入力し、Jetsonへ保存する。保存と適用は別で、TF node の再起動後に反映される。未計測値は補完しない。[測定・UI・TFの手順](vehicle_layout.md)

起動はフォアグラウンドで行い、終了は Ctrl+C。Docker の準備、ROS package の build、node 起動、設定保存、再起動による適用、実機確認はそれぞれ分けて扱う。

## profile の追加方針

日常の入口は `scripts/bringup.sh`、一覧は `scripts/lib/bringup.sh`、構成の組み合わせは `atd_bringup`、各 node の実装・launch・config は担当 package 内に置く。新しい profile は実装済みの launch・引数・対象ホストと対応させ、一覧・操作説明・起動テストを更新する。自律走行の profile は対応する実装に合わせて追加する。

## プロポ手動走行中に自己位置を確認する

1. Notebook で左右の Infra と車体 TF を記録した走行 A から cuVSLAM 地図と VGL 地図を作り、点群取得・HDMap 編集を行い、試したい Raceline・Centerline・Customline を生成して保存する。地図の車体フレームは後輪軸中心の `base_link` を使う。
2. 同じコースを別に走行した bag B を Notebook に転送する。Notebook Docker 内で初回・パッケージ更新時に `atd-build --packages-up-to atd_control atd_vehicle_calibration` を実行し、`atd-web` を起動する。[自己位置検証](http://127.0.0.1:8766/#localization)で地図と bag B を選んで検証を開始する。結果では Raceline と推定軌跡を重ね、喪失前後の観測地点、初期位置の確定時間、追跡時間率、末尾の状態を確認できる。CLI での再生・保存先は [検証 package](../ros2_ws/src/atd_localization/README.md) を参照。
3. Notebook の「データ転送」から同じ地図を Jetson に送る。VGL の export も転送し、その Jetson 用の TensorRT engine を準備する。D455 の左右 IR 解像度・optical frame と車体取付 TF は地図作成時に合わせる。[VGL のモデル転送・engine build](vgl_models.md)
4. Jetson ホストのリポジトリで実行する。既に `manual` で起動中の場合は先にその launch を終了する。

   ```bash
   ./scripts/build.sh --packages-up-to atd_bringup
   ./scripts/bringup.sh localization
   ```

   地図を直接指定する場合は `./scripts/bringup.sh localization map_id:=course_a`。現在の GPU に適合する engine が複数あるときは、地図に記録された build を優先する。選択を求められたときは、表示された候補を `engine_dir:=models/vgl/<asset>/engines/<target>/<build>` で指定する。左右 IR を有効にした保存済み D455 設定が使われる。運転にはプロポ・Pico の手動モードを使う。
5. Notebook Docker で `atd-web` を起動し、右上の「Jetson 接続設定」で SSH 接続先を確認して [ライブ画面](http://127.0.0.1:8766/#live)を開く。「Jetson の地図を表示」で基準ラインと実走軌跡、車両の向きを重ねて確認できる。車速は VO の車体前後速度 [m/s] で、後退は負。初期位置待ち・地図照合中・追跡中・追跡喪失・更新途絶を区別する。同じ ID でも cuVSLAM 地図や HDMap の版が異なる場合は重畳を保留する。再照合を確認できない場合は、プロポで停車し、この profile を起動し直して初期位置を確認する。

同じ `localization` 起動で `atd_planning` が後輪軸中心の姿勢を選んだラインへ投影する。プロポを手動側にして走行し、ライブ画面でライン上の前方軌道、横ずれ [m]、目標速度と推定速度 [m/s] を確認する。動かすのはプロポと Pico で、planner が配信するのは観測用の `/planning/status`。対話起動では地図の選択後、生成・保存済みの候補からラインを選べる。地図 ID を直接指定した場合の既定は Raceline。選んだラインが未生成なら前方軌道は無効になり、理由が表示される。

```bash
# Jetson ホスト。地図は起動時に選択
./scripts/bringup.sh localization line:=centerline
./scripts/bringup.sh localization line:=custom
```

別 bag の同じ走行を比較するには、Notebook の自己位置検証で走行結果を開き、基準ラインを選んで前方軌道を計算する。時刻スライダーと再生で、手動走行の姿勢に対応した計画を確認できる。各ラインの目標速度はそのラインの保存プロファイルから求める。[planner の仕様](../ros2_ws/src/atd_planning/README.md)

同じ画面で Pure Pursuit の目標点・先読み距離・目標曲率・等価前輪舵角を確認できる。Jetson のライブ計算は起動時に車両配置の実測ホイールベースを読み込む。未測定でも目標点・曲率を表示する。最小距離・先読み時間・最大距離は起動引数で指定する。以下は既定値で、長い先読みを指定すると planner の前方軌道も延びる。

```bash
./scripts/bringup.sh localization min_lookahead_m:=0.35 lookahead_time_s:=0.4 max_lookahead_m:=1.5
```

Notebook の別 bag 検証では同じ設定を画面で変更して、同じ時刻の結果を比較できる。この計算は保存済みの姿勢と速度を使う。実 bag から初めて軌跡を作る段階では、記録した D455 の左右画像・CameraInfo・TF を再生し、Notebook の GPU で cuVGL による初期姿勢候補と cuVSLAM による地図上の追跡を計算する。[Pure Pursuit の仕様](../ros2_ws/src/atd_control/README.md)

地図作成・モデル選択・別 bag の再生と Jetson での手動走行はそれぞれ個別に検証する。実機の GPU における初期化時間・追跡率・位置精度はまだ未計測。[NVIDIA cuVSLAM](https://nvidia-isaac-ros.github.io/v/release-5.0/repositories_and_packages/isaac_ros_visual_slam/isaac_ros_cuvslam/index.html)

同じ起動で `atd_speed_control` が FF＋PID の計算スロットル、プロポの CH2 raw、DualSense の正規化入力を時刻で照合する。Notebook の「車両校正」で速度比較に採用した表を「ライブ」から Jetson の観測に適用する。再起動時は `/data/results/runs/vehicle/throttle_feedforward.json` から復元する。`feedforward_path` で保存先を指定できる。ゲインを指定する例は `./scripts/bringup.sh localization speed_kp:=40.0 speed_ki:=8.0 speed_kd:=1.0`。この値は観測を始めるための仮設定で、実車の同定結果は FF 表に含まれる。[別 bag とライブの比較操作](../apps/web/README.md#速度制御を手動入力と比較する)

## 低速前進の自動走行

**走行前の準備**　Jetson で手動走行用の `localization` を使い、同じ車両・コースで追跡できることを確認する。後輪軸中心の車体座標、実測したカメラ取付姿勢とホイールベース、速度付きの保存済み Raceline・Centerline・Customline のいずれかを使う。

1. 手動走行の校正結果から採用した前進 FF 表を Jetson の `/data/results/runs/vehicle/throttle_feedforward.json` に配置する。速度上限と走りたい目標速度が校正範囲に入る表を使う。[速度 FF 表の準備](vehicle_calibration.md)
2. 操舵角とサーボ PWM、前進側のプロポ CH2 raw と ESC PWM、低速前進から一続きで止まれたブレーキ量と保持時間を測り、Jetson の `/data/results/runs/vehicle/auto_drive.yaml` に記入する。[校正ファイルの作り方](vehicle_calibration.md#7-低速自動走行用の出力を校正する)
3. Jetson ホストで既存の手動走行・ESC 試験を終了し、プロポの操作権スイッチ を手動側にして起動する。

   ```bash
   ./scripts/build.sh --packages-up-to atd_bringup
   ./scripts/bringup.sh autonomous
   ```

   対話画面で「地図走行 → プロポ」、記録プロファイル、地図、走行ラインを選ぶ。引数での指定例は `./scripts/bringup.sh autonomous joy_modes:=false map_id:=course_a line:=centerline max_speed_mps:=0.4`。未指定時は 5.0 m/s、設定可能な最大値は 10.0 m/s。前進 FF 表の校正範囲に 5.0 m/s が含まれない場合は、起動時に範囲内の値を明示する。走行に使う速度は実測した前進 FF 表とスロットル校正の範囲に合わせる。速度目標を FF＋PID の計算前に制限し、前進スロットルもこの速度に対応する校正範囲に制限する。

4. 追跡が成立して停車を確認したら 操作権スイッチ を Jetson 側に切り替える。切替後の同じ観測時刻・地図・追跡区間に対する自己位置、Pure Pursuit、FF＋PID の結果と、基板の中立出力がそろうと発進する。操作権スイッチ を手動側へ戻すと Pico 自身が受信機の CH1・CH2 に切り替える。Rev6 の手動側のスイッチ確定時間は 40 ms で、Jetson との往復を必要としない。
5. 追跡喪失・観測の期限切れ・過速度では前進指令を取り消す。直前に正の速度と Pico の前進出力を確認済みなら、計測したブレーキを一続きで送り、中立にして HOST 出力を解除する。前進を確認できない場合は直接中立にする。USB 断では Pico の通信監視が HOST 出力を解除する。追跡が戻った後は、停車して 操作権スイッチ を手動側から Jetson 側へ入れ直す。

### DualSense で手動介入・自動運転を切り替える

Notebook の「運転・記録操作の割り当て」で「手動運転介入」に △、「自動運転許可」に □ を割り当てる。スロットルは「R2 で前進・L2 で後退を割り当て」を押す。操舵も指定し、役割を保存・再読込して、全入力を離して操作要求を再開する。

`./scripts/bringup.sh autonomous` の対話画面で「地図走行 → DualSense」を選ぶ。`joy_modes:=true` の明示指定でも同じ設定になる。地図・ラインや速度上限も引数で指定できる。プロポから 操作権スイッチ を Jetson 側へ切り替えると待機し、停止付近（推定速度の絶対値が 0.05 m/s 以下）かつ操舵・スロットル中立で □ を新たに押すと、自動運転の許可条件を検査する。△ を押すと自動指令を解除し、Pico の HOST 待機と中立を確認してから、△を保持する間だけ DualSense で手動走行できる。△ を離すと HOST 出力を解除して待機し、停止付近で □ を押し直すまで自動には戻らない。操作権スイッチ をプロポ側へ戻すと Pico がプロポ操作へ切り替える。DualSense の途絶で自動停止に入った場合は 操作権スイッチ をプロポ側から入れ直し、改めて □ を押す。

非対話起動の既定はプロポ（`joy_modes:=false`）。どちらの設定でも CDC0 の出力担当は `atd_auto_drive` の1ノード。

走行中の調整は Notebook の「ライブ」→「Jetson（SSH）」→「走行設定」で行う。その地図に保存した速度付きライン、速度上限、先読みの最小距離・時間・最大距離、速度 PID の各ゲインをまとめて適用できる。実車の速度上限は前進 FF 表の校正域内かつ起動時の上限まで変更できる。保存済みラインの計画速度は変わらない。先読みの最大距離は起動時に確保した planner の前方軌道長までとなる。

[ライン編集](../apps/web/README.md#jetson-走行中のライン編集) では Jetson の起動地図を維持したまま形状・速度プロファイルを変更できる。初回更新では `PlanningStatus` の変更を含めて両ホストで `./scripts/build.sh --packages-up-to atd_bringup` を実行し、Notebook コンテナ内で `atd-web prepare` 後に Web を再起動する。旧版のノードと混在させない。

ライブの「設定上限」は現在の目標と前進出力に適用される。「過速度停止」は起動時の上限で、推定速度がこれを超えると停止を要求する。ライブで設定上限を下げても過速度判定は起動時の値を使う。

切替時、Jetson は新設定と同じ画像時刻に対応する自己位置・操舵・速度指令を待つ。走行中に指令がそろうまでの出力は中立とし、直前の有効な指令の期限を過ぎた場合は停止手順に入る。UI に表示される設定の読戻しと、planner が採用したラインは個別に確認できる。変更は今回の起動に適用される。

初回は駆動輪を浮かせて操舵方向・操作権スイッチ の復帰を確認する。接地後の低速試験では、追跡喪失時の実停止距離と後退に入らないことを確認する。Jetson Docker 内の `ros2 topic echo /vehicle/auto_drive/status` で許可状態、理由、制動中かどうか、基板報告の PWM を確認できる。記録時は同じ状態と `/localization/status`、`/planning/status`、`/control/status`、`/control/speed_status` が bag に入る。追跡喪失中の実停止を PWM だけから判定することはできない。

Notebook の Docker 内で `atd-web` を起動し、「ライブ」を開くと、操作権スイッチ と操作元、停止理由、目標・推定速度、USB で送った指令と Pico の報告 PWM を同じ時間軸で確認できる。[Notebook での見方](../apps/web/README.md#自動走行の指令と基板出力を比較する)

## Pico の校正値を設定する

初回は [v0.3.0-cal の UF2](../ros2_ws/src/atd_vehicle_interface/firmware/pico_rev6/README.md#書き込み) と、対応する ROS インターフェースを含む Jetson・Notebook の更新が必要。Jetson では `./scripts/build.sh --packages-up-to atd_bringup` の後に `./scripts/bringup.sh input` を起動する。受信機の測定と電源 OFF での書き込みは [車両校正](vehicle_calibration.md#収録前に-pwm-の基準を合わせる) を参照。変更後は走行用の CDC0 を開き直す。個々のパラメータの変更では再ビルドは不要。

## ESC 校正（TBLE-04SR）

Studio の「ESC 試験 → ESC 校正」では DualSense を使わず、Jetson の `esc-trial` から Pico の ESC 出力を切り替える。対象は [TBLE-04SR 取扱説明書のハイポイント設定](https://d7z22c0gz59ng.cloudfront.net/cms/japan/download/rcmanual/45070_1.pdf#page=2)。プロポ・受信機による HOST 許可と ESC 本体の SET 操作は必要。ESC が別機種の場合は使わない。

1. **最大出力を使うため、電源を切ってモーターのピニオンを外し、車体を固定する。** プロポを中立にして HOST を許可する。電源投入後は手を回転部から離す。
2. 更新後に Jetson ホストで `./scripts/build.sh --packages-up-to atd_bringup`、次に `./scripts/bringup.sh esc-trial` を実行する。既定の `start_source:=ui` を使う。Notebook でも Web を更新し、Studio で接続先を確認する。
3. 「校正手順を予約」を押す。予約だけでは出力しない。モニターで機種と駆動系の切り離しを確認し、中立で開始する。開始した画面を表示し続け、各段で Pico 報告の一致を確認してから本体を操作する。

| Pico の目標 | 操作と確認 | Jetson 側の上限 |
|---|---|---|
| 中立 1500 µs | SET を長押しし、赤点灯で離す。赤点滅を確認して画面で次へ進む | 60 秒 |
| 前進端（既定 1000 µs） | SET を押す。赤の 2 回点滅を確認して画面で次へ進む | 15 秒 |
| 制動端（既定 2000 µs） | SET を押す。消灯を確認し、すぐに画面で中立に戻す | 15 秒 |
| 中立 1500 µs | 中立の報告を照合し、HOST を解除する | 保持 0.5 秒 |

試験の開始前に Jetson が CDC0 の STATUS で両端を取得する。旧版の既知形式に限り標準端点を使う。取得失敗や範囲外の設定では開始しない。時間は ATD の試験設定。各段で確認しない限り次の端点には移らない。開始画面からの監視が 2.5 秒途絶えた場合、期限切れ、基板異常、中止時は Jetson が HOST 解除を要求する。画面を閉じても即時停止にはならない。LED が想定と異なる場合は画面の中止または Jetson の Ctrl-C で中止し、取扱説明書に従い最初からやり直す。プロポに操作権を戻すと手動入力が優先される。

完了表示は信号列の実行結果。基板報告は端子の波形、ESC への登録成功、モーターの静止を証明しない。校正後は中立と駆動の方向を確認し、従来の FF 表と制動特性は低速から再検証する。

## タミヤ ESC の手順試験

1. Jetson で Rev6 Pico・プロポ受信機・ESC を準備し、最初は駆動輪を浮かせる。プロポのスロットルを中立、操作権スイッチ を HOST 側にする。Jetson ホストで `./scripts/build.sh --packages-up-to atd_bringup` を実行し、対話端末で `./scripts/bringup.sh esc-trial` を起動する。制御用 USB CDC0 が複数見つかった場合は、使う機体の `port:=/dev/serial/by-id/…-if00` を指定する。
2. Notebook Docker で `atd-web` を起動し、Studio の右上にある「Jetson 接続設定」で SSH 接続先を設定する。「ESC 試験」で動作、出力の大きさ、保持時間を並べて予約する。ステアリングは試験中、中立に固定する。
3. Notebook の試験モニターで予約した手順を確認し、「試験を開始」を押す。初期例では前進 → 制動 → 停止確認 → 中立 → 後退 → 中立の順に出力する。「停止確認」では直前の負指令を保持する。実車の駆動輪が止まってから UI の「車両の停止を確認」を押す。設定時間内に確認できなければ試験を中止する。後退中に「前進」を置くと直接正の指令に切り替わる。
4. 試験中は UI でステップ、符号付き指令、基板報告の ESC パルス幅 [µs]、推定 ESC 状態を確認する。UI の中止は Jetson への要求。Jetson 端末の Ctrl-C でも試験を中止できる。プロポに切り替えると Pico が手動操作を引き継ぐ。試験終了時は HOST 出力を解除する。試験ごとの手順・結果は Jetson の `/data/results/runs/esc_trials/<id>.json`、時系列は同名の `.jsonl` に残る。

各手順は、保持時間内に Pico から指令と一致する新しい PWM 報告を受けて次へ進む。状態報告は 20 Hz のため、ごく短い指令は基板で出力されても観測できない場合がある。その場合は未確認として試験を終了し、時間を延長して後退へ移ることはない。

開始元の既定は `start_source:=ui`。Jetson が操作権と中立を確認して実行する。「車両の停止を確認」は、停止確認ステップで制動 PWM の新しい報告を確認したときに操作できる。端末で操作する場合は `start_source:=terminal` を指定し、Jetson 端末で試験 ID と `STOP` を入力する。

制動だけを試すときは「前進 → 制動 → 停止確認 → ニュートラル」。停止確認中も直前の制動を維持し、時間欄の値は確認の期限になる。停止確認を挟まずにニュートラルへ移ると、ESC 試験の手順上は停止未確認のままになる。後退は停止確認後のニュートラルに続けて指定する。UI は手順の不整合を予約前に該当行へ表示する。

既定の目視試験はカメラ・地図・Joy を使わない。実車の自己位置推定が別途稼働している場合は `./scripts/bringup.sh esc-trial stop_source:=localization` で速度による停止確認を選べる。D455・車両 TF と `atd_localization/localization.launch.py` を同じ Jetson で起動しておく。試験セッションが Web bridge を起動するため、同じポートの bridge は一つにする。停止推定には同じ追跡区間の新しい車体速度・ヨーレートを使う。駆動輪を浮かせた場合は車体が動かず、車輪だけが回転するため、停止確認は目視を選ぶ。

前進・制動・後退はユーザー指定の ESC 挙動に基づく推定。Rev6 の基板報告で確認できるのは操作経路と出力設定のパルス幅。実際の回転方向、制動力、ニュートラルの必要時間は対象のモータ・ESC で確認する。
