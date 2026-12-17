# Joy・プロポからの rosbag 記録

Jetson の `atd_recording` が Joy・プロポの操作イベントを受け取り、共通の rosbag2 recorder を開始・停止する。起動しただけでは録画しない。保存形式は MCAP、保存先はコンテナの `/data/record/rosbags/MM-DD/HH-mm/<bag名>/`。ホストでは setup で指定した record 保存先の `rosbags/` に対応する。

日付と時刻は記録開始時の日本時間。たとえば `rosbags/12-04/09-21/mapping_ir12-640x480-90Hz_rgb-640x480-30Hz_accel-200Hz_gyro-400Hz_pico/` に保存する。`ir12` は左右 IR、`pico` は基板のテレメトリ、`ekf` は RPM＋IMU オドメトリを表す。同じ分に同じ名前があれば `_02`、`_03` の順で保存する。

日本時間の **1月1日だけ**、日付フォルダに起動の目印を付ける。例は `rosbags/01-01_boot-a1b2c3d4e5f6/09-13/<bag名>/`。時刻未同期で1970年1月1日から始まるときも、実際の元日も対象。Linux の起動 ID 末尾12桁を用い、同一の起動中は録画ノードを再起動しても同じフォルダを使う。取得できない環境は `01-01_session-<録画ノードID>` で代替する。録画時のログと Web の Jetson 受信一覧に日付確認を表示する。ID は起動順や実際の日付を示さず、システム時計・メッセージ時刻も変更しない。

既存の `01-01` はそのまま残る。区別するときは、各 bag の先頭・末尾で `/vehicle/pico/telemetry` の `instance_id`、`board_us`、`rpm_edges`、受信時刻と基板稼働時間の差を照合する。接続 ID はノード再起動や再接続でも変わる。操作や校正の履歴も合わせて判断し、Notebook への転送日時を撮影日とみなさない。

名前には記録開始時に publisher が見えている記録対象と、D455 が返した解像度・設定 Hz が入る。設定値が取れなければそのセンサー名のみを付ける。実際の記録件数は metadata を確認する。転送画面では月日・時分の順にフォルダを開いて選ぶ。

## 起動

Jetson ホストのプロジェクト直下で実行する。

```bash
./scripts/build.sh --packages-up-to atd_bringup
./scripts/bringup.sh manual
```

`manual` は D455・車両TF・Joy・Pico受信・役割処理・記録待機・bridge を起動する。D455 の設定 TUI の「記録プロファイル」で録画設定を選び、「保存して起動」でその回に適用できる。`recording_config` を指定して `--configure` で開くと、指定した独自 YAML も選べる。Pico 内で完結するプロポの手動走行と、Jetson の記録処理は独立している。

| bringup | 記録の既定 | 用途 |
| --- | --- | --- |
| `joy-drive` | `inputs` | D455 を使わず、プロポと DualSense の切替・操作・Pico の出力を記録 |
| `autonomous`（地図走行） | `mapping` | 自己位置・計画・制御・車両状態とカメラ画像を記録 |
| `manual` | `mapping` | D455 の左右IRを使う地図用記録 |
| `input` | `inputs` | カメラを必要としない入力・基板状態の記録 |
| `d455` / `bridge` | managerなし | センサのみ／観測bridgeのみ |

```bash
./scripts/bringup.sh autonomous recording_profile:=inputs
./scripts/bringup.sh input
./scripts/bringup.sh manual recording_profile:=calibration
./scripts/bringup.sh manual recording_profile:=inputs
./scripts/bringup.sh manual recording:=false
./scripts/bringup.sh manual recording_config:=/absolute/path/recording.yaml
./scripts/bringup.sh manual recording_max_cache_bytes:=268435456
./scripts/bringup.sh --dry-run manual recording_profile:=mapping
```

地図走行の対話起動では操作方法の次に、その回の記録プロファイルを選ぶ。画像も残す場合は `mapping`、画像を省いて計画・制御や車両状態を残す場合は `inputs`、車両校正用は `calibration`、記録機能を起動しない場合は OFF を選ぶ。選択だけでは記録は始まらない。`recording_profile`、`recording_config`、`recording` のいずれかを引数で指定すると記録メニューを省略する。

`calibration` はプロポで手動走行して車両モデルを校正するための記録設定。左右の IR 画像と CameraInfo、静的 TF、分離した加速度・ジャイロ、Pico のテレメトリを必須にする。画像の記録は左右 IR に絞る。D455 の起動設定は別に選択できる。[車両校正用の走行と解析手順](vehicle_calibration.md)

D455 の[カメラ校正](camera_calibration.md)では「記録プロファイル」で `stereo_calib`（左右 IR）または `stereo_rgb_calib`（左右 IR と RGB）を選ぶ。選択した画像・CameraInfo と静的 TF が必須。従来の `calibration` は車両用。[ジャイロ校正](camera_calibration.md#ジャイロ校正) も行う場合は gyro を有効にし、走行の前後に数秒間停止して記録する。両カメラ校正プロファイルはジャイロと温度を含む `/diagnostics` を配信時に記録する。

### Pico テレメトリの配信キューを比較する

Pico テレメトリの配信側キュー深さは既定で 50。校正プロファイルの短時間試験では、深さ 50 で 2,067 件を記録し、同一接続内の連番欠落が 0 件だった。

比較する場合は、Jetson で `atd ros2-build --packages-up-to atd_bringup` を実行する。下のコマンドを1回ずつ起動し、同じ D455 設定、記録プロファイル、記録時間・走行条件で別々の bag を記録する。各回で bag の保存を確認してから bringup を終了する。変更する設定は Pico テレメトリの配信側キュー深さのみとする。

```bash
atd bringup manual recording_profile:=calibration pico_telemetry_qos_depth:=1
atd bringup manual recording_profile:=calibration pico_telemetry_qos_depth:=50
```

Notebook の Docker で `atd ros2-build --packages-up-to atd_vehicle_calibration` を実行し、ROS workspace を読み込んだ端末で比較する。引数には `metadata.yaml` と MCAP を含む bag ディレクトリを指定する。

```bash
ros2 run atd_vehicle_calibration compare_pico_bags "/data/record/rosbags/<深さ1のbag>" "/data/record/rosbags/<深さ50のbag>"
```

各 bag のメタデータに記録された配信深さ、同一 Pico 接続内の連番欠落率と欠落件数、最長の連続欠落、接続区間数が表示される。接続の切り替えは欠落率の集計から外す。出力を機械処理するときは `--json` を指定する。

同梱の全設定で、D455 の生の加速度・ジャイロと統合 IMU、RPM のエッジ数・周期を含む `/vehicle/pico/telemetry`、RPM＋IMU EKF の `/localization/rpm_imu/odom` を記録対象に含める。実際に入るのは配信されたデータ。EKF の odom は地図なしの `manual` でも、RPM 校正値、ジャイロ、取付 TF、回転パルスがそろうと収録できる。`mapping` と `inputs` は IMU を OFF にしても、各プロファイルの条件を満たせば記録できる。`calibration` は生の加速度・ジャイロと Pico テレメトリ、`experiment_full` は生の加速度・ジャイロ、`ndt_replay` は EKF odom をそれぞれ必須とする。記録後は `ros2 bag info <bagディレクトリ>` で件数を確認する。

`recording:=false` は manager の起動を除外する。`recording_config` はコンテナ内の独自 ROS parameter YAML の絶対パス。設定ファイルは [atd_recording/config](../ros2_ws/src/atd_recording/config/) を基に作り、対象topic・保存先・空き容量等を起動時に指定する。記録は明示したtopicを対象にする。

`recording_max_cache_bytes` は rosbag2 キャッシュの起動時上限をバイト単位で指定する。許容範囲は 1〜1,073,741,824 バイト。指定すると YAML の `max_cache_bytes` より優先される。省略時は YAML の値を使い、未設定なら 64 MiB。256 MiB は `268435456`、512 MiB は `536870912`。適用値は Jetson のコンテナ内で `ros2 param get /atd_recording_node max_cache_bytes` により確認できる。

`inputs`、`mapping`、`calibration` は `/system/jetson/diagnostics`（`diagnostic_msgs/msg/DiagnosticArray`）を配信中なら既定で記録する。診断は任意 topic なので、`jtop:=false` や診断ノードの停止中も、通常の記録条件を満たせば保存できる。記録後は `ros2 bag info <bagディレクトリ>` で診断 topic の件数を確認できる。

## ボタンの割当て

Notebook の Docker 内で `atd-web` を起動し、Notebook の Chrome で `http://127.0.0.1:8766` を開く。Jetson の SSH 接続先を設定し、「コントローラ」画面を使う。

**Joy** は物理配置を保存・反映した後、「操作の役割」で「記録開始」「記録停止」に別々のボタンを割り当てる。設定開始 → 保存 → 再読込 → 入力をすべて離して操作要求を再開、の順に行う。記録ボタンだけの役割設定も利用でき、運転用の操舵・スロットル軸が未設定なら運転要求は無効のままになる。初期のボタン割当ては未設定で、R1等を固定しない。

**プロポ** は「プロポ」の記録役割をCH3〜CH16 のうち、操作権に使うチャンネル（標準車両では CH5）を除いて割り当てる。設定開始 → 保存 → 再読込 → イベント出力再開、を完了する。通常は安定した低側→高側で開始、高側→低側で停止となり、反転設定で入れ替えられる。開始と停止は同じCHを使う。CH1 は操舵、CH2 はスロットルに使用する。

再接続時や設定反映時に押されたままのボタン・保持中のスイッチ位置から、記録開始を合成しない。設定を再開した後、改めて操作する。

Joy とプロポは同じ記録セッションを操作する。Joy で開始した記録をプロポで停止することもできる。開始要求の重複で別のbagを同時に作らず、停止処理中の開始要求は保留せず拒否する。

### プロポで記録メモを付ける

ATD Studio の「コントローラ → プロポ・Pico」で「記録メモ」に空きCHを割り当てる。例えば CH7 を使う場合、送信機では押している間だけ高側、離すと低側に戻るようにする。押している間に低側を送るボタンでは ATD Studio 側の反転を設定する。保存・再読込・操作要求の再開を行う。押すたびに位置が切り替わる方式では、高側に切り替えてからの保持時間が長押しの判定対象になる。

収録中に押すと、押し始めた時刻が `/rc/events` に入る。1秒保持すると同じメモに長押しが付く。押下と解放はどちらも設定した確認時間以上、同じ位置を保つ必要がある。独自の録画設定を使う場合は記録先の `topics` に `/rc/events` を含める。

転送した bag を「rosbag解析 → 時系列を読み出す」で開き、「記録メモへ移動」で押下時刻へ移動する。450 ms 以下の間隔で続いた押下は1件のメモとして回数を表示する。長押しは独立した1件になり、合計押下数にも1回として入る。

## 状態と保存完了

UI の「rosbag 記録」は両入力タブに共通の観測表示で、開始・停止の操作受付と、recorder の実行状態・保存結果を分けて表示する。

| 状態 | 意味 |
| --- | --- |
| 待機中 | manager が待機している |
| 記録を開始中 | 必要なtopicや保存先を確認し、recorderを開いている |
| 記録中 | recorderの開始処理が完了した |
| 記録を終了処理中 | 停止・flush・metadataの確定を待っている |
| 記録エラー | 開始・継続・終了確認に失敗した。説明と前回結果を確認する |

「保存確定」は停止処理だけでなく、metadataと参照するMCAP・必要なtopicの記録結果を確認した後に表示する。元のbagは失敗時も保持し、自動削除・上書きしない。記録中のボタン要求は、停止後も「前回の終了結果」と区別して表示する。

`mapping` は左右IR画像・左右CameraInfo等の必須入力を検査する。InfraをOFFにした場合や必要なpublisherがない場合は、その理由で開始に失敗する。カメラ不要の入力診断には `inputs` を選ぶ。実際の一覧・QoS・制限値は [packageのREADME](../ros2_ws/src/atd_recording/README.md) と設定ファイルを参照する。

UI・SSHが切れても記録の停止操作は送らない。通信断・状態未受信・古い状態は「停止済み」と補完せず、現在の状態を未確認として表示する。Jetson上の入力操作で停止し、再接続して結果を確認する。

## 手動走行を Notebook で振り返る

1. Jetson の ATD コンテナを起動し、ホストで `./scripts/build.sh --packages-up-to atd_bringup` を実行する。カメラを使わない走行は `./scripts/bringup.sh joy-drive`、D455 も使う走行は `./scripts/bringup.sh manual` で起動する。割り当てたボタンで記録を開始・停止し、保存確定を確認する。
2. Notebook の Docker 内で初回・更新時に `atd-build --packages-up-to atd_web_bridge` を実行し、`atd-web` を起動する。「データ転送」で停止済みの bag を受信する。すでに Notebook の `/data/record/rosbags/` にある bag も選択できる。
3. 「rosbag解析」で bag を選び、「時系列を読み出す」を押す。グラフをクリックすると、同じ時刻の操作権スイッチの位置、実際の操作元、正規化した操舵・スロットル（−1〜+1）、サーボ・ESC のパルス幅（µs）が並ぶ。「再生」で切替を追ったり、秒数を指定して移動したりできる。読み込みは Notebook 内で完結し、次回は抽出済みの結果を開ける。解析処理の更新後は、以前に開いた bag でも「時系列を読み出す」で新しい結果を作成する。[rosbag解析を開く](http://127.0.0.1:8766/#bag-analysis)

全標準記録プロファイルが次の topic を対象にする。追加した基板報告を受け取るには、走行中に `atd_joy_drive` を含む bringup を起動する。

| 記録する topic | 時系列で確認できること |
| --- | --- |
| `/teleop/command` | 割り当て後の DualSense の操舵・スロットル。プロポ走行中も Joy 側の有効な操作入力を表示する |
| `/rc/events` | プロポの記録メモ。押下時刻・連続した押下の回数・長押しを表示する |
| `/vehicle/joy_drive/status` | Pico が制御ポート CDC0 で報告した操作権スイッチのパルス幅・出力経路・サーボ／ESC の PWM、および Jetson の Joy 送信状態 |
| `/vehicle/pico/telemetry` | プロポが操作元だった区間の CH2 スロットル（S.BUS raw）。CDC1 だけの区間では基板の操作経路を表示。操作権の raw 値は同じ基板・接続セッションのチャンネル設定を確認できた場合に表示 |
| `/vehicle/pico/status` | 基板の識別情報と操作権チャンネル。CDC1 のどのチャンネルを表示するかを照合する |
| `/localization/status` | 走行中に VSLAM を起動した場合の、追跡中の車体前後速度（m/s） |
| `/camera/camera/accel/sample`、`/camera/camera/imu`、`/tf_static` | センサ位置での前後加速度（m/s²）。記録済みの取付姿勢で加速度を車体の前方へ投影する |

共通軸の 0 秒は bag の記録開始時刻。Joy は元入力の時刻、Pico は Jetson が基板報告を受けた時刻を使う。同じ基板報告に対して後から Joy 送信の解除が通知されたときは、その通知を記録した時点から操作元を更新する。

操作権スイッチの位置と実際の操作元には別の行を使う。操作権スイッチが Jetson 側であっても、基板の HOST 経路と Joy 送信がそろった区間だけが DualSense になる。電源異常でパルスが無効の区間や報告が途切れた区間は PWM を欠測にする。制御ポートの報告を含まない旧 bag では保存されている系列だけを表示する。

### 減速・停止付近・後退を確認する

1. 後処理する走行は Jetson で `./scripts/bringup.sh manual` を起動する。既定の `mapping` 記録を使い、D455 の左右 IR と加速度を有効にする。車両配置にカメラの取付姿勢を設定し、`base_link` から両光学フレーム・加速度フレームまでの静的 TF を一緒に記録する。車両校正も行う日は `manual recording_profile:=calibration` で同じ確認ができる。
2. Notebook の「rosbag解析」で bag を読み出し、「VSLAM 速度の出典」を確認する。記録済み速度がある場合はそれを既定とする。同じ bag の車両校正、自己位置検証、連続 VO 軌跡も選べる。ステレオ記録から新しく求める場合は「ステレオから VSLAM 速度を生成」を押す。Notebook の GPU で SLAM の平面拘束 `cfg_planar=true` を指定してオフライン処理を実行し、保存された連続 VO から車体の前後速度を計算する。処理状態とログは同じ画面で確認できる。生成した軌跡と cuVSLAM 地図は Notebook の `/data/results/maps/drive-vo-<ID>/` に保存され、次回から再利用できる。
3. 「速度の切替へ移動」で「後退に移行」→「次の切替」を選ぶ。直前に停止付近を確認できた場合は「直前の停止付近へ」で戻る。速度の絶対値が下がる区間をグラフでたどり、同じカーソルで操作元のスロットル、ESC の PWM、IMU の値を比較する。

速度は後輪軸中心の前方を正とする。表示上の「停止付近」は `|v| ≤ 0.05 m/s`。切替一覧は同じ推定区間で次の状態が 0.15 秒続いたことを確認し、その区間の始まりを示す。追跡喪失を挟む前進と後退は別の観測区間になる。この目安で機械的な完全停止や ESC の内部モードを断定することはできない。

IMU の表示は、センサ位置で測った比力を車体前方へ投影した値。重力と取付位置による回転成分を含み、車体が傾くと停車中にも値が出る。速度の符号と変化を合わせて読む。古い bag も、保存済みの各信号と出典が一致する後処理結果から表示できる。速度または IMU が欠けた区間はグラフを空白にする。

## 終了と実機での確認

録画を止め、「保存確定」とbag保存先を確認してから bringup を終了する。managerの通常終了時も記録の終了処理を行うが、強制終了・電源断まで正常保存を保証するものではない。終了処理を確認できなかったbagは保持し、後から中身を調べる。

Jetson の Docker 内で、実際に表示された保存先を指定する。

```bash
ros2 topic echo /recording/status --once
ros2 bag info /data/record/rosbags/MM-DD/HH-mm/<bag名>
```

最初は短い記録で、Joy開始→プロポ停止、その逆、同じボタンの再押下、必須ストリーム不足、通常終了を確認する。地図用bagでは左右画像の件数・stampの対応・欠落、CameraInfoと `/tf_static` の内容を別に検査する。「保存確定」はカメラの実効FPSや地図作成の成功を保証しない。

ホスト上の状態機械・設定・API・UIの検証と、ROS build/install・実デバイスからのイベント・MCAP書込み・実カメラの欠落検証は分けて扱う。

## D455 の録画トピックとキャッシュ容量の比較

Jetson で停止状態の車両を使い、トピック構成 2 種類とキャッシュ 64・256・512 MiB の全 6 条件を比較する。録画時間は各回 3 分を目安に揃え、同じ保存先、USB 接続、電力モード、D455 のストリーム設定で実施する。まず 64 MiB で左右差を再現できるか確認し、差が出た条件は順番を変えて再試行する。

変更を反映したら、Jetson で `atd ros2-build --packages-up-to atd_bringup`、Notebook で `atd ros2-build --packages-up-to atd_web_bridge` と `atd web prepare` を行う。稼働中の Notebook Web を再起動して、新しいステレオ診断を使う。

| `mode` | bag の記録対象 |
| --- | --- |
| `limited` | 左右 IR と CameraInfo、`/tf`・`/tf_static`、D455・Jetson の診断。IMU・RPM・EKF odom は配信時に収録 |
| `full` | limited の全対象に RGB、Depth と各 CameraInfo を追加。生の加速度・ジャイロも必須 |

両条件で RGB・Depth・IMU の配信を有効にする。これで録画対象を絞る効果を比較できる。D455 が全ストリーム同時構成を受け付けない場合は、対応するモードを選んで両条件に適用し、IR の実設定 FPS を控える。カメラ側も OFF にした場合の効果は別の試行として測る。Jetson 負荷解析に必要な jtop は既定の有効状態で使う。

### 6 条件を連続実行

既存の bringup を終了し、停車状態で Jetson ホストから実行する。試験中は Jetson の走行指令と Joy・プロポの操作イベント生成を無効にする。この自動試験では Pico 受信も無効なので、RPM と EKF odom は配信されない。スクリプトが録画開始・停止を要求し、各条件でストリーム準備、キャッシュ適用値、保存結果を確認してから次へ進む。

```bash
atd python ros run -- python /workspaces/atd/scripts/tools/recording_cache_experiment.py
```

実行順は limited 64 → full 64 → limited 256 → full 256 → limited 512 → full 512。録画は既定で各 180 秒、ストリーム準備後の待機は各 10 秒。短い動作確認には末尾に `--seconds 15`、起動コマンドの確認には `--dry-run` を付ける。エラー時は以降の試行を止める。ログは `logs/recording-ab/<実行ID>/` に保存し、`results.jsonl` で成功済み bag のパス・件数・メモリ集計を確認できる。左右 IR の時系列は別途 Notebook のステレオ欠落診断で確認する。

### 手動で 1 条件ずつ実行

Jetson ホストで `mode` と `mib` を切り替えて実行し、各試行の bag 保存先を控える。停止操作と保存確定の後で bringup を終了する。

```bash
mode=limited                        # limited または full
mib=64                              # 64 / 256 / 512
mkdir -p logs/recording-ab
run="logs/recording-ab/${mode}-${mib}-$(TZ=Asia/Tokyo date +%Y-%m-%d_%H-%M-%S)"
set -o pipefail
atd bringup manual \
  enable_infra1:=true enable_infra2:=true enable_color:=true enable_depth:=true \
  enable_accel:=true enable_gyro:=true \
  recording_config:="/workspaces/atd/ros2_ws/src/atd_recording/config/experiment_${mode}.yaml" \
  recording_max_cache_bytes:="$((mib * 1024 * 1024))" 2>&1 | tee "${run}.log"
```

別の Jetson ホスト端末で、録画前から保存確定後まで 0.5 秒周期でメモリを採る。各試行で対応するログ名を使い、保存確定後に Ctrl-C で止める。このログは bag の外に残るため、保存処理中や bag が保存できなかった試行も確認できる。

```bash
mkdir -p logs/recording-ab
memory_log="logs/recording-ab/limited-64-$(TZ=Asia/Tokyo date +%Y-%m-%d_%H-%M-%S)-memory.tsv"
(
  printf 'unix_s\ttotal_kib\tavailable_kib\tswap_used_kib\n'
  while :; do
    awk -v now="$(date +%s.%N)" '
      $1 == "MemTotal:" { total = $2 }
      $1 == "MemAvailable:" { available = $2 }
      $1 == "SwapTotal:" { swap = $2 }
      $1 == "SwapFree:" { free = $2 }
      END { printf "%s\t%d\t%d\t%d\n", now, total, available, swap - free }
    ' /proc/meminfo
    sleep 0.5
  done
) | tee "$memory_log"
```

収録後は同じ端末で実測した最小空き容量とスワップの増加を集計できる。

```bash
awk 'NR == 2 { min = $3; initial_swap = $4 }
     NR > 1 {
       if ($3 < min) min = $3
       if ($2 - $3 > peak) peak = $2 - $3
       if ($4 - initial_swap > swap_growth) swap_growth = $4 - initial_swap
     }
     END {
       if (NR < 2) exit 1
       printf "min_available=%.2f GiB  peak_used=%.2f GiB  peak_swap_growth=%.2f MiB\n",
              min / 1048576, peak / 1048576, swap_growth / 1024
     }' "$memory_log"
```

- **RAM** は `MemAvailable` の最小値、`MemTotal - MemAvailable` の最大値、スワップ増加、保存確定の成否を比較する。実機の `MemTotal` に対して余裕があるかを判定する。Notebook の「Jetson 負荷解析」でも録画中の RAM 使用率の推移を見られる。
- **左右 IR** は Notebook の「ステレオ欠落診断」で実設定 FPS を入力する。全体のペア成立数、左のみ（右が未対応）、右のみ（左が未対応）に加え、同じ長さの序盤・中盤・終盤で比較する。推定ペア欠落は成立ペア間の時刻差による推定で、片側のみの件数と重複する。前後の録画端は片側のみの件数に含まれる。
- **キャッシュの効果** は、同じトピック構成で容量を変えたときのステレオ診断と、bringup 終了ログの `Cache buffers lost messages per topic` を照合する。トピックを絞る効果は同じ容量同士で比較する。`ros2 bag info` で全試行の診断 topic と full の追加ストリームに実際の記録があることも確認する。

### 左右 IR が落ちる区間を比較

Jetson の既存コンテナを停止し、ホストで `atd dev --build` を実行する。RealSense driver に ROS 画像配信完了カウンタを追加した Docker イメージが必要になる。続けて `atd ros2-build --packages-select atd_recording` で recorder 側を更新する。

```bash
atd python ros run -- python /workspaces/atd/scripts/tools/recording_cache_experiment.py \
  --cache-mib 64 --seconds 60

# <実行ID> は上のコマンドが表示した実験ログのディレクトリ名
atd python ros run -- python /workspaces/atd/scripts/tools/compare_stereo_recording.py \
  "/workspaces/atd/logs/recording-ab/<実行ID>"
```

D455 driver は生の左右 IR の `publish()` が戻った時点で加算し、既存の `/diagnostics` に出す。試験 YAML では、recorder の既存購読から writer に到達した左右 IR の受信時刻を、キャッシュへ投入する前に採る。録画停止後に bag 内の `stereo_recorder_receives.tsv` に保存する。画像購読の追加や収録中のトレース書き込みはない。

比較結果は左右別の SDK 到達、ROS 配信、recorder 受信、MCAP 保存と、各段の差を出す。診断の最初と最後の受信時刻を区間境界とし、診断と画像の伝達時間差で境界付近の数枚はずれることがある。旧 bag には新しいカウンタと受信トレースがないため、計測変更後にこの2条件を再録画する。

### 左右 IR の購読キュー深さを比較

配信完了カウンタ付きの D455 イメージを使用中なら、Jetson の ATD コンテナ内で次の ROS パッケージを更新する。

```bash
atd ros2-build --packages-select atd_recording atd_web_bridge atd_bringup

atd python ros run -- python /workspaces/atd/scripts/tools/recording_cache_experiment.py \
  --cache-mib 64 --ir-queue-depth 10 50 --seconds 60

atd python ros run -- python /workspaces/atd/scripts/tools/compare_stereo_recording.py \
  "/workspaces/atd/logs/recording-ab/<実行ID>"
```

実行順は limited 深さ10、full 深さ10、limited 深さ50、full 深さ50。各試行のキャッシュ値と左右 IR の購読深さを recorder 起動後に照会し、結果に残す。比較では同じ記録構成で `publish_to_recorder / ros_published` を見る。受信から MCAP 保存までの差とメモリ使用量も併せて確認する。

単独の bringup では `recording_stereo_ir_queue_depth:=10` または `50` を指定する。起動引数は録画 YAML の `stereo_ir_queue_depth` より優先し、双方を省略すると10。対象は `best_effort_topics` に含まれる左右の `image_rect_raw` 購読で、履歴は `keep_last`、耐久性は `volatile` を使う。

### 左右 IR の購読信頼性を比較

配信完了カウンタ付きの D455 イメージを使う。Jetson の ATD コンテナ内で次を実行する。

```bash
atd ros2-build --packages-select atd_recording atd_web_bridge atd_bringup

atd python ros run -- python /workspaces/atd/scripts/tools/recording_cache_experiment.py \
  --cache-mib 64 --ir-queue-depth 10 --ir-reliability best_effort reliable --seconds 60

atd python ros run -- python /workspaces/atd/scripts/tools/compare_stereo_recording.py \
  "/workspaces/atd/logs/recording-ab/<実行ID>"
```

実行順は limited・best_effort、full・best_effort、limited・reliable、full・reliable。全条件で D455 の左右 IR publisher が `reliable` を提供していることを録画開始前に確認する。実験中に publisher の設定は変更せず、対象 recorder の購読信頼性を切り替える。片方でも `reliable` が確認できなければ、その試行の録画を開始せず終了する。

単独起動では `recording_stereo_ir_reliability:=best_effort` または `reliable` を指定できる。起動引数は YAML の `stereo_ir_reliability` より優先する。双方を省略すると `manual` は `reliable`、録画 package 単独起動などでは `best_effort`。対象は `best_effort_topics` のうち左右 IR 画像のみ。比較では右 IR の `publish_to_recorder / ros_published` と併せて、SDK 到達・ROS 配信の件数や記録区間を確認する。

### D455 と recorder のプロセス配置を比較

配信完了カウンタ付きのイメージを使用し、Jetson の ATD コンテナ内で ROS パッケージを更新して実行する。

```bash
atd ros2-build --packages-select atd_recording atd_web_bridge atd_bringup

atd python ros run -- python /workspaces/atd/scripts/tools/recording_cache_experiment.py \
  --cache-mib 64 --ir-queue-depth 10 --ir-reliability reliable \
  --recorder-placement separate shared --seconds 60

atd python ros run -- python /workspaces/atd/scripts/tools/compare_stereo_recording.py \
  "/workspaces/atd/logs/recording-ab/<実行ID>"
```

実行順は separate の limited・full、shared の limited・full。どちらも D455 を同じ設定の ROS component container にロードする。通常の `manual` と試験スクリプトの配置の既定は separate で、recorder を独立実行する。shared は同じ container に `RecordingManager` をロードする。録画開始前に container のノード一覧を照会して配置を確認する。既存 recorder の汎用購読と書き込み経路を使用する。

比較結果の `infra1/infra2.publish_to_recorder_loss_pct` は配信完了数に対する不足率。 `stereo.pairs_per_second` は同じ受信時刻区間に保存された左右 IR を画像の `header.stamp` で対応付け、成立ペア数を区間秒数で割った値。対応の許容差は D455 が報告する IR の公称周期の1/4。単独の `atd bringup manual` でも `recording_placement:=separate` または `shared` を指定できる。
