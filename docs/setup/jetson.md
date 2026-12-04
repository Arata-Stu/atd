# Jetson Orin Nano のセットアップ

Jetson Orin Nano 8GB（`aarch64` / `arm64`）に JetPack 7.2 を導入し、初回ログインとネットワーク接続を済ませた状態から ATD を準備する。
共通操作は [セットアップ入口](README.md)、PC は [ノート PC 手順](pc.md)を参照する。
JetPack のフラッシュ・OS 移行はこのスクリプトの対象外である。[NVIDIA 公式 Quick Start](https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/latest/quick_start.html)

## 1. JetPack・SSD の確認

通常のログインユーザーでプロジェクト直下から診断する。

```bash
./scripts/setup.sh --action check
```

Jetson / Tegra の機種・BSP マーカー、Ubuntu、GPU・Docker・CLI、保存先の空き容量を確認する。
CPU が arm64 という理由だけで Jetson と扱う構成にはしない。
必要な場合だけ `--host jetson` で手動上書きする。

未設定時の記録先・結果先は実際の clone 配下の `data/record`・`data/results`。標準 clone 位置 `~/workspaces/atd` なら `~/workspaces/atd/data/{record,results}` を使い、Git 管理対象外の永続資産として保持する。1TB SSD 上で使う場合は、その filesystem がホストで mount 済みであることを確認する。
setup はディスクの初期化、パーティション変更、root filesystem の移行をしない。
記録先・解析結果先はそれぞれ存在し、通常ユーザーが読書きできることを確認する。

GPU driver や JetPack SDK の不足は、導入済み BSP に対応する NVIDIA の手順で補う。
PC 向け GPU driver の導入手順で Jetson の driver を置き換えない。

## 2. ホスト準備と Docker

```bash
./scripts/setup.sh
```

メニューから tools、Docker、NVIDIA runtime、apt 版 Isaac ROS CLI、保存先、workspace を準備する。
JetPack に Docker / Toolkit が含まれていて利用できる場合は、既存導入を使う。
CLI の apt repository は `release-5.0` / `noble-jetpack` を使用する。ホストに ROS や librealsense を重複導入しない。[Isaac ROS 公式手順](https://nvidia-isaac-ros.github.io/v/release-5.0/getting_started/index.html#configure-isaac-ros-apt-repository)

docker グループへの追加は、実行中の setup や親シェルには即時反映されない。SSH の再接続や再ログイン後、必要な段階から再実行する。
runtime の設定変更で Docker の再起動が必要な場合は、既存のコンテナで作業が動いていないことを確認してから反映する。
保存先は storage の対話入力、または `--record-dir` / `--result-dir` で mount 済み SSD 等の絶対パスを指定する。

### jtop

Jetson ホストの `jtop.service` が統計を収集し、Docker の `jtop` は Isaac ROS CLI が共有する `/run/jtop.sock` に接続する。両方とも `docker/jetson-stats.env` の **7.2.0** とコミットに固定し、ATD が導入する場合は共通のパッチを適用する。[jetson-stats の構成](https://github.com/rbonghi/jetson_stats/blob/master/docs/jtop/how_is_it_works.rst)

Jetson ホストで通常ユーザーから実行する。`all` でも同じ操作を行う。初回の `tools` 段階で、既存の `uv` がなければ公式の固定版を SHA-256 で照合し、`uv` と `uvx` を `/usr/local/bin` に導入する。 `jtop` だけを実行する場合も、`uv` がなければ同じ固定版を一時取得して進める。新規導入時はインターネット接続が必要になる。[uv 公式リリース](https://github.com/astral-sh/uv/releases/tag/0.13.8)

```bash
./scripts/setup.sh --action jtop
```

ホストと Docker の両方で、固定版を `uv pip install --python /usr/bin/python3 --break-system-packages` でシステム Python に導入する。kart で導入済みの同版クライアントと稼働中のサービスがあれば再利用する。旧 ATD の専用 venv から移行する場合も同じ `jtop` 操作を実行する。新規導入・移行時は公式の `jtop.service` を登録して再起動する。SSH の再接続または再ログインで `jtop` グループを反映し、旧コンテナの作業を終えてから次を実行する。

```bash
./scripts/dev.sh --build
# 入室後
jtop
```

通常起動と再接続の際に、クライアントの版と実際に応答したサービスの版を照合する。ホストサービスを再起動すると socket が作り直されるため、稼働中のコンテナは再作成する。ホスト側は `systemctl status jtop.service` で確認できる。

Jetson イメージは NVIDIA 公式の `ros-lyrical-isaac-ros-jetson-stats` も導入する。車載 bringup で起動した ROS 2 ノードは、システム Python に入った固定版 jtop を読み込む。記録対象と起動設定は [bringup の記録手順](../bringup.md#rosbagの記録)を参照する。

<a id="jetson-host-tools"></a>

### Jetson ホストの操作

`atd` の `bluetooth`・`hotspot`・`display`・`performance` は、Jetson ホストと Jetson Docker の両方から使える。Docker 内では「Jetson ホストへ SSH」と表示され、host network を通じて同じ Jetson の `127.0.0.1:22` にログインする。

初回は Jetson **ホスト**で次を実行する。接続確認が表示されたら、表示中のフィンガープリントを最初のコマンドの出力と照合して登録する。SSH サーバーが起動し、このユーザーでログインできることが前提。

```bash
ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub
ssh -F /dev/null -o HostKeyAlgorithms=ssh-ed25519 atd@127.0.0.1 true
```

`dev.sh` は起動時に存在するホストの `~/.ssh` を読み取り専用で共有する。このディレクトリを起動後に初めて作った場合は、作業を終えてからコンテナを再作成する。ログイン名が `atd` 以外の場合は上の接続先を変更し、Docker 内でも `ATD_JETSON_SSH_USER` にその名前を設定する。ホスト側は登録済みの `~/.local/bin/atd` または標準 clone の `~/workspaces/atd/scripts/atd` を使う。

Jetson **Docker 内**で、状態確認から試せる。対話端末では SSH・sudo の認証や初回 AP パスワードの入力も同じ端末で行える。

```bash
atd hotspot status
atd bluetooth status
atd hotspot on --band 5
```

個別のスクリプトを直接呼ぶ場合は Jetson ホストのリポジトリ直下で実行する。

| 操作 | コマンド |
| --- | --- |
| 次回起動時の GUI / CUI 設定を表示 | `./scripts/jetson_display_mode.sh status` |
| 次回起動を CUI にする / GUI に戻す | `./scripts/jetson_display_mode.sh cui` / `./scripts/jetson_display_mode.sh gui` |
| 電力モード・クロック・ファン PWM を確認 | `./scripts/jetson_max_performance.sh --check` |
| 最大クロック・ファン PWM を適用して確認 | `./scripts/jetson_max_performance.sh` |

現在の起動モードもすぐに切り替える場合は `cui --now` または `gui --now` を指定する。`cui --now` は現在の GUI セッションを終了するので、作業を保存して SSH またはテキスト端末から実行する。

クロックとファンの設定は `nvpmodel -q` で `MAXN` または `MAXN_SUPER` が選択されている場合に適用できる。別の電力モードが表示された場合は、その Jetson の `/etc/nvpmodel.conf` に記載されたモード名と ID を確認して選択する。確認結果は CPU・GPU・EMC のクロック設定とファンに指示した PWM を表す。[NVIDIA の電力・性能設定](https://docs.nvidia.com/jetson/archives/r39.2/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonOrinNanoSeriesJetsonOrinNxSeriesAndJetsonAgxOrinSeries.html)

### Notebook 接続用 Hotspot

| 操作 | コマンド |
| --- | --- |
| 状態確認 | `./scripts/hotspot.sh status` |
| 初回作成または保存した設定で起動 | `./scripts/hotspot.sh on` |
| 2.4 GHz に切替 | `./scripts/hotspot.sh on --band 2.4` |
| 5 GHz でチャネルを指定 | `./scripts/hotspot.sh on --band 5 --channel 36` |
| 停止 | `./scripts/hotspot.sh off` |

既定のインターフェースは `wlP1p1s0`。他のアダプターには `--ifname`、保存済み AP の選択には `--profile` で接続名か UUID を渡す。同じ Wi-Fi 上の SSH は切替時に切断されることがある。起動・停止・帯域変更は USB 経由の SSH または Jetson の端末から操作する。

新規 AP の SSID は `ATD-Hotspot`、Jetson の IP は `10.42.0.1`。初回は端末に Wi-Fi パスワードを入力する。Notebook をこの SSID に接続し、Web UI の「データ転送」で Hotspot のプリセットを選ぶ。既存の AP を使う場合はその SSID と `status` に表示される IP を使う。新規作成時は 5 GHz の ch 36 を使い、2.4 GHz を指定したときの既定は ch 6。利用可能な帯域・チャネルはアダプターと設置地域に依存する。[NetworkManager の無線設定](https://networkmanager.dev/docs/api/latest/nm-settings-nmcli.html)

## 3. D455 と DualSense

```bash
./scripts/setup.sh --action devices
```

### D455

- カメラを外した状態で、ホスト側の udev 規則を準備する。既定の規則は librealsense `v2.56.3` を参照する。
- 規則の反映後、D455 を USB 3 対応のポート・ケーブルへ接続する。
- SDK / ROS driver はコンテナ内の `realsense455` layer を使う。firmware の書換えは setup が自動実行しない。
- `realsense/d455-driver` では SDK `v2.59.2` / driver `4.59.2` を試験する。Isaac ROS 5 の公式基準は firmware `5.16.0.1`、SDK `v2.56.3`、driver `r/4.56.3`。実機の組合せを記録し、SDK／driver の比較時は firmware をそろえる。[公式 RealSense 手順](https://nvidia-isaac-ros.github.io/v/release-5.0/getting_started/sensors/realsense_setup.html)

IR・RGB・IMU・Depth は利用候補として残す。全ストリームの常時同時起動・記録を必須にはせず、必要な組合せの取得・時刻・負荷を対象機で確認する。

### DualSense

Jetson ホストで、登録対象の DualSense（`4C:B9:9B:E0:EF:24`）に接続する。初回はコントローラーから USB ケーブルを抜き、電源が切れた状態からクリエイトボタンと PS ボタンをライトバーが点滅するまで長押しする。ペアリング済みなら PS ボタンで電源を入れる。[PlayStation のペアリング手順](https://www.playstation.com/ja-jp/support/hardware/pair-dualsense-controller-bluetooth/)

```bash
./scripts/bluetooth.sh         # 初回のペアリング・普段の再接続
./scripts/bluetooth.sh status  # 接続状態を表示
```

Bluetooth 接続後、ROS 側の入力は Jetson コンテナ内の `atd_joy` が `/dev/input/event*` から読み取る。`scripts/dev.sh` による新規起動時に、ホストの `input` グループの数値 GID をコンテナ内の通常ユーザーへ追加する。すでに稼働中のコンテナには、終了して再作成すると反映される。入力用 bringup を起動し、Notebook の「コントローラ」画面で実際にボタンや軸を動かして確認する。[入力ノードの起動と設定](../../ros2_ws/src/atd_joy/README.md)

## 4. ROS workspace・初回 build・通常起動

Jetson 自身の ROS workspace の場所を指定する。未設定時は実際の clone 配下の `ros2_ws`、標準配置なら `~/workspaces/atd/ros2_ws` を使う。Notebook の workspace とは別の実体で、`build/` / `install/` を共有しない。旧配置の保存済み指定は自動変更せず、workspace / storage 操作で選び直す。

| 用途 | Jetson ホスト | コンテナ内 |
| --- | --- | --- |
| ROS workspace | 指定したパス。未設定なら `<ATD checkout>/ros2_ws` | `/workspaces/isaac_ros-dev`（読書き可） |
| 自作 ROS package の編集元（別 workspace を使う場合） | `<ATD checkout>/ros2_ws/src` | `/workspaces/isaac_ros-dev/src/atd`（読書き可） |
| Git checkout・対話シェルの開始位置 | `<ATD checkout>` | `/workspaces/atd`（読書き可） |

```bash
./scripts/setup.sh --action workspace
./scripts/setup.sh --action verify
./scripts/setup.sh --action build
```

workspace は対話入力した場所に CLI 設定を準備し、`config/workspace.env` の `ATD_JETSON_ROS_WS` に保存する。別の workspace を使う場合は `src/atd` の mount point も用意する。SSD 上へ置く場合は `--workspace /mnt/ssd/atd_ws` のように直接指定もできる。自作 package の編集元はリポジトリの `ros2_ws/src/` とする。
リポジトリの `ros2_ws` を workspace に選ぶ場合は、その `src` がコンテナの `/workspaces/isaac_ros-dev/src` に対応し、追加 source mount は行わない。
`ISAAC_ROS_WS` は `dev.sh` が設定するため、ホストの `.bashrc` へ手動 export しない。設定の詳細と既存 CLI 設定との衝突時の扱いは [共通手順](README.md#ros-workspace-のパス)を参照する。
`./scripts/tools/docker.sh` で項目別診断を保存し、`./scripts/tools/docker.sh --action logs` で Jetson の過去の結果を確認できる。
初回 build は `isaac_ros → realsense455 → atd` の順で行う。
verify は Docker 接続、CLI の Docker モード、`--gpus all` による `/bin/true` のコンテナ起動までを確認する。CUDA 演算やセンサ取得は別途検証する。
Docker 起動時にはシステム依存の導入状態を検査し、Fast DDS の loopback 設定を適用する。パッケージ不足の場合はホストで `./scripts/dev.sh --build` を実行する。カメラ・録画・車両ノードは明示的に起動する。
次回は `./scripts/setup.sh --action start` または `./scripts/dev.sh` を使う。
入室後は `git pull --ff-only` で Jetson ホストと同じ ATD checkout を更新できる。ホストで `.gitconfig` がディレクトリになった場合の復旧は[共通の Git 手順](README.md#git-pull)を参照する。

コンテナ内で、まず ROS / workspace / DDS と入力デバイスの列挙を確認できる。

```bash
printenv ROS_DISTRO ISAAC_ROS_WS RMW_IMPLEMENTATION
ros2 run joy joy_enumerate_devices
```

期待する ROS / workspace / RMW は `lyrical` / `/workspaces/isaac_ros-dev` / `rmw_fastrtps_cpp`。
列挙成功は、手動介入・実車停止の確認ではない。実機に応じて、一般ユーザーからの GPU・D455・入力アクセスを検証する。

Jetson 自身では通常 Chrome を開かない。実走行の処理は Jetson 内で完結させ、PC 向けの観測情報は bridge 経由で提供する予定。

入力・観測は起動済みコンテナに対して、Jetson ホストの別端末から明示的に起動する。

```bash
./scripts/build.sh --packages-up-to atd_bringup
./scripts/bringup.sh input
# 入力・役割nodeが別途起動済みならbridgeのみ
./scripts/bringup.sh bridge
```

引数なしでは起動 profile を選べる。上の `input` / `bridge` は車両出力・bag 記録を開始しない。Pico が複数ある場合は `./scripts/bringup.sh input pico_serial:=<ID>` で選択する。Notebook の UI と SSH 接続、profile の操作は [Web アプリ](../../apps/web/README.md)と [bringup](../bringup.md)を参照する。実 DDS・USB・SSH の結合と実車確認は別途行う。
