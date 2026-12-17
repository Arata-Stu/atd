# ATD セットアップ

Ubuntu ホストに必要な準備を行い、ATD の Docker 開発環境へ入るための手順。
通常はプロジェクト直下で次を実行し、対話メニューから進める。

```bash
./scripts/setup.sh
```

Notebook / Jetson は自動判定する。必要な場合だけ `--host notebook`（`--host pc` と同義）または `--host jetson` で上書きする。保存先設定等の内部名は従来どおり `pc` / `jetson` を使う。
通常のログインユーザーで実行する。`sudo ./scripts/setup.sh` とはせず、ホスト変更に必要な処理だけスクリプト内で `sudo` を使用する。

## 対象

| ホスト | アーキテクチャ・判定 | 前提・固有の手順 |
| --- | --- | --- |
| Notebook / ノート PC | `x86_64`（apt / Docker では `amd64`） | Ubuntu 24.04、RTX 4060。[Notebook の準備と確認](pc.md) |
| Jetson Orin Nano 8GB | `aarch64`（`arm64`）と Jetson / Tegra・BSP マーカー | JetPack 7.2 を導入し初回ログイン済み。[Jetson の準備と確認](jetson.md) |

両方とも Isaac ROS 5 / ROS 2 Lyrical の Docker を使う。
ホストには GPU driver / JetPack、Docker、NVIDIA Container Toolkit、apt 版 Isaac ROS CLI、入力・USB の準備を置く。
ROS、RealSense SDK / driver、ATD の共通依存、DDS 設定はコンテナ側で管理する。
イベントカメラ関連の依存は導入しない。
Notebook と Jetson は driver / BSP と CLI の apt suite が異なるため、それぞれの手順を使う。`aarch64` の一般 PC を Jetson として扱わない。

## 進捗と次の作業

Notebook・Jetson のホストまたは Docker 内で `atd setup-status` を実行する。登録前は checkout 直下の `./scripts/atd setup-status` を使う。ホストでは Docker の診断を行い、開発コンテナが稼働中ならその中の設定・成果物も調べる。Docker 内ではそのホストの進捗を確認できる。

両機を一緒に見るには、Notebook の ATD Studio で「セットアップ」を開く。**完了**は該当する設定・データを確認できた項目、**要対応**は不足や内容の不整合が見つかった項目、**未確認**は接続や読取りができず状態を判定できない項目を表す。各欄の「次の作業」から設定先へ進み、保存後に「再確認」を押す。[セットアップ画面](http://127.0.0.1:8766/#setup)

| 対象 | 確認するもの | 次に作業する場所 |
| --- | --- | --- |
| Jetson・車両 TF | `layout.yaml` の実測ホイールベース、カメラの取付位置と姿勢の6値、取付 TF の有効化 | 「車両設定」で保存し、bringup の再起動後に適用状態を確認する。[車両配置と TF](../vehicle_layout.md) |
| Jetson・前進速度 | `throttle_feedforward.json` の校正表に、実車で設定可能な 10.0 m/s 以下で使える範囲があるか | 「車両校正」で採用した表を「ライブ」で Jetson に適用する。[速度フィードフォワード表](../vehicle_calibration.md#6-別の走行で確かめる) |
| Jetson・出力校正 | `auto_drive.yaml` の操舵・前進スロットル・制動の実測値、FF 表と一致する CH2 の方向、両方に共通する入力範囲 | 「車両校正」で YAML を作成し、Jetson に配置する。既定の3ファイルは `/data/results/runs/vehicle/` にある。[出力校正の手順](../vehicle_calibration.md#7-低速自動走行用の出力を校正する) |
| Notebook・地図準備 | Jetson の接続先、元 bag、cuVSLAM 地図、VGL 地図、取得した点群、速度付きライン | 「データ転送」で bag を受信し、「地図とライン」で対象地図の準備を進める。 |

複数の地図を並行して準備するときは、Notebook 欄の「対象地図」で作業中の地図 ID を選ぶ。同じブラウザで Studio を開き直してもその地図と元 bag の進捗を表示する。選んだ地図が削除されても選択は保持される。「自動」に戻すと、準備が最も進んだ NVIDIA 保存地図を表示する。Notebook の CLI では `atd setup-status --map 地図ID` でその実行の対象を指定できる。

Jetson の欄を UI で読むには、Jetson で `atd ros2-build --packages-up-to atd_bringup` を実行し、更新した観測 bridge を起動する。`manual` などで使用中の場合は停車後にその bringup を再起動する。bridge だけを起動するには `atd bringup bridge` を使う。Notebook の画面は Docker 内で `atd-web prepare` 後に `atd-web` で開く。Jetson へ接続できないときも Notebook の進捗は確認できる。

Jetson の保存先を変更している場合、UI は起動中の bridge に渡したパスを確認する。CLI は既定の保存先を使うため、変更した項目は `atd setup-status --vehicle-profile /path/to/layout.yaml --feedforward-path /path/to/ff.json --auto-calibration-path /path/to/auto_drive.yaml` のようにコンテナ内の絶対パスを指定する。

地図を車載機で使う段階では、対象の地図を Jetson へ転送し、実車で TF の適用・自己位置の追跡・制動を確認する。[低速前進の自動走行](../bringup.md#低速前進の自動走行)

## 初回の進め方

1. メニューで現状を診断し、不足するホスト準備を順に実行する。
2. 記録先と解析結果の保存先を設定する。SSD を使う場合は、先にホストで mount 済みのパスを選ぶ。
3. workspace で ROS workspace のパスを入力して保存し、CLI 設定とホスト / コンテナの対応を確認する。
4. Docker と NVIDIA runtime、CLI の状態を確認する。
5. 初回イメージを build してコンテナへ入る。
6. Notebook の Web UI を使う場合は、インターネットに接続した状態でコンテナ内から `atd-web prepare` を実行する。同じ準備をホストの別端末から `./scripts/setup.sh --action web` でも実行できる。

直接指定する場合も、同じ入口を使える。

```bash
# 変更せずに診断する
./scripts/setup.sh --action check
# 項目ごとの OK / FAIL と、後から読める診断ログ
./scripts/tools/docker.sh
# 初回セットアップで実行する操作を確認する
./scripts/setup.sh --action all --dry-run
# 初回イメージの build と起動
./scripts/setup.sh --action build
```

`all` は tools → docker → runtime → isaac → devices → storage → workspace → verify → build の順に実行する。Jetson では devices の後に jtop も準備する。
docker グループへの追加は、実行中の setup や親シェルには即時反映されない。途中で権限エラーになった場合は再ログインまたは SSH 再接続を行い、メニューから失敗した段階以降を再実行する。
Docker サービスの反映が必要な場合も、表示された案内に従ってから再実行する。
OS のフラッシュ、GPU driver の自動置換、ディスクの初期化、カメラ firmware の自動更新は行わない。

## 対話メニューと直接実行

日常操作のメニューは `atd` で開く。初回の `tools` で `~/.local/bin/atd` に登録する。既に準備したホストではプロジェクト直下で `./scripts/setup.sh --action launcher` を一度実行する。現在のシェルで PATH の設定を案内された場合は `export PATH="$HOME/.local/bin:$PATH"` を実行する。

Notebook・Jetson の開発コンテナでは `atd-shell` への再入室後から使える。更新時に開いていたシェルでは `/workspaces/atd/scripts/atd` で同じメニューが開く。ホストとコンテナで選べる操作は `atd --list` で確認できる。

選択には `fzf` を使用する。未導入時は番号メニューを表示し、tools で導入した後は同じ入口で `fzf` を使う。

| action | 用途 |
| --- | --- |
| `status` | ホスト・稼働中の Docker のセットアップ進捗と次の作業を表示（`atd setup-status` と共通） |
| `check` | OS、機種、GPU、Docker、CLI 等の現状確認 |
| `tools` | ホスト用の基本ツール・fzf、Jetson ホスト用の uv、`atd` コマンドの登録 |
| `launcher` | この checkout の `atd` コマンドをホストの通常ユーザーに登録 |
| `docker` | Docker の準備。既存導入の状態を確認して扱う |
| `runtime` | NVIDIA Container Toolkit と Docker runtime の準備 |
| `isaac` | NVIDIA の apt repository と apt 版 Isaac ROS CLI の準備 |
| `storage` | 記録・解析結果の保存先を設定・作成 |
| `devices` | D455 のホスト側 udev、Jetson の Bluetooth / 入力準備 |
| `jtop` | Jetson ホストに Docker と同じ固定版の jtop を準備。[手順](jetson.md#jtop) |
| `workspace` | workspace のパスを対話入力してホスト別に保存し、`src` と CLI 設定を準備 |
| `verify` | Docker、CLI の Docker モード、NVIDIA runtime の起動確認 |
| `build` | `dev.sh --build` で初回イメージを build・起動 |
| `start` | `dev.sh` で通常起動・稼働中コンテナへ再接続 |
| `web` | 起動済み Notebook コンテナで Web UI の Python・フロントエンド依存を準備し、画面をビルド |
| `all` | ホスト準備、保存先・workspace 設定、verify、初回 build を順に実行 |

`--dry-run` は予定する操作の表示だけを行い、`sudo`、通信、ファイル作成を実行しない。macOS でも操作の確認に使えるが、実際のホスト導入は Ubuntu 24.04 で行う。
`verify` や `build` の実行はコンテナやイメージ取得を伴うため、読取りだけの `check` とは区別する。

## ROS workspace のパス

clone の標準配置は `~/workspaces/atd`、未設定時の ROS workspace は実際の clone 配下の `ros2_ws` とする。標準配置なら `~/workspaces/atd/ros2_ws` が workspace で、その下に `src`・`build`・`install`・`log` を持つ。
Notebook と Jetson の設定は各ホストで保存する。保存済みのパス、引数・環境変数の指定はこの既定値より優先される。別の workspace も指定できるが、checkout と workspace のどちらも CLI の制約により空白や shell 特殊文字を含まないパスを使う。

| 用途 | ホスト | コンテナ内 | アクセス |
| --- | --- | --- | --- |
| ROS workspace | 指定したパス。未設定なら `<ATD checkout>/ros2_ws` | `/workspaces/isaac_ros-dev` | 読書き可 |
| 自作 ROS package の編集元（リポジトリの `ros2_ws` を workspace に選ぶ場合） | `<ATD checkout>/ros2_ws/src` | `/workspaces/isaac_ros-dev/src` | workspace mount 内 |
| 自作 ROS package の編集元（別 workspace を使う場合） | `<ATD checkout>/ros2_ws/src` | `/workspaces/isaac_ros-dev/src/atd` | 読書き可 |
| Git checkout | `<ATD checkout>` | `/workspaces/atd` | 読書き可、対話シェルの開始位置 |

```bash
./scripts/setup.sh --action workspace
# clone 配下を明示する場合（プロジェクト直下から実行）
./scripts/setup.sh --host notebook --action workspace --workspace "$PWD/ros2_ws"
```

対話入力は空欄で表示した既存値・既定値を使い、`~/` も指定できる。設定は [設定例](../../config/workspace.env.example)を基に `config/workspace.env` へ保存する。以前の `~/workspaces/atd` 自体を workspace として保存していた場合は、この操作で `~/workspaces/atd/ros2_ws` を明示的に選び直す。保存済み設定は自動変更しない。

| ホスト | 保存する設定 |
| --- | --- |
| Notebook（`pc` / `notebook`） | `ATD_PC_ROS_WS` |
| Jetson | `ATD_JETSON_ROS_WS` |

選択したホストの設定だけを更新し、もう一方は保持する。別の設定ファイルを使う場合は `ATD_WORKSPACE_CONFIG=/absolute/path/workspace.env` を setup / dev / docker の各入口へ渡す。起動時だけ上書きする場合は `ATD_ROS_WS` を使える。
workspace 操作では CLI 設定を準備する。別の workspace を選択した場合は、その `src/atd` をコンテナ内でリポジトリの `ros2_ws/src/` を mount する予約先として用意し、ホストでは空の mount point とする。既存ファイル・別の symlink 等がある場合は内容を保護して停止する。編集はホストの `<ATD checkout>/ros2_ws/src`、またはコンテナの `/workspaces/isaac_ros-dev/src/atd` で行う。
リポジトリの `ros2_ws` 自体を workspace に選ぶ場合は、その `src` がコンテナの `/workspaces/isaac_ros-dev/src` にそのまま対応する。追加の `src/atd` mount point は作らない。直接指定する場合は、プロジェクト直下で `./scripts/setup.sh --action workspace --workspace "$PWD/ros2_ws"` を使える。既定パスとホスト別設定の保存方法は変わらない。
CLI の探索規則に合わせ、`<workspace>/.isaac-ros-cli/config.yaml`、`<workspace>/scripts/.isaac_ros_common-config`、`<workspace>/../scripts/.build_image_layers.yaml` から `docker/isaac_ros/` のテンプレートを参照する。親の `scripts` は兄弟 workspace と共通になることがある。ATD の旧配置への既知の参照は新配置へ移行し、異なる既存設定は上書きせず停止する。
`ISAAC_ROS_WS` は `dev.sh` がホストでは選択先へ設定し、コンテナ内では `/workspaces/isaac_ros-dev` を使う。ホストの `.bashrc` へ手動で export する必要はない。
`/workspaces/atd` で `./scripts/build.sh` を実行すると ROS workspace 内で build する。直接 `colcon build` を使う場合は、先に `cd /workspaces/isaac_ros-dev` して `--base-paths src` を指定する。
Notebook の `build/` / `install/` を Jetson へコピーせず、各ホスト用に build する。
CLI 設定テンプレートは `docker/isaac_ros/`、Docker の生成物は `<ATD checkout>/.cache/docker/` に置く。テンプレート・ソースと、各ホストの workspace の build 成果物を分ける。詳しくは [構成規約](../project_structure.md)を参照する。

<a id="git-pull"></a>

### ホストとコンテナからの Git 更新

通常の `git clone` で作った checkout をホストとコンテナの両方から更新できる。新規起動・再接続時の対話シェルは `/workspaces/atd` で開く。そこで `git pull --ff-only` を実行する。他の場所で作業中なら `git -C /workspaces/atd pull --ff-only` を使う。どちらで pull しても同じ作業ツリーに反映される。

| 更新したもの | 反映方法 |
| --- | --- |
| `docker/scripts/atd-{web,build,vgl,shell}.sh`、`atd.bashrc`、`tools/vgl/*.py` | 同じコンテナでコマンドを再実行する。Web サーバーなら終了して `atd-web` を再実行する。 |
| Web frontend のソース・依存、Web・Raceline の Python 依存 | Notebook Docker 内で `atd-web prepare` を実行し、Web サーバーを再起動する。 |
| VGL export・学習の Python 依存 | 同じコンテナで該当する Python 環境を同期する。 |
| 起動 hook、DDS の XML・配置処理、USB serial の初期化、起動時の ROS 用 Python 同期・lock | 利用中の処理を終了してコンテナを停止し、ホストで `./scripts/dev.sh` を実行する。同じイメージで初期化が走る。 |
| Dockerfile、apt 依存・導入スクリプト、SDK、Gyro Z 版 cuVSLAM のパッチ・C++・ビルド定義、uv・Node・pnpm 本体、イメージの固定入口 | コンテナを停止し、ホストで `./scripts/dev.sh --build` を実行する。旧イメージからこの構成に移るときも、各ホストで一度必要。 |
| 自作 ROS package のソース | コンテナ内で `./scripts/build.sh --packages-up-to <package>` を実行し、workspace にビルドする。 |

自作 ROS package が新しい apt パッケージを使う場合は、その名前を `docker/dependencies.apt` に追加し、対象ホストで `./scripts/dev.sh --build` を実行する。その後、コンテナ内で自作 package をビルドする。

ホストで `unable to access '~/.gitconfig': Is a directory` が出た場合は、ログインユーザーで次を実行する。上流の既定引数は `~/.gitconfig` を `-v` で共有するため、元ファイルがない状態で起動すると Docker が同名のディレクトリを作る場合がある。次の例は既存のディレクトリを内容ごと退避し、所有者だけが読み書きできる空の設定ファイルを用意する。[Docker の bind mount](https://docs.docker.com/engine/storage/bind-mounts/#syntax)

```bash
(
  set -e
  if [[ -d "$HOME/.gitconfig" && ! -L "$HOME/.gitconfig" ]]; then
    backup="$(mktemp -d "$HOME/gitconfig-backup.XXXXXX")"
    mv -T -- "$HOME/.gitconfig" "$backup"
    printf '退避先: %s\n' "$backup"
    (umask 077; touch "$HOME/.gitconfig")
  fi
  git -C "$HOME/workspaces/atd" pull --ff-only
)
```

更新した `dev.sh` は新規起動時に欠けている `~/.gitconfig` を通常ファイルとして用意する。読み取り専用の checkout や旧 `.gitconfig` を mount 済みのコンテナは、実行中の処理を終了して停止し、ホストから `./scripts/dev.sh --build` で作り直す。

## 状態の診断と履歴

```bash
./scripts/tools/docker.sh
./scripts/tools/docker.sh --host jetson --action check
./scripts/tools/docker.sh --action logs
# 選択せず、最新の結果だけを表示
./scripts/tools/docker.sh --latest
```

`scripts/tools/docker.sh` の既定操作は check。項目ごとに `OK` / `FAIL` / `SKIP` を表示し、最後に件数をまとめる。workspace、保存先、OS・アーキテクチャ、Docker 接続、NVIDIA runtime、CLI の Docker モード、DDS 設定等を確認する。
実行中のコンテナは、現在の起動スクリプト・依存の revision と初期化完了マーカー、workspace・データの mount、DDS 環境設定の一致も確認する。
コンテナがまだない場合など、起動して初めて確認できる項目は `SKIP` として区別する。`FAIL` があれば終了コードは失敗になるが、後続の独立した項目も確認して結果を残す。

診断は Docker 起動・イメージ取得・インストールを行わない。結果を `logs/docker/pc/` または `logs/docker/jetson/` に日時付きで保存する。ログは Git 管理対象外で、権限は本人だけが読書きできる `0600` とする。保存先ベースは `ATD_LOG_DIR` で変更できる。
logs 操作は対話端末で `fzf` により過去ログを選び、非対話実行では最新ログを表示する。`--dry-run` は実行予定だけを表示し、ログも作成しない。

```text
[OK]   ROS workspace ...
[OK]   Docker CLI ...
[FAIL] Docker daemon ...
[SKIP] Container ...
```

表示例であり、実機の成功結果ではない。起動する場合は `./scripts/tools/docker.sh --action start`、build する場合は `--action build` を使える。事前診断が通れば `dev.sh` へ渡し、その終了コードも記録する。CLI の終了コードだけをコンテナ起動成功の証拠にはせず、起動後は改めて check で初期化状態を確認する。

## 保存先

記録先は `<ATD checkout>/data/record`、地図・モデル等の結果先は `<ATD checkout>/data/results` を未設定時の既定とする。clone が `~/workspaces/atd` なら、その下の `data/` を使う。`data/` は Git 管理対象外の永続資産であり、cache ではない。
設定は storage の対話操作で、選択したホストの値だけを `config/storage.env` に保存する。[設定例](../../config/storage.env.example)を手動コピーして使う場合は、使用するホストの行へ実パスを記入してコメントを解除する。他ホストの値を推測して入力する必要はない。
storage は対話端末で記録先と結果先を順に尋ね、空欄なら表示した既存値・既定値を使う。引数で絶対パスを直接指定することもできる。

```bash
./scripts/setup.sh --action storage \
  --record-dir "$PWD/data/record" \
  --result-dir "$PWD/data/results"
```

clone が `/home/atd/workspaces/atd` の場合、対話入力の記録先には `/home/atd/workspaces/atd/data/record`、続く結果先には `/home/atd/workspaces/atd/data/results` を指定する。
保存済みの設定や引数・`ATD_RECORD_DIR` / `ATD_RESULT_DIR` の指定を優先するため、以前の保存先から切り替える場合は storage 操作で明示的に選び直す。既存データは自動移動しない。

設定ファイルを分ける場合は `ATD_STORAGE_CONFIG=/absolute/path/storage.env` を指定し、その後の setup / dev 起動でも同じ環境変数を使う。
コンテナ内は PC / Jetson とも次のパスを使う。

| データ | コンテナ内 | アクセス |
| --- | --- | --- |
| bag の記録・解析元 | `/data/record/rosbags/<bag_id>/` | 記録先 root を毎回読書き可で mount |
| NVIDIA 公式の地図出力 | `/data/results/maps/<map_id>/nvidia/` | 結果先 root を毎回読書き可で mount |
| HDMap・ライン | `/data/results/maps/<map_id>/{hdmap,lines}/` | 同上 |
| VGL・将来の E2E モデル | `/data/results/models/` | 同上 |
| 処理・学習ごとのログ・checkpoint 等 | `/data/results/runs/<run_id>/` | 同上 |

設定するのは記録先と結果先の二つだけで、モデル専用の環境変数や mount は増やさない。storage 操作は両 root を準備し、用途別の下位ディレクトリは初利用時に作成する。既存の bag・地図・モデルを自動で移動しない。
公式の出力構成、VGL の入力モデルと対象環境別 engine、将来の E2E 資産の置き場所は [保存構成](../project_structure.md#データの保存構成)を参照する。
VGL は `./scripts/vgl.sh` の fzf メニューから、Notebook の ONNX export、bundle の SCP 転送、Jetson の TensorRT engine build を実行する。既存 ONNX の package 操作も選べる。最初に両ホストの Docker イメージを `dev.sh --build` で更新し、コンテナを起動しておく。SSH 設定、処理の分担、検証・ログ確認は [VGL モデルの手順](../vgl_models.md)を参照する。対象機の GPU / SDK と実 SCP の通し動作は未検証である。

記録 / 解析の起動モード切替はない。データ整理のため保存先を分けることは推奨するが、同一・親子ディレクトリを禁止しない。
PC と Jetson のディレクトリは別々の実体であり、bag や地図の転送は別の処理になる。
設定変更後はコンテナを再作成して mount を反映する。実行中の処理は自動停止しない。

## 通常の起動と更新

```bash
./scripts/setup.sh --action start
```

短い入口として `./scripts/dev.sh` も使える。新規起動に成功すると、そのままコンテナ内の `atd-shell` を開く。稼働中の場合は同じシェルへ再接続する。ホスト側の準備だけを行って終了するコマンドではない。
初回、システム依存を更新したとき、またはローカルイメージがない場合は `./scripts/dev.sh --build` で ATD の追加層を build してから起動する。日常コマンドや設定の編集後は[変更別の反映方法](#git-pull)に従う。

Docker 起動時は root hook が追加 apt 依存の導入状態を検査する。不足やイメージと依存一覧の不一致があれば起動を止め、再ビルドを案内する。検査を通ると Fast DDS の UDPv4 / loopback 設定を適用する。再接続時は設定の整合を確認し、`atd-shell` を開く。
詳細は [CLI・Docker のビルド方針](../isaac_ros_build_strategy.md)を参照する。

Jetson の入力・監視を起動する場合は、別端末から次を実行する。Docker の起動だけでは ROS node は起動しない。

```bash
./scripts/build.sh --packages-up-to atd_bringup
./scripts/bringup.sh input
# 入力・役割nodeが別途起動済みならbridgeのみ
./scripts/bringup.sh bridge
```

`bringup.sh` は引数なしの対話端末で profile を選択し、`--list` で一覧を表示する。Notebook では `./scripts/bringup.sh --dry-run input` による予定の確認を使う。操作と今後の拡張は [bringup](../bringup.md)を参照する。Notebook の Web はコンテナ内の `atd-web`、Notebook ホストからの起動は `./scripts/webui.sh` を使う。

## Docker 内の用途別 Python 環境

追加 Python 依存の管理は uv `0.13.8` を基盤とし、ROS 2 用の `ros` と AI 学習用の `train` を分ける。初回は変更を反映した Docker イメージを build し、`dev.sh` でコンテナを起動しておく。ホスト側に uv や同じ venv を導入する必要はない。

```bash
# 起動済みコンテナの用途別操作を fzf で選択する
./scripts/tools/python.sh
# ROS 2 用環境を再同期し、環境の状態を確認する
./scripts/tools/python.sh ros sync
./scripts/tools/python.sh ros check
# 学習用環境で Python を実行する
./scripts/tools/python.sh train run -- python -c 'import sys; print(sys.executable)'
# ROS package を build する
./scripts/build.sh
```

Notebook / Jetson の選択には通常の自動判定と `--host notebook|pc|jetson` を使う。`scripts/tools/python.sh` は起動済みコンテナへ接続する入口であり、コンテナを起動していない場合は先に `scripts/dev.sh` を実行する。
コンテナ内の環境操作には `atd-python ros ...` / `atd-python train ...` を使用し、操作は sync / check / shell / run とする。ROS package のビルドは専用の `atd-build` で実行する。通常の対話シェル全体を自動で venv へ切り替えず、選んだ用途のプロセスへ環境を適用する。
`atd-build` と共通の環境準備処理を追加した構成へ更新する場合は、利用中の処理を終了して `./scripts/dev.sh --build` で image を更新・コンテナを再作成する。旧 `atd-python ros build` は使用しない。

用途ごとの `pyproject.toml`・`uv.lock` は `docker/python/ros/` と `docker/python/train/` に置く。venv は選択した workspace の `.atd-python/<architecture>/{ros,train}`、cache は `.atd-python/cache` へ作成する。workspace の bind mount に保存するためコンテナの再作成後も使えるが、別ホスト・別アーキテクチャへコピーしない。
`sync` は lockfile の更新を許さない同期を行い、`run`・`shell` と `build.sh` は実行前に同期する。依存の更新は別の開発作業として manifest と lockfile に記録する。

Docker 起動時は固定版 uv の利用可能性を確認し、root hook から `gosu admin` 経由で ROS 2 用環境を自動同期する。venv・cache は通常ユーザー所有にする。学習用環境は自動同期せず、上記の `sync`・`run`・`shell` の明示操作で準備する。
`ros` / `train` の追加 Python 依存は空で、学習 framework は未選定。Notebook の VGL export は独立した `vgl-export` profile の固定依存を操作時に同期する。Jetson の標準起動には追加せず、実 GPU / SDK での動作検証は別途行う。
ROS 2 の apt 依存との関係、Python node の interpreter と CMake の注意点は [Python 環境](../python_environments.md)を参照する。

## つまずいた場合

| 状態 | 対応 |
| --- | --- |
| Docker socket が permission denied | docker グループ追加は実行中セッションに反映されない。再ログインまたは SSH 再接続後、check / verify を再実行する |
| Docker デーモンへ接続できない | ホストの Docker サービスを確認する。既存コンテナを動かしたまま不要な再インストールをしない |
| NVIDIA runtime の設定反映が必要 | 実行中コンテナを終了してから案内された設定・サービス反映を行う |
| apt がロックされている | 実行中の apt / 自動更新の完了を待つ。ロックファイルの削除やプロセス強制終了で回避しない |
| 保存先がない・書込みできない | mount 状態と保存先設定を確認し、storage を実行する |
| ROS workspace の場所が分からない | workspace で保存済みパスを確認する。指定したホストの workspace とコンテナの `/workspaces/isaac_ros-dev` は同じソースを指す |
| workspace の CLI 設定が既存設定と衝突する | 表示されたファイルを確認する。setup は別用途の設定を自動上書きしない |
| 以前の診断結果を確認したい | `./scripts/tools/docker.sh --action logs` でホスト別のログを選ぶ |
| 起動中コンテナの設定が古い | 作業を終了してコンテナを再作成する。必要なら build を実行する |
| `Duplicate mount point: /home/admin/.ssh` | `dev.sh` のSSH重複検出を更新する。公式の realpath 形式を含め、同じsource・readonlyの既存mountは再利用する。追加引数ファイルの読込元はログで確認し、異なるsource・書込可能・複数のSSH指定は起動前にエラーとする |
| 独自の `isaac_ros-realsense455-atd_...` タグがregistryにない | ローカルイメージが利用できればpull失敗だけで起動失敗とは判断しない。初回・イメージ更新時は `./scripts/dev.sh --build` を使う。mountエラーが出ている場合はそちらも解消する |
| Python 用途別環境を使えない | `scripts/dev.sh` でコンテナを起動し、`./scripts/tools/python.sh ros sync` と `./scripts/tools/python.sh ros check` を実行する。学習用は `ros` を `train` に置き換える。uv 未導入の旧 image は build して再作成する |
| D455 / DualSense が見えない | まずホスト認識、その後コンテナの device と非 root 権限を確認する。詳細は Jetson 手順を参照 |

## 検証の区別

- セットアップ入口とホスト準備は、一時ディレクトリ・偽の sudo / apt / Docker / CLI を使う自動テストで検証する。これらのテストは対象ホストへの実導入とは区別する。
- `check` は導入状態の診断であり、GPU 演算・センサ取得・実走行の成功を保証しない。
- `verify` は `docker info`、CLI の JSON 状態による Docker モード確認、`docker run --rm --gpus all ubuntu:24.04 /bin/true` を実行する。GPU runtime 指定での起動確認であり、CUDA 演算は別に検証する。
- D455 の IR・RGB・IMU・Depth、DualSense 入力、DDS の外部インターフェースへの流出、bridge の接続は対象機で検証する。
- Chrome で開くブラウザ UI、地図編集、自己位置の表示は今後実装する機能であり、このセットアップで UI を起動できる状態とは扱わない。
- この作成作業ではホスト環境を変更していない。Ubuntu PC / Jetson への通し導入・実 Docker build・実機検証は未実施である。

## 参照

- [Isaac ROS 5 Getting Started](https://nvidia-isaac-ros.github.io/v/release-5.0/getting_started/index.html)
- [Docker Engine の Ubuntu 手順](https://docs.docker.com/engine/install/ubuntu/)
- [NVIDIA Container Toolkit の導入](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
- [Isaac ROS RealSense Setup](https://nvidia-isaac-ros.github.io/v/release-5.0/getting_started/sensors/realsense_setup.html)
- [参考にした Kart セットアップ](https://github.com/Arata-Stu/kart/tree/e5224221733dd4271d7132d8febcb80e91916063/docs/setup)

Kart からはホスト別の手順と確認順序を参考にした。ATD は apt 版 CLI、標準 workspace、Fast DDS を使うため、Kart 独自 CLI の構築やパッケージ一覧をそのまま実行する手順にはしない。
