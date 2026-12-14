# 通信・性能の詳細診断

Jetson Docker で `./scripts/bringup.sh` の起動時に選択する。Notebook の Studio は既存の bridge から集計値を読む。ブラウザの接続・切断で監視モードや DDS 設定は変わらない。

```bash
./scripts/bringup.sh manual monitoring:=light monitoring_discovery:=true
./scripts/bringup.sh manual monitoring:=diagnostic
./scripts/bringup.sh manual monitoring:=trace
```

各行は独立した起動例。現在の bringup を終了してから次を実行する。通常の性能比較ではまず `monitoring:=off` と `monitoring:=light` を同じ条件で測り、次に経路の推定、統計ありの実測を切り替えて、計測による負荷を切り分ける。

| 選択 | 追加で実行する処理 |
|---|---|
| Light | 計測対象の ROS graph を参照。`monitoring_discovery:=true` で Fast DDS の探索情報を 10 秒ごとに取得 |
| Diagnostic | 起動時に対象プロセスの Fast DDS 統計を有効化。`transport_viz --watch --json --interval 2 --stats` の出力から経路と統計を取得 |
| Trace | LTTng のユーザー空間で ROS 2 のイベントを記録。Fast DDS 統計は無効。`monitoring_discovery:=true` は併用可能 |

## 導入

[fastdds_transport_viz v3.0.0](https://github.com/atinfinity/fastdds_transport_viz/tree/v3.0.0) の実行ファイルと統計用 XML、LTTng のツールを [Dockerfile.atd](../docker/Dockerfile.atd) で用意する。Jetson と Notebook の両方が対象。上流の Web Viewer と ROS 2 CLI 拡張はインストールしない。

既存環境は各ホストで処理を終えてから `./scripts/dev.sh --build` で Docker イメージを更新し、コンテナを作り直す。初回ビルド時は GitHub と apt への接続が必要。起動時の依存照合では旧イメージが拒否される。独自に Docker レイヤーをビルドする場合は build 引数 `ATD_TRANSPORT_VIZ=off` で CLI の導入を省ける。LTTng は共通の apt 依存に含む。通常の `dev.sh` は既定の `on` で構築する。

コンテナ内で `transport_viz --help`、`lttng --version` を実行して導入を確認できる。CLI がない場合は診断に理由を表示し、ATD の集計と ROS graph の観測を継続する。

## DDS の読み方

- CLI の [JSON 出力](https://github.com/atinfinity/fastdds_transport_viz/blob/v3.0.0/src/fastdds_transport_viz/src/render_json.cpp) から Publisher と Subscriber の組ごとに表示する。可視化のための画像・Depth・点群の追加購読は行わない。CLI 自身の DDS 探索、統計メッセージの送受信、集計処理には負荷がある。
- `Predicted` は探索情報に基づく候補。特に `DDS IPC` は同じプロセスにあることからの推定で、rclcpp 経由の実績は ATD ノード側の受信計測で確認する。
- `Measured` の UDP・SHM は参加者と宛先の間で転送を観測したことを表す。複数 Topic が同じ経路を共有する場合に各メッセージの転送方法を一意には確定できない。Data-sharing は上流の配信確認コードがある場合に実測扱いにする。いずれの表示もセンサーから処理結果までのゼロコピーを保証しない。
- DDS 遅延は Writer への書き込みから Reader への通知までの平均。Callback の開始待ちやセンサー取得時間を含まない。Hz は直近の Reader 到達統計で、統計が欠けた場合は下限値になる。損失は参加者間の RTPS パケット、再送は Writer の DATA 単位。別行と重複し得るため合計しない。各値の集計区間・単位は [上流の統計仕様](https://github.com/atinfinity/fastdds_transport_viz/blob/v3.0.0/docs/statistics.md) を参照。
- Diagnostic では既存の `FASTDDS_DEFAULT_PROFILES_FILE` を元に、上流で生成した `statistics.xml` の `RTPS_SENT_TOPIC`、`RTPS_LOST_TOPIC`、`HISTORY_LATENCY_TOPIC`、`DATA_COUNT_TOPIC`、`RESENT_DATAS_TOPIC` 用 Writer だけを追加した一時 XML を作る。元の loopback・SHM 設定は維持する。統計 XML の準備に失敗した場合は元の XML のまま探索情報だけを取得する。
- 同じ launch で起動した対象プロセスに統計を設定する。別の bringup で先に起動済みのノードには遡って適用できない。監視専用プロセス自身は統計を発行しない。CLI のエラーは監視セッションの `transport.log` に保存する。

## Trace の確認

[ros2_tracing](https://github.com/ros2/ros2_tracing) の `ros2:*` イベントをセッションの `trace/` に保存する。記録の対象は LTTng が観測できる同じユーザーの ROS 2 プロセスで、別の ROS 2 作業も含み得る。カーネルや GPU は対象外。監視プロセスが起動して LTTng セッションを開始するまでの初期イベントは取りこぼし得る。トレース開始の表示だけでは記録成功を判定できない。LTTng UST の有効な ROS 2 ビルドが必要。

- 実行中は `lttng list` と `lttng list --userspace` でセッションとトレースポイント登録を確認する。
- 終了後は Babeltrace 2 のある解析環境で `babeltrace2 <監視セッションのパス>/trace` を実行し、イベントと時系列を確認する。Studio に保存する集計値とは別のファイルになる。
- 1 ストリームにつき 4 MiB のファイルを 4 個まで循環使用する。CPU 数などでストリーム数が変わり、メタデータも別途必要。長時間実行すると古いイベントから上書きされる。
- 通常終了時は今回作成した `atd-<UUID>` セッションだけを終了する。強制終了で残った場合は `lttng list` で対象名を確認して `lttng destroy <対象名>` を実行する。
