# D455 の配信画像を校正する

Jetson の手動 bringup で停止中に校正板を撮影し、Notebook で校正候補を算出する。走行用の解像度ごとに記録する。左右 IR は `image_rect_raw` なので、推定できるのは整列後の画像上の有効な内部・外部パラメータ。D455 の工場設定、ROS の CameraInfo、車体取付 TF、既存の地図に変更は加えない。

| 記録・解析モード | 必須の画像 | 計算するカメラ間の変換 |
| --- | --- | --- |
| Stereo calib（`stereo_calib`） | infra1・infra2 | 左 IR → 右 IR |
| Stereo + RGB calib（`stereo_rgb_calib`） | infra1・infra2・color | 左 IR → 右 IR、左 IR → RGB |

記録は上記の各 CameraInfo と `/tf_static` も必須。Stereo は color が起動していても RGB 画像を保存しない。Stereo + RGB で記録しておけば後から Stereo のみでも解析できる。既存の `calibration` は車両校正に使う。

## 1. 準備

- Jetson と Notebook の両方で OpenCV 開発パッケージを追加した Docker イメージに更新し、コンテナを再作成する。
- Jetson は Docker 起動後にホストから `./scripts/build.sh --packages-up-to atd_bringup` を実行する。
- Notebook はホストから `./scripts/build.sh --packages-up-to atd_sensors` を実行する。Docker 内で `atd-web prepare` 後に `atd-web` を起動する。
- [校正板 SVG](d455_checkerboard.svg) を A4 横・実寸で印刷して硬い平板に貼る。10×7 マス、内点 9×6、設計値 25 mm。印刷後に縦横それぞれ複数マスを測り、1 マスあたりの実測値を使う。縦横の縮尺が異なる場合は印刷し直す。

## 2. 撮影

Jetson で `atd bringup manual` →「記録プロファイル」から選択。infra1 / infra2 は同じ解像度と FPS で ON、RGB も使う場合は color を ON にする。IR エミッターは OFF を推奨。直接指定する場合は以下の一方を使う。

```bash
atd bringup manual recording_profile:=stereo_calib enable_infra1:=true enable_infra2:=true camera_emitter:=false
atd bringup manual recording_profile:=stereo_rgb_calib enable_infra1:=true enable_infra2:=true enable_color:=true camera_emitter:=false
```

[記録手順](recording.md)に従いプロポまたは Joy で記録を開始する。全カメラに盤面全体が写る範囲で、中央・四隅、近距離・遠距離、上下・左右に傾けた姿勢を含め、目安として 20〜30 姿勢を各1秒ほど静止させる。移動はゆっくり行い、模様が IR と RGB の両方で識別できる素材を使う。記録停止後に保存確定を確認し、ATD Studio「データ転送」で bag を Notebook に受信する。

## 3. Notebook で確認

ROS workspace を読み込んだ Notebook コンテナで `ros2 run atd_sensors d455_calibrate` を実行し、モード、bag、実測マス幅を指定する。引数での例は次のとおり。

```bash
ros2 run atd_sensors d455_calibrate --mode stereo_rgb_calib --bag /data/record/rosbags/<日付>/<時分>/<bag名> --square-mm 25
```

画像ヘッダーの時刻で左右差 1 ms 以内、左 IR と RGB の差 12 ms 以内（`--rgb-ms` で指定）を対象に最大 4 組/秒を抽出する。収録時刻の近さだけでは同時露光を保証できない。似た姿勢を除いて12組以上を必要とする。RGB が欠けた場合は自動でモードを切り替えない。

結果は `/data/results/runs/camera_calibration/` に JSON で保存する。

- `ir_vertical_error_px` は対応する左右の内点の縦座標差の絶対値（中央値、95パーセンタイル、最大）。現在配信されている画像の整列状態を確認できる。
- `camera_info` は記録値、`cameras` は推定した K・D と再投影 RMS。整列済み IR の追加歪みをゼロに固定し、RGB はピンホールモデルの歪みを推定する。
- `pairs` はカメラ別の内部パラメータを固定して推定した R、t、基線長、RMS。光学座標系で `X_target = R @ X_infra1 + t_m`、距離は m。RGB は左 IR とのペアで推定する。
- `stamps_ns` は採用画像の時刻。RMS は推定に用いた画像に対する値。別撮影での再現性も確認する。校正結果単独で走行時の角度ドリフトの原因は確定できない。

## 4. ATD Studio の Live と rosbag

1. 「Jetson 接続設定」を確認し、「カメラ校正 → Live」で Jetson の記録プロファイルと同じモードを選ぶ。印刷したマス幅を入力し「観測開始」を押す。記録したい場合はプロポまたは Joy で別途開始し「記録中」を確認する。観測の一時停止や画面移動では録画は止まらない。
2. Jetson の校正専用 component が元画像で 9×6 の内点を検出し、幅最大 400 px のグレースケール JPEG、内点、ヘッダー時刻、CameraInfo を約 200 ms ごとに出力する。実際の更新周期は処理・通信負荷に依存する。元画像の保存は rosbag が担当する。Web bridge の経路は `GET /camera/calibration` で、期限切れの画像は新規採用しない。
3. 緑の点が全カメラに揃った状態で、左 IR の内点が少ないマスに校正板を移す。鮮明度はグレースケール画像のラプラシアン分散で、同じ構図・画像サイズでのブレの目安。Live の自動採用は同じ姿勢の重複を抑える。手動採用では近い姿勢も追加できる。左右差 1 ms、RGB 差 12 ms 以内の組を使う。
4. 12組から計算し、Live では原則3組追加ごとに再推定する。撮影姿勢の傾き幅 25°、奥行き比 1.4 をガイドの目安にする。数値は精度を保証する合格条件ではない。再推定ができないときも撮影範囲を確認できる。上限は120組。必要なら撮影を分ける。
5. Live を一時停止し、一覧で橙の再投影点と検出点を確認する。表示される画像別の誤差は右 IR の予測 RMS。チェックを外すと除外して再計算する。「候補を保存」で採用した内点と時刻、マス幅、計算結果を新しい ID に保存する。保存前の選別は画面を離れると失われる。
6. 「rosbag」では Notebook に受信した bag を選び「画像を抽出」する。元画像から重複を除いて再検出し、Live と同じ選別・比較ができる。Live で選別した組と一致するとは限らない。既存の「保存した候補」からは、保存済みの内点で同じ計算を再現できる。元画像そのものは候補に含めない。

### 基準値と比較の読み方

- Jetson の校正プロファイルで起動時に SDK から個体番号・ファームウェア・各カメラの内部パラメータ・カメラ間の変換を読み、`/camera/calibration/reference` に発行する。カメラ校正用の bag にはこのトピックも記録する。SDK に対する校正の書き込みや工場リセットは行わない。
- Notebook が Live で初めて画像を受けたとき、または bag の内点抽出が成功したときに、SDK 値と配信された CameraInfo を保存する。個体番号・カメラ構成・解像度ごとに最初に取得した値を保持する。古い bag を最初に開いた場合はその記録が初回値になる。
- 出荷後に再校正されたかどうかを SDK の現行値だけで判断しない。出荷時から未変更と確認できる場合のみ、観測停止中の「記録値を出荷時基準に登録」で利用者確認済みとする。この指定は同じ個体・構成では上書きできない。不明な場合は初回値のまま比較できる。
- すべての比較列で同じ採用画像を使う。各モデルの左 IR で盤面姿勢を求め、カメラ間の変換から右 IR と RGB の内点を予測し、検出点までの二次元距離の RMS を求める。左右 IR の基準には整列済み画像の P、RGB には対応する K と D を使う。過去候補は同一個体・モード・解像度に絞る。別撮影の内点に過去の候補を適用すると、未使用の姿勢で確認できる。VO ドリフトの改善は別途走行 bag で検証する。
- SDK 情報を含まない古い bag では、利用できる CameraInfo を保持する。右 IR の基線長は整列後の P から有効に得られるときだけ比較する。個体が不明な場合の出荷時登録・過去候補比較や、外部パラメータのない RGB の基準評価は行わない。
- 基準値・候補は Notebook の `/data/results/runs/camera_calibration/studio/`、bag 抽出の中間データは `/data/results/runs/web/camera-frames/` に保存する。CLI 単独の結果は従来の別ファイルとして残る。
