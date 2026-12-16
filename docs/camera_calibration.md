# D455 の配信画像を校正する

Jetson の手動 bringup で停止中に校正板を撮影し、Notebook で校正候補を算出する。走行用の解像度ごとに記録する。左右 IR は `image_rect_raw` なので、推定できるのは整列後の画像上の有効な内部・外部パラメータ。D455 の工場設定、ROS の CameraInfo、車体取付 TF、既存の地図に変更は加えない。

| 記録・解析モード | 必須の画像 | 計算するカメラ間の変換 |
| --- | --- | --- |
| Stereo calib（`stereo_calib`） | infra1・infra2 | 左 IR → 右 IR |
| Stereo + RGB calib（`stereo_rgb_calib`） | infra1・infra2・color | 左 IR → 右 IR、左 IR → RGB |

記録は上記の各 CameraInfo と `/tf_static` も必須。Stereo は color が起動していても RGB 画像を保存しない。Stereo + RGB で記録しておけば後から Stereo のみでも解析できる。既存の `calibration` は車両校正に使う。

## 1. 準備

- Jetson は Docker 起動後にホストから `./scripts/build.sh --packages-up-to atd_bringup` を実行する。
- Notebook は OpenCV を含む更新後の Docker イメージをビルドし、コンテナを再作成する。ホストから `./scripts/build.sh --packages-up-to atd_sensors` を実行する。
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
