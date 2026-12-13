# atd_ftg

Depth の3D点と円弧に沿った車体箱を使い、地図なしで通過可能な進路を選ぶ。Gazebo の `ftg-3d` は `atd gazebo prepare` で専用イメージへインストールした C++ ノードを自動起動する。Gazebo の Depth を ROS へ渡し、ノードの出力を模擬車両モデルへ戻す。D455 でも同じノードを使う。

前方の複数断面で左右の境界が連続して見える場合は、中点列から先読み目標を推定する。遠い目標に届く候補がなければ、手前の目標を試す。片側しか見えない場合は、直近1秒以内に両壁から観測した幅で中央を推定する。幅が不明な場合は、見えている壁に車体が近づきすぎる軌道に減点する。停止距離と3D通過判定は各方式に適用する。 中央推定ではカメラから見て同じ水平方位の手前の点を優先し、低い壁越しに見えた奥の点を境界候補から除く。除外数は `boundary_foreground_rejected` に出る。3D通過判定には奥の点も含める。境界の根拠が足りなければ既存のFTG採点を使う。`~/status` の `center_mode` は両壁、直近の幅、片壁からの余裕、従来のギャップ採点を区別する。中央を使ったときは車体基準の `center_target_m` と軌道の横ずれ `center_error_m` も出る。

## ROS 2 ノード

コンテナ内でビルドし、インストール済みの環境を読み込む。実行ファイルは `depth_ftg`、コンポーネントは `atd_ftg::DepthFTGNode`。

```bash
atd-build --packages-up-to atd_ftg
source /workspaces/isaac_ros-dev/install/setup.bash
ros2 run atd_ftg depth_ftg --ros-args \
  -r '~/depth:=/camera/camera/depth/image_rect_raw' \
  -r '~/camera_info:=/camera/camera/depth/camera_info' \
  -r '~/odometry:=/localization/rpm_imu/odom'
```

D455 の Depth を有効にし、カメラの optical frame から後輪軸中央の `base_link` への TF と、現在の車速を含むオドメトリを配信する。例の RPM/IMU オドメトリは初回の回転検出後に配信を開始するため、静止から評価する場合は停止中も新しい車速ゼロを配信する入力を指定する。bag を使う場合は `-p use_sim_time:=true` と再生側の `/clock` を使う。

| トピック | 型と内容 |
| --- | --- |
| `~/depth` | `sensor_msgs/msg/Image`。整列済み Depth の `16UC1` (mm) または `32FC1` (m) |
| `~/camera_info` | `sensor_msgs/msg/CameraInfo`。画像と同じ光学フレーム、解像度の投影行列 |
| `~/odometry` | `nav_msgs/msg/Odometry`。`child_frame_id` は車体フレーム。前進速度とヨーレートを使用 |
| `~/target_twist` | `geometry_msgs/msg/TwistStamped`。車体座標の目標前進速度と目標ヨーレート。既定名は `/depth_ftg/target_twist` |
| `~/status` | `std_msgs/msg/String`。FTG の状態・入力時刻・通過距離などの診断 JSON |
| `~/preview` | `std_msgs/msg/String`。購読があるとき最大 5 Hz で、選択円弧、中央の目標点、入力車速、障害物を 10 cm 区画にまとめた平面観測をJSONで配信。標準の車体座標は後輪軸中央を基準とする。 |

起動時に `depth_preview` を有効にした場合だけ `~/preview` に `depth` を追加する。既存の Depth 入力を最大 128×96 に等間隔で間引き、mm 単位の16進4桁（0 は欠測）で行優先に格納する。640×480 のとき画素部分だけで 49,152 bytes/回。時刻、間引き倍率、縮小後の内部パラメータ、光学中心と右・下・前の各単位ベクトルを添付。車体座標の z は後輪軸高を加算済み。入力待ち時を除き、計画と同じ時刻の画像を使う。カメラ情報・TF・新しい画像がない場合は null を送る。画像を別途購読せず、コピーと文字列化はプレビューの送信時だけ発生する。

Notebook の床面推定は前方 0.3〜2.1 m、左右 0.85 m 以内、設定床から ±14 cm の候補を 5 cm 格子で均等化し、RANSAC と最小二乗法で平面を当てる。残差 12 mm 以内の支持が 48 区画未満または 55% 未満、広がり不足、過大な傾きや残差の場合は保留する。観測用の推定条件は FTG の走行閾値とは独立している。

制御目標は平坦路面を前提とする。Depth またはオドメトリが未受信・150 ms超、TFが使えない場合や候補がない場合はゼロ速度を配信する。既定では D455 の欠測値は未知として扱う。

`~/status` と `~/preview` の `diagnostics` には入力待ち理由 `issue`、必要停止距離 `required_m`、通過候補数 `passed`、各除外候補の初回の判定 `rejected` を含める。入力待ちでは候補を評価しない。候補ごとに、車体余裕込みの干渉 `obstacle`、Depth 欠測 `missing`、視野外・近すぎる位置 `outside`、奥まで見通せない位置 `occluded` を `[理由, x, y, z]` で記録する。x は前方、y は左方、z は床からの高さ（m）。探索距離自体が不足する場合は `["horizon"]`。欠測・視野外・奥行き不足では確認を試みた位置を記録する。

Jetson の bridge は `/depth_ftg/status` の直近40件のゼロ目標を一時保持し、`/atd_ftg_drive/status` の `zero_plan_ns` と同じ `stamp_ns` の判定を停止理由と一緒に保持する。プレビューの間に起きた経路消失も記録対象となる。ログは `plan_ns` で照合できる。目標ゼロへの遷移時に理由を出し、継続中の同様の警告は1秒間隔に抑える。表示のための画像・IMUの追加購読は行わない。

起動時パラメータ `wheelbase`、`vehicle_length`、`vehicle_width`、`rear_axle_to_rear`、`rear_axle_height`、`body_height` は m、`steering_limit` は rad、`speed_limit` は m/s、`speed_tau` は s、`deceleration` は m/s²。既定値は Gazebo の仮定値。実車では実測した寸法と減速特性を指定する。Jetson の `ftg-drive` は専用の車両インターフェースが FTG の目標と RPM＋IMU 車速を購読し、操作権の確認後に低速前進を行う。[起動と校正の手順](../../../docs/bringup.md#ftg-の低速走行)

## 試験用の Depth フィルタ

ROS パラメータ `depth_filter`（既定 false）を `ftg_depth_filter:=true` で有効にする。可視化の有無とは独立。すべて当該フレームだけで処理し、過去画像の流用や画素の書き換え、TF・設定値の自動更新はしない。下記は合成画像で確認した試験値。

- 視認確認点の中心が有効なら従来の奥行き判定を維持する。欠測時だけ元解像度で 3×3 と 5×5 のマスク和を求める。手前の点が1つでもあれば `occluded`。窓全体が画面内、周囲8点すべてと5×5のうち22点以上が有限正値、最遠 5 m 以内かつ最近距離の1.15倍以内、対向4組それぞれの逆深度平均が内側8点の逆深度平均の ±1.5% 以内の場合だけ孤立欠測の先を視認可と推定する。その他は `missing`。
- 床候補は元画像の8画素間隔、前方 0.30〜2.1 m、左右 0.85 m 未満、設定床から ±80 mm 以内でカメラより25 mm以上低い点を5 cm格子で均等化する。64回の RANSAC と最小二乗で平面を推定。残差 ±6 mm に48区画以上かつ70%以上、近・遠それぞれ左右に支持があり、RMS 4 mm 以下、勾配 0.05 以下、光学中心直下のずれ ±20 mm 以内で採用する。推定保留なら従来の床閾値を使う。
- 障害物抽出はフィルタ有効時のみ全画素を対象にする。床推定範囲内かつ推定床高が ±20 mm 以内の位置で、設定床から +12 mm 超〜+20 mm 以下の点は推定床から ±6 mm 以内なら除外する。固定閾値以下でも推定床から +12 mm を超える点は追加する。車体上端や停止距離は変更しない。
- `diagnostics.depth_filter` の `missing` は全候補で中心欠測に遭遇した延べ回数。`recovered` は通過、`foreground` は近傍遮蔽、`valid3/valid5` は各窓の有効点数の合計。重複照会を含む。`floor_removed/floor_added` はボクセル化前の増減点数。`floor` は採用時だけ含み、`delta_m` は推定光学中心高から設定光学中心高を引いた値。前後・左右の傾斜は床の見かけの勾配で、カメラの取付角誤差と路面の傾斜を区別できない。
