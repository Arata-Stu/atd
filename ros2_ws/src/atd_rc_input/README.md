# atd_rc_input

Pico の検査済み USB telemetry を受け、プロポの補助CHをJetson側の役割へ割り当てる C++20 component / standalone node。CH1・CH2 と Pico が報告した操作権チャンネルを役割候補から除く。手動走行やPico設定を書き換える処理は持たない。

`vehicle/pico/telemetry`（`atd_interfaces/msg/PicoTelemetry`）を購読し、`rc/status`（YAML String、10Hz）と `rc/events`（`OperatorEvent`）を配信する。記録役割の安定した Low→High で RECORD_START、High→Low で RECORD_STOP、VGL再照合役割の安定した Low→High で VGL_TRIGGER を出す。反転で物理スイッチの向きを交換できる。予備役割は状態のみを配信する。

記録メモは安定した Low→High で RECORD_MARK と押下開始時刻を配信する。1秒の保持を確認すると RECORD_MARK_LONG を同じ時刻で配信する。再接続、設定中、入力の途絶では保持の判定をリセットする。[記録と解析](../../../docs/recording.md#プロポで記録メモを付ける)

設定は `/data/results/runs/input/propo.yaml` に保存する。`roles.recording / record_mark / vgl_trigger / auxiliary_1 / auxiliary_2` は未割当(0)または操作権を除く CH3〜CH16、重複不可。6chを基本としつつ、10chプロポの入力も同じ型で扱える。全て未割当から始め、既存の version 1 で `record_mark` や `vgl_trigger` が省略されていれば未割当として扱う。各役割の `low_threshold / high_threshold` はrawの0〜2047で低側 < 高側、`inverted` はbool。閾値700／1300と `debounce_ms=100` は初期候補で、実入力に合わせてUIで設定する。UIのPWM相当値（µs）は監視用の換算表示で、役割の閾値やPicoの校正・出力設定は変更しない。

`~/configure`（SetBool）で役割イベントの生成を中断し、`~/reload_profile`（Trigger）で検証済みファイルを反映する。保存・再読込・再開は個別操作。再開には有効なプロポ信号が必要。設定モードはPicoの手動操作を止めない。起動・再接続・設定変更・入力途絶の後は現在のスイッチ位置を取り直し、保持されている位置から記録イベントを生成しない。

元の入力stampを保持し、USB stream/session・sequence・board時刻・S.BUSフレーム数の進行・flags・50msの受信期限を検査する。telemetryだけが再配信されても古いS.BUSを新しい操作にしない。USB受信は最大250msで失効する。steady clockの監視とROS時刻の元stampを区別する。スイッチの中間帯ではイベントを生成せず、最後の安定位置を保つ。

通常は Jetson で `./scripts/build.sh --packages-up-to atd_web_bridge` 後、`./scripts/bringup.sh input` でPico受信・Joy・役割設定・監視bridgeを起動する。単体は `ros2 launch atd_rc_input rc.launch.py`。component は `atd_rc_input::RcInputNode`、node/executable は `atd_rc_input_node`。

`test/test_core.cpp` はROS非依存で変化検出・debounce・再接続・入力失効・CH変更を検証し、`test/test_profile.py` はschemaと永続保存を検証する。ROS build・DDS/service結合・USB実機・プロポ実信号・実車は別途検証する。
