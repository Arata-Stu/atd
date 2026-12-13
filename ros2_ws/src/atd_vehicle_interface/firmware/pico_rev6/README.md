# Rev6 / Raspberry Pi Pico ファームウェア

**v0.3.0-cal**（v0.2.0-led-bench ベース）。対象は **JPBB Rev6のRP2040版Raspberry Pi Pico**。本体の緑色LED（GP25）で接続・制御・異常の6状態を表示します。[LEDの見方](LED_SIGNALS.md)

取り込み元は `/Users/at/project/tools/pcb/kart_bridge_board/firmware/releases/pico_rev6_v0.2.0_led_bench_2026-11-20/` の `source/firmware/` です。ATD 側で操作権チャンネルと、受信機・操舵・ESC 端点の校正機能を追加しました。共通の JPB1 通信コードはこのディレクトリの `src/`・`include/` に、そのテストは `tests/test_protocol.c` に配置しています。親の `firmware/COLCON_IGNORE` で ROS と Pico のビルドを分けています。

取り込み時にATDでホストテスト（UBSan併用）、LEDの点滅と制御状態の遷移、リリース同梱のネットリストとのGPIO 11信号照合を確認しました。RP2040向けに再ビルドしたBINとUF2は配布版とバイト単位で一致しました（UF2のSHA-256 `fc666b3353fd694a43a33b59f481e97beca6820e605fbd81b228a5ac1a5cd050`）。上記のハッシュは取り込み時のものです。v0.3.0-cal は実機書き込み・電源断復旧・LED・PWM 波形・走行を検証していません。

## 今回決めた動作

| 項目 | 仕様 |
| --- | --- |
| サーボ／ESC出力 | 両方100 Hz。1000〜2000 µs 内で個別に端点を設定。直進操舵は設定可能、ESC の中立は1500 µs |
| 手動 | SBUSのCH1＝操舵、CH2＝ESCをPicoでPWMへ再生成 |
| 操作権切替 | 既定 CH5。低側＝プロポ、高側＝Jetson許可。3段式の中央は操作権未確定 |
| Jetson停止中 | ESCの公称6 V BECだけでPicoと受信機が動き、手動操作可能 |
| 受信機なし | 起動後一度もSBUSを検出していない場合、Jetson／DualSense操作を許可 |
| 受信機喪失 | 一度検出した後は、再起動まで受信機必須。USBだけの操作へ自動移行しない |
| USB | 同じ物理USBからCDC0＝既存JPB1制御、CDC1＝センサ情報・校正の2ポート |
| RPM | 立上り相当エッジの累積数・時刻・周期を取得。PPR未確定なのでRPM値を推定しない |
| IMU | 未選定。CS High、SPI無効で待機。モデル固有のドライバは今後追加 |

CHとは受信機が送る操作値の番号です。操作権チャンネル（既定 CH5）には標準車両の3段式または2段式スイッチを割り当てます。中央（1300 µs 超〜1700 µs 未満）が約100 ms続くと、Rev6は操作権未確定（`MODE_UNKNOWN`）を報告します。切替中は直前の経路が残るため、中央を非常ブレーキとして使わないでください。「Jetson許可」はDualSenseを含むJetson側制御に操作権を渡す意味です。

**受信機なし運転にもESC/BECは必要です。** USBだけではサーボ・ESC用電源は供給されず、電圧保護回路が出力を抑止します。手動にもPicoの動作が必要で、ハードウェアのPWM直通経路はありません。

## 受信機校正を反映する

初回にこの版の UF2 と対応する Jetson 側ソフトを導入します。以降、校正値の変更には再ビルドも UF2 の書き直しも不要です。

1. Studio の「コントローラ → プロポ・Pico → 受信機の PWM 校正」で、プロポの中立・端点を測定して下書きを確認します。S.BUS raw、Pico の換算値・出力指令、端子で実測したパルス幅は別の値です。受信機の中立には計測時の送信機トリムも含まれます。以後トリムを変えた場合は再計測してください。
2. Pico の USB 給電を維持したまま ESC/BEC を切ります。基板は電圧正常信号 Low、出力無効、BEC の実測換算値 1 V 未満を確認します。条件が満たされるまで変更を拒否します。
3. 「RAM に適用」で基板の現在値を変更し、読戻しを確認します。「基板の既定値に戻す」はビルド時の既定を、「Flash から復元」は保存済み設定を RAM に読みます。どちらも Flash は書き換えません。
4. 次回起動後も使う場合は「Flash に保存」を実行します。対象は現在の RAM 設定です。保存結果と世代を確認するまで USB を抜かず、ESC/BEC も入れません。変更前の CDC0 走行セッションは再接続します。
5. ESC 自体の中立・端点の学習と、車体が直進する操舵 PWM の実車確認は別工程です。[車両校正手順](../../../../../docs/vehicle_calibration.md#収録前に-pwm-の基準を合わせる)も参照してください。

### 入出力の対応

CH1・CH2 の raw はそれぞれ 0〜2047 の [最小, 中立, 最大] を使います。中立±deadband の内側は両端を含めて 1500 µs 相当に固定します。deadband は軸別に 0〜255 raw で、中立から各端点までの幅未満です。外側は raw の小さい側から区間ごとに直線補間し、進んだ量を整数 µs に四捨五入します。範囲外は端点に制限します。操作権の換算には適用しません。

- CH1 は 1000〜2000 µs 相当に変換した後、直進 PWM と 1500 の差を加算し、サーボ端点内に制限します。例えば直進 1516 µs に設定すると中立から +16 µs です。DualSense と自動走行は Jetson が基板報告に基づいて補正し、Pico は HOST 操舵の端点を制限します。補正を重ねないため、HOST の指令値は最終 PWM を表します。
- CH2 は標準極性で raw 最小が前進側の ESC 最小、raw 最大が制動・後退側の ESC 最大です。中立は 1500 µs 固定です。
- サーボと ESC の各端点は 1000〜2000 µs 内で、最小 < 1500 < 最大を満たす値です。直進 PWM もサーボ端点の内側に設定します。HOST の許可・待機・異常時の中立値は両軸とも 1500 µs です。出力無効時にはパルスを停止します。

### ビルド時の設定

操作権チャンネルと信号の向きは引き続きビルド時に決めます。標準車両の操作権は既定の CH5、`JPBB_AUTHORITY_CHANNEL` は 3〜16 です。プロポでも同じチャンネルに 2 位置スイッチを割り当てます。

標準の既定値は両軸の raw が 172／992／1811、deadband が 0、操舵直進が 1500 µs、各端点が 1000／2000 µs です。旧形式の `atd.receiver.v1` JSON で raw と直進 PWM のビルド既定を変更する場合は、リポジトリのルートから次を使えます。

```bash
JPBB_AUTHORITY_CHANNEL=5 bash ros2_ws/src/atd_vehicle_interface/firmware/pico_rev6/scripts/build.sh --receiver "$HOME/Downloads/receiver-v1.json"
```

Studio 標準の `receiver.json` は v2 です。Studio で読み込み、RAM に適用してから保存します。`--receiver` は旧形式の `receiver-v1.json` 専用です。

直進 PWM だけを変更するビルドでは `JPBB_SERVO_NEUTRAL_US`（1001〜1999）も使えます。`--receiver` との併用はできません。指定を省略するとビルド既定は標準値に戻ります。起動時は有効な Flash 保存値を優先するため、既定値の変更を採用するには「基板の既定値に戻す」で確認し、必要に応じて保存してください。

## 書き込み

1. ESC/BECを切り、PicoのBOOTSELを押しながら、データ通信対応Micro-BケーブルでPCへ接続します。
2. 表示される`RPI-RP2`ドライブへ **`jpbb_pico_rev6.uf2`** をコピーします。
3. 自動的に再起動します。OSの起動やUSB接続待ちは行いません。

通常更新は、ESC/BECを切りUSBを接続した状態でCDC1へ`BOOTSEL`と改行を送ることでも行えます。BEC ADCが1 V未満かつ電圧正常信号がLowの場合だけ受理します。初期化中はADCが未測定なので拒否します。1200 baud変更だけでは再起動しません。ファームウェア破損時はPico本体のBOOTSELを使います。

Jetson/Linuxでは2ポートが現れます。`ttyACM0/1`という番号は接続順で変わるため、`/dev/serial/by-id/`の **`if00`側を制御、`if02`側をセンサ** に使用します。シリアル番号はPicoの固有IDです。USBの列挙名は`JPBB Rev6 Pico`。旧STM32用のデバイスパスは選び直してください。CDCのbaud設定値はUSB実効速度やPWM周期を変更しません。

## 制御と異常復帰

1 ms周期のタイマー割込みで制御状態とPWMを更新します。UART受信も割込み処理です。USB送受信・診断ADCはmainで処理し、USB送信を待ちません。RPMはより低い割込み優先度とし、エッジ状態の更新だけ短く排他します。IMUの未接続は走行禁止条件にしません。

| 条件 | 動作 |
| --- | --- |
| 起動／電圧異常 | サーボ・ESC信号端子はLow、パルスなし |
| 電圧正常に復帰 | GP9 Highを100 ms確認。以前のHOST指令を破棄 |
| 手動選択 | 操作権チャンネルの相当値1300 µs以下を40 ms確認 |
| Jetson許可 | 操作権チャンネルの相当値1700 µs以上を100 ms確認 |
| 操作権チャンネルの中間値 | 100 ms継続で不明扱い。常用するSTOP位置ではない |
| SBUS failsafe flag | 直ちに有効受信を解除、HOSTもdisarm |
| SBUS frame_lost flag | そのフレームを制御に使わず、前回正常値を最大50 ms保持 |
| SBUS正常値が50 msを超えて古い | 受信失効、HOSTもdisarm。操作権チャンネルの確認時間を待たない |
| USB断／リセット／suspend | HOSTをdisarm。手動は継続可能 |
| HOST指令が200 msを超えて古い | 中立、HOSTをdisarm |
| heartbeatが500 msを超えて古い | 中立、HOSTをdisarm |
| 制御割込みが止まる | ハードウェアwatchdogが約100 ms設定でリセット |

HOST開始／再開には、現在の電源・USB・プロポ許可が正常な状態で、**新しい中立のHOST要求**が必要です。過去の走行指令、再接続後の非中立指令だけでは再開しません。一度でも構造正常SBUSを検出すると、failsafe/frame_lost付きの最初のフレームでも受信機を必須とします。

電源異常はGP9のLowと、GPIOハードウェアが記録した立下りを監視します。サンプリング間の短いLowも復帰待ちの対象にする設計です。独立回路によるPWM遮断・クランプはファームウェアとは別に動きます。実際に捕捉できる最小パルス幅と電源切替波形は未測定です。

PWM更新は次の周期境界へ反映されるため、ソフトウェアの判定後、端子波形への反映に最大約10 msを見込みます。中立1500 µs、パルス停止、実車の停止・制動は同じ意味ではありません。ESCの校正と実動作を確認してください。100 Hzはユーザーが選択した設定であり、TBLE-04SRのメーカー保証上限を確認したという意味ではありません。

通常の watchdog 更新は制御処理で行います。出力停止中に Flash を書く間だけ 1500 ms に延長し、書き込み後に 100 ms へ戻します。ただしPico停止前にPWM peripheralが最後の値を繰り返す時間は残ります。独立したファームウェア生存監視回路はありません。またRPMへの大量ノイズでmain処理が飢餓になる限界は残り、実入力周波数・負荷・ノイズの実測が必要です。

## 実配線との対応

| 機能 | GPIO | Pico物理端子 |
| --- | --- | --- |
| SBUS UART1 RX | GP5 | 7 |
| 操舵PWM／ESC PWM | GP6／GP7 | 9／10 |
| 電圧正常 | **GP9** | **12** |
| SPI SCK／MOSI／MISO | GP10／11／12 | 14／15／16 |
| IMU CS／INT | GP13／14 | 17／19 |
| RPM | GP15 | 20 |
| BEC ADC | GP26／ADC0 | 31 |
| USB VBUS検出 | GP24 | Pico内部接続 |

以前の資料のGP8表記は誤記です。最終ネイティブネットリストでは物理12番＝GP9であり、GP8は未接続です。製造用Gerber・配線は変更していません。

SBUSは基板で反転済みのため、UARTは通常極性の100000 baud・8E2を使います。PWMも基板の反転段に合わせてGPIO側を反転します。GP26の電圧換算は100k/47kの分圧、`ADC × 3.3 V / 4096 × 147 / 47`。未校正の診断値で、電源正常判定にはGP9を使います。

公称6 V BEC、設計上限6.3 Vの構成です。IMU端子は3.3 V専用・設計消費電流10 mAまで。RPM端子の電源はBECそのままなので、5 V専用センサにはそのまま供給できません。RPM入力RAW側にはプルアップがなく、オープンコレクタ出力のセンサは別途適合確認が必要です。

## USBの契約

CDC0は既存のASCII JPB1を維持します。状態20 Hz、ホストの想定指令100 Hzです。

```text
JPB1,C,seq,steering,throttle,reverse,brake,flags,CRC
JPB1,S,seq,rx1,rx2,rx3,servo,esc,vbec,selector,active_path,fault_bits,CRC
```

CRCは末尾のCRC区切りより前に対するCRC16/CCITT-FALSE（初期値FFFF、多項式1021）。4桁hex、CRLFで送信します。`rx1/2/3`は操舵・ESC・権限のµs相当値で、SBUS raw値ではありません。Sのseqは基板の状態送信カウンタです。従来互換のためCの重複・逆順seqの拒否は加えていません。

HOST値はsteering −1000〜1000、throttle/reverse/brake 0〜1000。操舵は`1500 + steering/2`をサーボ端点内に制限します。前進は`1500 - throttle × (1500 - esc_min) / 1000`、後退／brake は`1500 + value × (esc_max - 1500) / 1000`です。除算は整数の 0 方向への切り捨てです。throttleとreverseの同時非ゼロは拒否、brakeは従来どおり優先します。ホスト既定の操舵反転に重ねて反転しません。

flags bit0＝指令有効、bit1＝HOST要求。新しい中立要求は4つの操作値が厳密に0、flags=3です。flags=1の中立はdisarm兼異常履歴のクリアです。

`selector`は0＝プロポ、1＝HOST許可、`active_path`は0＝待機、1＝手動、2＝HOST、3＝異常。fault bitsはbit0電源、1 USB、2受信喪失、3切替不明、4受信failsafe、5指令timeout、6heartbeat timeout、7指令値異常、8校正記録破損による出力禁止です。過去のHOST異常は、新しい有効な中立指令または正常な手動操作で解除します。現在の電源・受信異常は解消まで残ります。

対話コマンド`PING / HEARTBEAT / STATUS / HELP / MANUAL / SET / STREAM / AUTO`も使えます。`SET 1500 1500`→`AUTO`でHOSTをarmし、以後200 ms以内に`STREAM <servo> <esc>`、500 ms以内に`HEARTBEAT`を送ります。`MANUAL`はHOSTの解除で、実際の手動選択はプロポスイッチに従います。SET と STREAM が設定端点の外を指定すると HOST を解除します。JPB1のSは最初のCを受けてから送信します。

CDC1 の `INFO` は版名 `v0.3.0-cal`、`RX_RAW`（CH1 と CH2 の順に各 3 点）、`CAL=JPC1` と `FLASH` を返します。CDC0 の `STATUS` と CDC1 の `INFO` は共通で `AUTH_CH`、`SERVO_NEUTRAL_US`、`PWM_LIMITS`（操舵最小・最大、ESC 最小・最大）を返します。読み取り専用の`LED`で現在の表示状態と電源・受信・USB・arm・faultを確認できます。初期状態ではセンサstreamはOFFです。`STREAM ON`で100 Hz（10 ms周期）の`JPX1,T`を送信し、`STREAM OFF`で終了します。ATD の監視用nodeはCDC1へ`INFO`と`STREAM ON`を送り、全16chを受け取ります。更新時は先にJetson側の `atd_vehicle_interface` を更新・ビルドしてください。更新済みnodeは旧版の50 Hz応答も受理します。

```text
JPX1,T,seq,board_us,sbus_age_ms,sbus_frames,sbus_lost_frames,sbus_failsafe_frames,uart_errors,flags,
ch1,...,ch16,rpm_edges,rpm_last_us32,rpm_period_us32,rpm_period_recent,rpm_seen,
vbec_mv,power_ready,sbus_fresh,active_path,fault_bits,tx0_dropped,tx1_dropped,rx0_rejected,rx1_rejected,CRC
```

上記は説明のため改行していますが実際は1行、CRC以外40フィールドです。`board_us`は起動からの64 bit時刻。`sbus_age_ms`は最後の構造正常フレームからの時間で、未受信時4294967295。flags bit0/1＝digital CH17/18、bit2＝frame_lost、bit3＝failsafe。ch1〜16は最新フレームのraw 0〜2047で、`sbus_fresh`とは分けて解釈します。UART errorsはreset callback回数で、同じUART障害を複数回数える場合があります。

RPMは外部立上り相当の累積エッジ数と32 bit µs時刻・周期です。時刻とcountはwrapします。周期の新鮮さは`max(1秒, 前周期×3)`で失効し、最初の1エッジだけでは周期を有効にしません。無パルスは停止・断線を区別できません。IMUデータは送っていません。

両ポートとも有限bufferです。送信FIFOが不足したフレームは丸ごと捨て、制御を止めません。過長行やNULを含む受信行は区切りまで捨て、切り詰めた文字列を指令として受理しません。

### CDC1 の JPC1 設定コマンド

CRC は JPB1 と同じ CRC16/CCITT-FALSE、行末は CRLF です。id・revision・generation は 10 進 uint32 です。values は次の順に並べた 13 個の 10 進整数です。

```text
steer_low,steer_mid,steer_high,throttle_low,throttle_mid,throttle_high,steer_deadband,throttle_deadband,servo_min_us,servo_neutral_us,servo_max_us,esc_min_us,esc_max_us

JPC1,id,GET,CRC
JPC1,id,APPLY,revision,values,CRC
JPC1,id,SAVE,revision,CRC
JPC1,id,RESET,revision,CRC
JPC1,id,RESTORE,revision,CRC

JPC1,id,OK,revision,generation,dirty,values,CRC
JPC1,id,ERR,reason,CRC
```

- GET は通電中も使えます。変更系の各要求は直前の revision を必要とし、成功で revision が 1 増えます。再起動時は読み込んだ generation から始めます。再接続後や応答欠落時は GET で取り直してください。dirty は RAM と保存値の相違、または校正記録の破損による出力禁止を 1 で示します。
- エラーは `FORMAT`、`CRC`、`RANGE`、`STALE`、`POWER`、`FLASH` です。変更後、使用中の JPB1 接続には `ERR settings changed; reopen CDC0` を送り、STATUS の再取得まで HOST 要求を拒否します。プロポ必須のラッチは維持し、古い受信値・指令は捨てます。
- SAVE は 2 MiB Flash 末尾の独立した 4 KiB セクタ 2 個を使います。非アクティブ側だけを消去し、マジック・形式版・世代・値・CRC32 を 1 ページに書いて照合します。Flash 書き込み中は割り込みを止めるため、USB・S.BUS・RPM 計測に空白が生じます。正常な同値の再保存は消去せず世代も維持します。未保存時と破損スロットの修復時は同値でも書きます。
- `FLASH=EMPTY` は未保存でビルド既定を使用、`OK` は正常、`RECOVERED` は一方が破損し有効な側を採用した状態です。`CORRUPT` は両側に有効値がなく、消去済みでない記録がある状態です。この場合は内容を確認して SAVE が成功するまで出力を禁止します。generation=0 は有効な保存値がないことを示します。

## ビルド・設定・検証

ホストテストに必要なのは通常のC compilerとPython3です。ATD repo のrootから実行します。

```bash
fw=ros2_ws/src/atd_vehicle_interface/firmware/pico_rev6
bash "$fw/scripts/test.sh"
```

ホストテストの出力先は `pico_rev6/build/host-tests/` で、`JPBB_PICO_TEST_BUILD_DIR` で変更できます。通常C実行にUBSanを併用し、`JPBB_SANITIZE=0` で sanitizer なしにできます。GPIO照合に必要なCAD/netlistは同梱していません。未指定時は明示的に `SKIP` を表示します。実ファイルを照合する場合は次のように指定します。

```bash
bash "$fw/scripts/test.sh" --board-dir /path/to/hardware/kicad/kart_bridge_board_rev6
```

`JPBB_REV6_BOARD_DIR` 環境変数でも指定でき、その配下の `review/netlist.xml` と `rev6_interface_contract.json` を読みます。明示したファイルがない場合やGPIOが一致しない場合は失敗します。headerは常に取り込み先の `include/rev6_hal.h` を照合します。

ARM向けビルドには別途Arm GNU Toolchain、CMake、Ninja、Python3が必要です。公式[Pico SDK 2.3.1](https://github.com/raspberrypi/pico-sdk/releases/tag/2.3.1)を commit `079c6f39023649b154152db30f1d781e884879bc`、TinyUSBを `86ad6e56c1700e85f1c5678607a762cfe3aa2f47` に固定しています。SDKの取得は明示的な `bootstrap.sh` だけが行い、`build.sh` は既存SDKを検査して使います。

```bash
bash "$fw/scripts/bootstrap.sh"
bash "$fw/scripts/build.sh"
```

`CMAKE`、`NINJA`、`ARM_GCC_PATH`（gccのあるbinディレクトリ）、`PICO_SDK_PATH`でツール位置を指定できます。SDKは既定で `pico_rev6/.cache/pico-sdk/`、ARM出力は `pico_rev6/build/pico/`（`JPBB_PICO_BUILD_DIR` で変更）です。SDK・toolchain・build成果物はGitに含めません。既存SDKが固定commitと異なる場合は、その内容を置換せず停止します。UF2はSDK生成binからRP2040専用変換を行い、family ID・書き込みアドレス・全payloadの一致を検証します。Pico 2やPico W用には使いません。USB VID/PIDはTinyUSBの開発例CAFE:4002です。ビルド処理は書き込みを実行しません。

チャネルと向きは`include/rev6_core.h`の`REV6_SBUS_*`設定で変更できます。番号は0始まり（0＝CH1）。初期raw端点172／992／1811は仮の校正値で、実受信機の端点を確認してください。SPIの速度・mode・ODR・FIFO・サンプル時刻はIMU選定後に確定します。

ATDのホストテストはcore・sbus・transport・JPB1 protocol・JPC1 の一時適用と永続化・模擬 Flash 途中書き込みと破損復旧・非対称 PWM 端点での全 raw 値照合・CH入替/反転・UF2異常系を実行し、電源確認・USB/受信喪失・中立再arm・timeout境界・時計wrap・過長行破棄・RPM周期失効を確認します。外部boardを指定したときだけ最終ネットリストとのGPIO照合も実行します。旧STM32 control/layoutテストは移設版の対象に含めません。元READMEではmac環境でASan実行が停止したと記録されており、ASanの合格は示していません。ホストテストの合格は、実機の電源・通信・停止動作を検証したことにはなりません。

実機で確定すべき項目と記録欄は[初回確認](BENCH_CHECK.md)を参照してください。
