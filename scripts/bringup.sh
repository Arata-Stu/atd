#!/usr/bin/env bash
# 起動構成を選び、既存 Docker 内の ROS 環境で package の launch を実行する。
set -euo pipefail

usage() {
    cat <<'EOF'
使い方: scripts/bringup.sh [--dry-run] [--configure] [--dds shm|udp] [input|bridge|d455|joy-drive|manual|vslam|localization|autonomous|ftg|ftg-depth|ftg-scan|ftg-eye|ftg-drive|ftg-drive-depth|ftg-drive-eye|ftg-floor-imu|esc-trial|gazebo] [name:=value ...]

引数なし: fzf で起動構成を選択（未導入時は番号選択）
  input      Jetson の Joy・Pico入力、jtop、入力記録待機、観測・設定bridge
  bridge     観測・設定bridgeのみ。入力・役割 node は別途起動する
  d455       D455・車両TF（bridgeなし）
  joy-drive  DualSense で手動走行（操作権スイッチで切替、カメラなし）・入力記録待機
  manual     D455・車両TF・DualSense 手動走行・地図用記録待機
  vslam      保存地図なしの相対位置推定（tracking:=gyro_z|visual|vo|vio、infra_profile:=640x480x30|640x480x60|640x480x90）
  localization  地図と参照ラインを選び、手動走行中の自己位置・前方軌道・操舵計算・速度 FF＋PID を監視
  autonomous    対話メニューで地図走行／FTG評価／FTG低速走行を選択。地図走行ではプロポ／DualSense・記録プロファイル・地図・走行ラインを選択
  --tracking gyro_z|visual  車体基準の 6DoF 追跡。gyro_z は左右 IR と車体 Z 軸の角速度、visual は左右 IR のみ
  --ground-constraint true|false  車体基準の地面拘束（既定 true）
  --fixed-map-poses true|false    地図使用時の gyro_z ＋ cuvslam で保存姿勢を固定（既定 true）
  --slam-correction legacy|A|B|C|D  地図使用時の gyro_z ＋ cuvslam の補正反映条件（既定 C、2 cm または 0.2°）
  --gyro-bias-rad-s VALUE   gyro_z に指定する車体 Z 軸のバイアス [rad/s]。省略時はジャイロ受信開始から 1 秒間、車両を静止させてください
  ftg           左右IR・Depthで地図なしFTGの目標を計算（車両出力なし）
  ftg-depth     FTG評価＋Depth可視化（車両出力なし）
  ftg-eye       FTG評価＋目線スキャン、Depth可視化（車両出力なし）
  ftg-floor-imu 床面校正 · Depth単独／Depth＋IMU 比較（車両出力なし）
  ftg-scan      FTG評価＋高さ集約スキャン、Depth可視化（車両出力なし）
  ftg-drive-depth  FTG低速走行＋Depth可視化
  ftg-drive-eye    FTG低速走行＋目線スキャン、Depth可視化
  ftg-drive     地図なしFTGの低速走行（目標車速とスロットル上限を入力）
  esc-trial  ESC 試験用 bridge と Jetson の実行処理（既定 start_source:=ui、stop_source:=visual）
  gazebo     Notebook で Gazebo の /clock と左右画像を使ったステレオ Visual Odometry（use_sim_time:=true）
  monitoring:=off|light|diagnostic|trace  通信・性能監視（既定 off。bridge・esc-trial を除く）
  monitoring_discovery:=true  Light / Trace でも fastdds_transport_viz を使用
  monitoring_config:=絶対パス  監視の閾値 YAML
  --configure D455設定TUIを明示して開く（対話端末専用）
  --list     現在の起動構成を表示
  --dry-run  起動せず予定を表示。構成省略時は input。Notebookでも利用可能

例: scripts/bringup.sh input
    scripts/bringup.sh joy-drive
    scripts/bringup.sh joy-drive receiverless:=true
    scripts/bringup.sh input pico_serial:=PICO_SERIAL rc_profile:=/data/results/runs/input/propo.yaml
    scripts/bringup.sh bridge config:=/absolute/path/bridge.yaml
    scripts/bringup.sh --dry-run input propo:=false
    scripts/bringup.sh d455
    scripts/bringup.sh manual camera_serial:=D455_SERIAL enable_depth:=false
    scripts/bringup.sh autonomous recording_profile:=inputs
    scripts/bringup.sh manual recording_profile:=mapping
    scripts/bringup.sh manual recording_profile:=calibration
    scripts/bringup.sh vslam tracking:=vo monitoring:=light
    scripts/bringup.sh localization
    scripts/bringup.sh localization --tracking visual
    scripts/bringup.sh localization --tracking gyro_z --gyro-bias-rad-s -0.0012
    scripts/bringup.sh localization joy_drive:=true
    scripts/bringup.sh localization map_id:=course_a line:=centerline
    scripts/bringup.sh localization line:=custom
    scripts/bringup.sh localization lookahead_time_s:=0.5 max_lookahead_m:=2.0
    scripts/bringup.sh autonomous
    scripts/bringup.sh ftg-floor-imu ftg_emitter:=alternating infra_profile:=640x480x90
    scripts/bringup.sh localization camera_emitter:=alternating
    scripts/bringup.sh autonomous map_id:=course_a line:=centerline max_speed_mps:=0.4
    scripts/bringup.sh input recording:=false
    scripts/bringup.sh gazebo

FTG は対話端末かつ launch 引数なしなら D455 の IR エミッターを選べます。
ftg_emitter:=true|false|alternating で今回のみ ON/OFF/交互を指定できます（既定 OFF）。
manual / d455 / localization / 地図走行では camera_emitter:=alternating で交互発光します（既定 OFF）。
d455/manual は対話端末かつlaunch引数なしなら設定TUIへ進みます。
manual の設定TUIでは「記録プロファイル」と「IR エミッター」を選べます。固定ONは manual camera_emitter:=true。
launch引数あり・非TTYでは保存設定/指定値で直接起動し、--configureで明示編集できます。
保存先: /data/results/runs/bringup/d455.yaml（camera_config:=絶対パスで変更）
既定要求: Infra左右640x480@90、RGB640x480@30、accel200Hz/gyro400Hz ON、Depth OFF。
対応可否はJetson上の実機SDK照会で検査し、未対応時に自動変更しません。
標準車両の操作権スイッチは CH5 です。使用中のチャンネルは「コントローラ → プロポ」で確認できます。
joy-drive/manual はスイッチが HOST の時に Jetson の USB 制御ポートから DualSense の操作を Pico に送ります。
プロポ側では Pico が CH1/CH2 で運転します。manual を監視専用にするには joy_drive:=false を指定します。
localization は既定で監視専用です。DualSense 走行を併用するには joy_drive:=true を指定します。
autonomous の速度上限は max_speed_mps で指定します（既定 5.0 m/s、校正範囲内で最大 10.0 m/s）。操作権スイッチをプロポ側に戻すと Pico が手動操作を引き継ぎます。
対話端末では切替操作をプロポ／DualSenseから選びます。joy_modes:=false|true の明示指定で選択を省略できます。非対話の既定はプロポです。
自動走行用の実測校正は auto_calibration_path:=/data/results/runs/vehicle/auto_drive.yaml、速度 FF 表は feedforward_path で指定します。
Rev6 が 1 台であればポートは自動選択します。複数台の場合は pico_serial:= で対象を指定します。
Pico テレメトリの配信 QoS は pico_telemetry_qos_depth:=1〜100 で上書きできます（標準 50）。
制御ポートを明示するには手動走行で joy_drive_port、自動走行で auto_drive_port に CDC0 の by-id パスを指定します。
録画はJoy・プロポの割当操作で開始します。
記録設定: recording_profile:=mapping|calibration|inputs|stereo_calib|stereo_rgb_calib、recording_config:=絶対YAMLパス。
録画キャッシュ上限は recording_max_cache_bytes:=268435456 のようにバイトで指定できます（256 MiBの例）。
左右 IR 画像の録画購読深さは recording_stereo_ir_queue_depth:=10 または 50 で指定できます。
左右 IR 画像の録画購読信頼性は recording_stereo_ir_reliability:=best_effort または reliable で指定できます。
manual の既定は recording_placement:=separate、左右 IR の録画購読は reliable・深さ10です。
録画比較では recording_placement:=shared で D455 と recorder を同じプロセスに配置できます。
calibration は車両モデル用の左右IR・CameraInfo・静的TF・加速度・角速度・Pico入力を必須にします。
manualの既定はmapping（左右IR必須）、joy-drive/inputはinputs（カメラ不要）。

起動済み Docker を使用します。先に scripts/dev.sh で起動してください。
実車構成は Jetson、gazebo 構成は Linux x86_64 の Notebook で実行します。
gazebo には atd_pc_dev と、同じ Notebook 上の「atd gazebo serve」が必要です。
Fast DDS SHM が既定です。UDP を使う場合は serve と bringup gazebo の両方に --dds udp を指定します。
シミュレーション専用 ROS domain の既定値は 74。ATD_GAZEBO_ROS_DOMAIN_ID で両側に同じ値を指定できます。
終了は Ctrl-C。
EOF
}
fail() { printf 'ATD Bringup: %s\n' "$*" >&2; exit 1; }

task_root="$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
task_profile=''
task_dry_run=false
task_list=false
task_configure=false
task_gazebo_dds=
task_tracking_options=false
task_launch_arguments=()
task_menu=false
while (($#)); do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --dry-run) task_dry_run=true; shift ;;
        --list) task_list=true; shift ;;
        --configure) task_configure=true; shift ;;
        --tracking|--gyro-bias-rad-s|--ground-constraint|--fixed-map-poses|--slam-correction)
            [[ -n "${2:-}" ]] || fail "$1 に値を指定してください"
            task_tracking_options=true
            task_key="${1#--}"
            task_launch_arguments+=("${task_key//-/_}:=$2")
            shift 2 ;;
        --dds)
            case "${2:-}" in shm|udp) task_gazebo_dds="$2" ;; *) fail '--dds は shm または udp を指定してください' ;; esac
            shift 2 ;;
        --) shift; task_launch_arguments+=("$@"); break ;;
        --*) fail "不明な引数: $1（--help を参照）" ;;
        *:=*) task_launch_arguments+=("$1"); shift ;;
        *)
            [[ -z "$task_profile" ]] || fail '起動構成は一つだけ指定してください'
            task_profile="$1"
            shift ;;
    esac
done
source "$task_root/scripts/lib/bringup.sh"
if $task_list; then atd_bringup_list; exit 0; fi
source "$task_root/scripts/lib/detect_host.sh"
task_current_host="$(detect_atd_host)"
if [[ -z "$task_profile" ]]; then
    if $task_dry_run; then
        task_profile=input
    else
        [[ -t 0 && -t 1 ]] || fail '対話端末で起動するか、--list に表示される起動構成を指定してください'
        task_menu=true
        task_profile="$(atd_bringup_choose "$task_current_host")" || exit 0
        [[ "$task_profile" != quit ]] || exit 0
    fi
fi
if [[ "$task_profile" == autonomous && "$task_current_host" == jetson && -t 0 && -t 1 ]] &&
    ! $task_dry_run && ! $task_configure && [[ -z "$task_gazebo_dds" ]] && ((${#task_launch_arguments[@]} == 0)); then
    task_profile="$(atd_bringup_choose_autonomous)" || exit 0
    case "$task_profile" in autonomous|ftg|ftg-depth|ftg-scan|ftg-eye|ftg-drive|ftg-drive-depth|ftg-drive-eye|ftg-floor-imu) ;; *) exit 0 ;; esac
fi
task_target="$(atd_bringup_lookup "$task_profile")" || fail "未登録の起動構成: ${task_profile}（--list を参照）"
IFS=$'\t' read -r task_host task_package task_launch task_setup <<< "$task_target"
if $task_tracking_options && [[ "$task_setup" != map && "$task_profile" != vslam ]]; then
    fail '追跡設定は vslam / localization / autonomous の地図走行で指定してください'
fi
[[ -z "$task_gazebo_dds" || "$task_setup" == simulation ]] || fail '--dds は gazebo 構成で指定してください'
if ! $task_dry_run && [[ "$task_current_host" != "$task_host" ]]; then
    fail "${task_profile} は ${task_host} 上で起動してください"
fi
task_prompt_tracking=false
if [[ "$task_profile" == vslam || "$task_setup" == map ]]; then
    task_source=cuvslam
    if ! $task_dry_run && ! $task_configure && [[ -t 0 && -t 1 ]]; then
        if ((${#task_launch_arguments[@]} == 0)); then
            task_prompt_tracking=true
        elif ((${#task_launch_arguments[@]} == 1)) && [[ "$task_setup" == map && "${task_launch_arguments[0]}" == map_correction_source:=* ]]; then
            task_source="${task_launch_arguments[0]#*:=}"
            task_prompt_tracking=true
        fi
    fi
    if $task_prompt_tracking; then
        atd_bringup_tracking_menu "$task_profile" "$task_source" || exit 0
    fi
    task_source_seen=false
    task_tracking=
    task_gyro_bias=
    task_gyro_conflict=false
    task_ground=
    task_fixed=
    task_correction=
    for task_arg in "${task_launch_arguments[@]}"; do
        case "$task_arg" in
            tracking:=*)
                [[ -z "$task_tracking" ]] || fail 'tracking が重複しています'
                task_tracking="${task_arg#*:=}"
                case "$task_tracking" in
                    gyro_z|visual) ;;
                    vo|vio) [[ "$task_profile" == vslam ]] || fail '地図使用時は gyro_z / visual を指定してください' ;;
                    *) fail 'tracking の指定が不正です' ;;
                esac ;;
            gyro_bias_rad_s:=*)
                [[ -z "$task_gyro_bias" ]] || fail 'gyro_bias_rad_s が重複しています'
                task_gyro_bias="${task_arg#*:=}"
                [[ "$task_gyro_bias" =~ ^[+-]?([0-9]+([.][0-9]*)?|[.][0-9]+)([eE][+-]?[0-9]+)?$ ]] || fail 'gyro_bias_rad_s に数値を指定してください' ;;
            enable_gyro:=true|unite_imu_method:=0) ;;
            enable_gyro:=*|unite_imu_method:=*) task_gyro_conflict=true ;;
            ground_constraint:=*)
                [[ -z "$task_ground" ]] || fail 'ground_constraint が重複しています'
                task_ground="${task_arg#*:=}"
                [[ "$task_ground" == true || "$task_ground" == false ]] || fail 'ground_constraint は true / false です' ;;
            fixed_map_poses:=*)
                [[ -z "$task_fixed" ]] || fail 'fixed_map_poses が重複しています'
                task_fixed="${task_arg#*:=}"
                [[ "$task_fixed" == true || "$task_fixed" == false ]] || fail 'fixed_map_poses は true / false です' ;;
            slam_correction:=*)
                [[ -z "$task_correction" ]] || fail 'slam_correction が重複しています'
                task_correction="${task_arg#*:=}"
                case "$task_correction" in
                    legacy|A|B|C|D) ;;
                    *) fail 'slam_correction は legacy / A / B / C / D です' ;;
                esac ;;
            map_correction_source:=*)
                $task_source_seen && fail 'map_correction_source が重複しています'
                task_source_seen=true
                task_source="${task_arg#*:=}"
                [[ "$task_source" == cuvslam || "$task_source" == vgl ]] || fail 'map_correction_source は cuvslam / vgl です' ;;
        esac
    done
    if [[ -z "$task_tracking" ]]; then
        if [[ "$task_profile" == vslam ]]; then task_tracking=vo; else task_tracking=gyro_z; fi
    fi
    if [[ "$task_tracking" != gyro_z ]]; then
        [[ -z "$task_gyro_bias" ]] || fail 'gyro_bias_rad_s は gyro_z 専用です'
    else
        $task_gyro_conflict && fail 'gyro_z には enable_gyro:=true と unite_imu_method:=0 が必要です'
        if $task_dry_run && [[ -z "$task_gyro_bias" ]]; then
            printf '[dry-run] gyro_z ではジャイロ受信開始から 1 秒間、車両を静止させてください。\n'
        fi
    fi
    if [[ "$task_setup" != map || "$task_tracking" != gyro_z || "$task_source" != cuvslam ]]; then
        [[ -z "$task_fixed" ]] || fail 'fixed_map_poses は地図使用時の gyro_z ＋ cuvslam 専用です'
        [[ -z "$task_correction" ]] || fail 'slam_correction は地図使用時の gyro_z ＋ cuvslam 専用です'
    fi
    if [[ -n "$task_ground" && "$task_tracking" != gyro_z && "$task_tracking" != visual ]]; then
        fail '地面拘束は車体基準の gyro_z / visual で指定してください'
    fi
fi
if [[ "$task_profile" == vslam && "$task_prompt_tracking" == true ]]; then
    task_fps="$(atd_bringup_pick $'30\t30 Hz（既定）\n60\t60 Hz\n90\t90 Hz' 'D455 · 左右IR 640×480')" || exit 0
    task_launch_arguments+=("infra_profile:=640x480x$task_fps")
    task_menu=true
fi
task_monitoring=
task_emitter_seen=false
for task_arg in ${task_launch_arguments[@]+"${task_launch_arguments[@]}"}; do
    if [[ "$task_profile" == vslam ]]; then
        case "$task_arg" in
            tracking:=vo|tracking:=vio|tracking:=gyro_z|tracking:=visual|gyro_bias_rad_s:=*|ground_constraint:=*|\
            infra_profile:=640x480x30|infra_profile:=640x480x60|infra_profile:=640x480x90|\
            camera_serial:=*|camera_config:=/*|monitoring:=*|monitoring_config:=*|monitoring_discovery:=*|\
            jtop:=true|jtop:=false|jtop_config:=/*|recording:=false) ;;
            *) fail "vslam で使用できない引数です: $task_arg" ;;
        esac
    fi
    case "$task_arg" in
        slam_correction:=*)
            [[ "$task_setup" == map ]] || fail 'slam_correction は地図使用時の gyro_z ＋ cuvslam 専用です' ;;
        monitoring:=*|monitoring_config:=*|monitoring_discovery:=*)
            [[ "$task_profile" != bridge && "$task_profile" != esc-trial ]] || fail 'この構成は通信・性能監視に対応していません'
            case "$task_arg" in
                monitoring:=*)
                    [[ -z "$task_monitoring" ]] || fail 'monitoring が重複しています'
                    task_monitoring="${task_arg#*:=}"
                    case "$task_monitoring" in off|light|diagnostic|trace) ;; *) fail 'monitoring は off / light / diagnostic / trace を指定してください' ;; esac ;;
                monitoring_config:=/*|monitoring_discovery:=true|monitoring_discovery:=false) ;;
                *) fail '監視設定は絶対パス、monitoring_discovery は true / false を指定してください' ;;
            esac ;;
        monitoring_profile:=*) fail 'monitoring_profile は自動設定されます' ;;
        use_sim_time:=[Tt][Rr][Uu][Ee]|use_sim_time:=1)
            [[ "$task_setup" == simulation ]] || fail 'use_sim_time:=true は Notebook の gazebo 構成で使用してください' ;;
        receiverless:=*)
            [[ "$task_profile" == joy-drive ]] || fail 'receiverless は joy-drive 構成で使用してください'
            [[ "$task_arg" == receiverless:=true || "$task_arg" == receiverless:=false ]] || fail 'receiverless は true または false を指定してください' ;;
        ftg_emitter:=*)
            [[ "$task_launch" == ftg.launch.py ]] || fail 'ftg_emitter は FTG 構成で使用してください'
            $task_emitter_seen && fail 'ftg_emitter が重複しています'
            case "$task_arg" in ftg_emitter:=true|ftg_emitter:=false|ftg_emitter:=alternating) ;;
                *) fail 'ftg_emitter は true / false / alternating を指定してください' ;; esac
            task_emitter_seen=true ;;
        camera_emitter:=*)
            case "$task_profile" in manual|d455|localization|autonomous) ;;
                *) fail 'camera_emitter は manual / d455 / localization / 地図走行で指定してください' ;; esac
            $task_emitter_seen && fail 'camera_emitter が重複しています'
            case "$task_arg" in
                camera_emitter:=false|camera_emitter:=alternating) ;;
                camera_emitter:=true) [[ "$task_profile" == manual ]] || fail 'camera_emitter:=true は manual 専用です' ;;
                *) fail 'camera_emitter は false / alternating / true（manual のみ）を指定してください' ;;
            esac
            task_emitter_seen=true ;;
        emitter_enabled:=*|depth_module.emitter_enabled:=*|depth_module.emitter_on_off:=*|atd_emitter_split:=*)
            fail 'エミッターは ftg_emitter または camera_emitter で指定してください' ;;
        ftg_floor_imu:=*)
            case "$task_profile" in
                ftg|ftg-depth|ftg-scan|ftg-eye|ftg-drive|ftg-drive-depth|ftg-drive-eye) ;;
                *) fail 'ftg_floor_imu は FTG 構成で使用してください（ftg-floor-imu は指定済み）' ;;
            esac
            [[ "$task_arg" == ftg_floor_imu:=true || "$task_arg" == ftg_floor_imu:=false ]] || fail 'ftg_floor_imu は true または false を指定してください' ;;
        ftg_eye_level:=*|ftg_vertical_scan:=*)
            task_key="${task_arg%%:=*}"
            case "$task_profile" in
                ftg|ftg-depth|ftg-drive|ftg-drive-depth) ;;
                *) fail "$task_key は ftg / ftg-depth / ftg-drive / ftg-drive-depth で指定してください" ;;
            esac
            [[ "$task_arg" == "$task_key":=true || "$task_arg" == "$task_key":=false ]] || fail "$task_key は true または false を指定してください" ;;
        ftg_depth_preview:=*)
            [[ "$task_profile" == ftg || "$task_profile" == ftg-drive ]] || fail 'ftg_depth_preview は ftg / ftg-drive で指定してください（可視化構成では指定済み）'
            [[ "$task_arg" == ftg_depth_preview:=true || "$task_arg" == ftg_depth_preview:=false ]] || fail 'ftg_depth_preview は true または false を指定してください' ;;
        ftg_target_speed_mps:=*|ftg_throttle_max:=*)
            [[ "$task_setup" == ftg-drive ]] || fail '目標車速とスロットル上限は ftg-drive 構成で指定してください' ;;
    esac
done
if ! $task_dry_run && ! $task_configure && [[ "$task_launch" == ftg.launch.py && -t 0 && -t 1 ]] &&
    ((${#task_launch_arguments[@]} == 0)); then
    task_emitter="$(atd_bringup_choose_ftg_emitter)" || exit 0
    case "$task_emitter" in
        true|false|alternating) task_launch_arguments+=("ftg_emitter:=$task_emitter") ;;
        alternating90) task_launch_arguments+=(ftg_emitter:=alternating infra_profile:=640x480x90) ;;
        *) exit 0 ;;
    esac
fi
case "$task_profile" in
    ftg-floor-imu) task_launch_arguments+=(ftg_eye_level:=true ftg_floor_imu:=true) ;;
    ftg-eye|ftg-drive-eye) task_launch_arguments+=(ftg_eye_level:=true) ;;
    ftg-scan) task_launch_arguments+=(ftg_vertical_scan:=true) ;;
esac
case "$task_profile" in
    ftg-depth|ftg-scan|ftg-eye|ftg-drive-depth|ftg-drive-eye|ftg-floor-imu) task_launch_arguments+=(ftg_depth_preview:=true) ;;
esac
task_use_setup=false
if $task_configure; then
    [[ "$task_setup" == camera ]] || fail '--configure は d455 / manual で使います'
    if ! $task_dry_run; then
        [[ -t 0 && -t 1 ]] || fail '--configure は対話端末で実行してください'
    fi
    task_use_setup=true
elif ! $task_dry_run && [[ "$task_setup" == camera && -t 0 && -t 1 ]] \
    && ((${#task_launch_arguments[@]} == 0)); then
    task_use_setup=true
fi
if $task_dry_run && [[ "$task_setup" == camera ]]; then
    printf '[dry-run] 未保存時の既定要求: infra1/2=640x480@90, RGB=640x480@30, accel=200Hz, gyro=400Hz, depth=OFF\n'
    printf '[dry-run] 保存先: /data/results/runs/bringup/d455.yaml。実機capabilityは未照会です。\n'
fi
task_command=(bash "$task_root/scripts/tools/python.sh" --host "$task_host")
if $task_dry_run; then task_command+=(--dry-run); fi
if [[ "$task_setup" == ftg-drive ]]; then
    for task_key in ftg_target_speed_mps ftg_throttle_max; do
        task_seen=false
        for task_arg in ${task_launch_arguments[@]+"${task_launch_arguments[@]}"}; do
            if [[ "$task_arg" == "$task_key":=* ]]; then
                $task_seen && fail "$task_key が重複しています"
                [[ -n "${task_arg#*:=}" ]] || fail "$task_key に値を指定してください"
                task_seen=true
            fi
        done
        if ! $task_seen; then
            if $task_dry_run || [[ ! -t 0 || ! -t 1 ]]; then fail "$task_key を指定してください"; fi
            case "$task_key" in
                ftg_target_speed_mps) task_prompt='目標車速 [m/s、0超〜1]（空欄で中止）: ' ;;
                ftg_throttle_max) task_prompt='前進スロットル上限 [発進下限（既定 0.032）以上〜1、正規化値]（空欄で中止）: ' ;;
            esac
            read -r -p "$task_prompt" task_value && [[ -n "$task_value" ]] || exit 0
            task_launch_arguments+=("$task_key:=$task_value")
        fi
    done
    task_command+=(ros run -- ros2 launch "$task_package" "$task_launch")
elif [[ "$task_setup" == simulation ]]; then
    if ! $task_dry_run && [[ "$(uname -s)/$(uname -m)" != Linux/x86_64 ]]; then
        fail 'gazebo は Linux x86_64 の Notebook で起動してください'
    fi
    task_domain="${ATD_GAZEBO_ROS_DOMAIN_ID:-74}"
    [[ "$task_domain" =~ ^(0|[1-9][0-9]{0,2})$ ]] && (( task_domain <= 232 )) || fail 'ROS domain ID は 0〜232 の整数で指定してください'
    task_clock_set=false
    for task_arg in ${task_launch_arguments[@]+"${task_launch_arguments[@]}"}; do
        case "$task_arg" in
            monitoring:=*|monitoring_config:=*|monitoring_discovery:=*) ;;
            use_sim_time:=true) $task_clock_set && fail 'use_sim_time が重複しています'; task_clock_set=true ;;
            use_sim_time:=*) fail 'gazebo 構成は /clock を使います（use_sim_time:=true）' ;;
            *:=*) fail "gazebo 構成で未対応の launch 引数: $task_arg" ;;
        esac
    done
    task_dds_file=/workspaces/atd/docker/gazebo_monza/fastdds.xml
    if [[ "$task_gazebo_dds" == udp ]]; then task_dds_file=/etc/atd/fastdds.xml; fi
    task_command+=(ros run -- env "ROS_DOMAIN_ID=$task_domain"
        "FASTDDS_DEFAULT_PROFILES_FILE=$task_dds_file"
        ros2 launch "$task_package" "$task_launch")
    if ! $task_clock_set; then task_command+=(use_sim_time:=true); fi
elif [[ "$task_setup" == trial ]]; then
    task_command+=(ros run -- ros2 run "$task_package" "$task_launch")
elif [[ "$task_setup" == map ]]; then
    task_has_map=false
    task_has_line=false
    task_has_joy_modes=false
    task_has_recording=false
    for task_arg in ${task_launch_arguments[@]+"${task_launch_arguments[@]}"}; do
        case "$task_arg" in
            recording:=*|recording_profile:=*|recording_config:=*) task_has_recording=true ;;
            map_id:=) fail 'map_id に地図 ID を指定してください' ;;
            map_id:=*) $task_has_map && fail 'map_id が重複しています'; task_has_map=true ;;
            line:=raceline|line:=centerline|line:=custom)
                $task_has_line && fail 'line が重複しています'; task_has_line=true ;;
            line:=*) fail 'line は raceline / centerline / custom から選択してください' ;;
            joy_modes:=*)
                if [[ "$task_profile" == autonomous ]]; then
                    $task_has_joy_modes && fail 'joy_modes が重複しています'
                    [[ "$task_arg" == joy_modes:=true || "$task_arg" == joy_modes:=false ]] || fail 'joy_modes は true または false を指定してください'
                    task_has_joy_modes=true
                fi ;;
            joy_drive:=true) [[ "$task_profile" != autonomous ]] || fail 'autonomous と joy_drive は同じ Pico 制御ポートを使うため同時起動できません' ;;
            --autonomous) fail '自動走行には autonomous 起動構成を指定してください' ;;
        esac
    done
    if [[ "$task_profile" == autonomous && -t 0 && -t 1 ]] && ! $task_dry_run && ! $task_has_joy_modes; then
        task_joy_modes="$(atd_bringup_choose_joy_modes)" || exit 0
        case "$task_joy_modes" in
            false|true) task_launch_arguments+=("joy_modes:=$task_joy_modes") ;;
            *) exit 0 ;;
        esac
    fi
    if [[ "$task_profile" == autonomous && -t 0 && -t 1 ]] && ! $task_dry_run && ! $task_has_recording; then
        task_recording="$(atd_bringup_choose_recording)" || exit 0
        case "$task_recording" in
            mapping|inputs|calibration) task_launch_arguments+=("recording_profile:=$task_recording") ;;
            off) task_launch_arguments+=(recording:=false) ;;
            *) exit 0 ;;
        esac
    fi
    if ! $task_has_map || { [[ "$task_profile" == autonomous && -t 0 && -t 1 ]] && ! $task_has_line; }; then
        if ! $task_dry_run && [[ ! -t 0 || ! -t 1 ]]; then fail '非対話実行では map_id:=地図ID を指定してください'; fi
        task_command+=(ros run -- ros2 run atd_bringup choose_localization_map)
        if [[ "$task_profile" == autonomous ]]; then task_command+=(--autonomous); fi
    else
        task_command+=(ros run -- ros2 launch "$task_package" "$task_launch")
    fi
elif $task_use_setup; then
    task_command+=(ros run -- ros2 run atd_sensors d455_setup --bringup-profile "$task_profile" --)
else
    task_command+=(ros run -- ros2 launch "$task_package" "$task_launch")
fi
if $task_menu && [[ -z "$task_monitoring" && "$task_profile" != bridge && "$task_profile" != esc-trial ]]; then
    task_monitoring="$(atd_bringup_pick $'off\tOFF · 計測なし（既定）\nlight\tLight · 低負荷の集計・保存\ndiagnostic\tDiagnostic · DDS 統計も取得（負荷増）\ntrace\tTrace · ROS 2 イベントを記録（負荷増）' '通信・性能監視')" || exit 0
    case "$task_monitoring" in
        off) ;;
        light|diagnostic|trace) task_launch_arguments+=("monitoring:=$task_monitoring") ;;
        *) exit 0 ;;
    esac
fi
if [[ -n "$task_monitoring" && "$task_monitoring" != off && "$task_launch" == ftg.launch.py ]]; then
    task_launch_arguments+=("monitoring_profile:=$task_profile")
fi
if ((${#task_launch_arguments[@]})); then task_command+=("${task_launch_arguments[@]}"); fi
exec "${task_command[@]}"
