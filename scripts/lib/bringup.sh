#!/usr/bin/env bash
# 実装済みの構成だけを登録する。各 package の launch 内容はここに複製しない。
# profile / host / package / launch file / 表示名 / 設定TUI種別（タブ区切り）。
atd_bringup_profiles() {
    printf '%s\n' \
        $'input\tjetson\tatd_bringup\tinput.launch.py\tJoy・Pico入力、jtop、記録待機、観測・設定bridge\tplain' \
        $'bridge\tjetson\tatd_web_bridge\tbridge.launch.py\t観測・設定bridgeのみ（入力は別途起動）\tplain' \
        $'d455\tjetson\tatd_bringup\td455.launch.py\tカメラのみ（D455・車両TF）\tcamera' \
        $'manual\tjetson\tatd_bringup\tmanual.launch.py\t手動走行・地図用の記録\tcamera' \
        $'vslam\tjetson\tatd_bringup\tvslam.launch.py\t地図なし cuVSLAM（6DoF・Gyro Z・VO/VIO、車両出力なし）\tplain' \
        $'localization\tjetson\tatd_bringup\tlocalization.launch.py\t手動走行・自己位置確認\tmap' \
        $'esc-trial\tjetson\tatd_bringup\tesc_trial_session\tESC 試験・Web UI で予約と開始\ttrial' \
        $'joy-drive\tjetson\tatd_bringup\tjoy_drive.launch.py\tDualSense手動（カメラなし）\tplain' \
        $'autonomous\tjetson\tatd_bringup\tautonomous.launch.py\t自動走行\tmap' \
        $'ftg\tjetson\tatd_bringup\tftg.launch.py\tFTG評価（左右IR・Depth、目標の計算のみ）\tplain' \
        $'ftg-depth\tjetson\tatd_bringup\tftg.launch.py\tFTG評価＋Depth可視化（車両出力なし）\tplain' \
        $'ftg-scan\tjetson\tatd_bringup\tftg.launch.py\tFTG評価＋高さ集約スキャン（車両出力なし）\tplain' \
        $'ftg-eye\tjetson\tatd_bringup\tftg.launch.py\tFTG評価＋目線スキャン（車両出力なし）\tplain' \
        $'ftg-floor-imu\tjetson\tatd_bringup\tftg.launch.py\t床面校正 · Depth単独／Depth＋IMU 比較（目線スキャン、車両出力なし）\tplain' \
        $'ftg-drive\tjetson\tatd_bringup\tftg.launch.py\tFTG低速走行（目標車速とスロットル上限を指定）\tftg-drive' \
        $'ftg-drive-depth\tjetson\tatd_bringup\tftg.launch.py\tFTG低速走行＋Depth可視化（目標車速・スロットル上限を指定）\tftg-drive' \
        $'ftg-drive-eye\tjetson\tatd_bringup\tftg.launch.py\tFTG低速走行＋目線スキャン（Depth可視化、目標車速・スロットル上限を指定）\tftg-drive' \
        $'gazebo\tpc\tatd_bringup\tgazebo.launch.py\tGazebo のステレオ画像と /clock で Visual SLAM を起動\tsimulation'
}

atd_bringup_lookup() {
    local task_requested="$1" task_name task_host task_package task_launch task_label task_setup
    while IFS=$'\t' read -r task_name task_host task_package task_launch task_label task_setup; do
        if [[ "$task_name" == "$task_requested" ]]; then
            printf '%s\t%s\t%s\t%s\n' "$task_host" "$task_package" "$task_launch" "$task_setup"
            return 0
        fi
    done < <(atd_bringup_profiles)
    return 1
}

atd_bringup_list() {
    local task_name task_host task_package task_launch task_label task_setup
    while IFS=$'\t' read -r task_name task_host task_package task_launch task_label task_setup; do
        printf '%-8s %-6s %s\n' "$task_name" "$task_host" "$task_label"
    done < <(atd_bringup_profiles)
}

atd_bringup_choose() {
    local task_current_host="$1" task_choice
    if [[ "$task_current_host" != jetson ]]; then
        atd_bringup_pick "$(atd_bringup_rows "$task_current_host" gazebo)"$'\nquit\t終了' '起動する構成を選択'
        return
    fi
    while true; do
        task_choice="$(atd_bringup_pick "$(atd_bringup_rows jetson manual autonomous localization vslam)"$'\nsetup\t設定・試験\nquit\t終了' '起動する構成を選択')" || return 1
        if [[ "$task_choice" == setup ]]; then
            task_choice="$(atd_bringup_pick "$(atd_bringup_rows jetson d455 joy-drive input bridge esc-trial)"$'\nback\t前のメニューへ' '設定・試験')" || return 1
            [[ "$task_choice" != back ]] || continue
        fi
        printf '%s\n' "$task_choice"
        return 0
    done
}

atd_bringup_rows() {
    local task_current_host="$1" task_requested
    local task_name task_host task_package task_launch task_label task_setup
    shift
    for task_requested in "$@"; do
        while IFS=$'\t' read -r task_name task_host task_package task_launch task_label task_setup; do
            [[ "$task_host" == "$task_current_host" && "$task_name" == "$task_requested" ]] || continue
            printf '%s\t%s\n' "$task_name" "$task_label"
            break
        done < <(atd_bringup_profiles)
    done
}

atd_bringup_choose_autonomous() {
    atd_bringup_pick $'autonomous\t地図走行\n'"$(atd_bringup_rows jetson ftg ftg-depth ftg-drive ftg-drive-depth ftg-scan ftg-eye ftg-drive-eye ftg-floor-imu)" '自動走行方式を選択'
}

atd_bringup_choose_ftg_emitter() {
    atd_bringup_pick $'false\tOFF · 赤外線ドットを投影しない（既定）\ntrue\tON · Depth 用に赤外線ドットを投影する\nalternating\t交互 · 60 Hz → 左右IR / Depth 各30 Hz\nalternating90\t交互 · 90 Hz → 左右IR / Depth 各45 Hz（試験）' 'FTG · D455 IR エミッター（今回の起動のみ）'
}

atd_bringup_choose_recording() {
    local task_choices=$'mapping\tmapping · 左右IR画像＋走行データ（既定）\ninputs\tinputs · 走行データのみ（画像なし）\ncalibration\tcalibration · 車両校正用（左右IR・加速度・ジャイロ・Pico 必須）\noff\tOFF · rosbag 記録機能を無効化'
    atd_bringup_pick "$task_choices" '地図走行 · 記録プロファイル（今回のみ。録画開始は別操作）'
}

atd_bringup_choose_joy_modes() {
    local task_choices=$'false\tプロポ（操作権スイッチで手動／自動を切替）\ntrue\tDualSense（操作権スイッチで Jetson を許可、□で自動・△保持で手動）'
    atd_bringup_pick "$task_choices" '自動走行の開始・手動介入に使う操作を選択（標準車両の操作権は CH5）'
}

atd_bringup_pick() {
    local task_choices="$1" task_header="$2" task_choice task_number task_index=0 task_name task_label
    if command -v fzf >/dev/null 2>&1; then
        task_choice="$(printf '%s\n' "$task_choices" | fzf --delimiter=$'\t' --with-nth=2 \
            --height=60% --border --prompt='ATD bringup > ' --header="$task_header")" || return 1
        printf '%s\n' "${task_choice%%$'\t'*}"
        return 0
    fi
    printf '%s\n' "$task_header" >&2
    while IFS=$'\t' read -r task_name task_label; do
        task_index=$((task_index + 1))
        printf '%2d) %s\n' "$task_index" "$task_label" >&2
    done <<< "$task_choices"
    read -r -p '番号（空欄で終了）: ' task_number || return 1
    [[ "$task_number" =~ ^[0-9]+$ && ${#task_number} -le 2 ]] || return 1
    task_number=$((10#$task_number))
    ((task_number >= 1 && task_number <= task_index)) || return 1
    printf '%s\n' "$task_choices" | awk -F '\t' -v item="$task_number" 'NR==item {print $1}'
}

# 選択値は今回の ros2 launch にだけ渡す。キャンセル時は起動しない。
atd_bringup_gyro_choices() (
    local storage="${ATD_STORAGE_CONFIG:-$task_root/config/storage.env}"
    if [[ -f "$storage" ]]; then source "$storage"; fi
    local results="${ATD_RESULT_DIR:-${ATD_JETSON_RESULT_DIR:-$task_root/data/results}}"
    python3 "$task_root/scripts/tools/gyro_choices.py" "$results/runs/camera_calibration/gyro"
)

atd_bringup_tracking_menu() {
    local profile="$1" source="$2" selected modes bias saved fixed
    modes=$'gyro_ground\t6DoF ＋ Gyro Z ＋ 地面拘束（既定）\nvisual_ground\t6DoF 画像のみ ＋ 地面拘束\ngyro_free\t6DoF ＋ Gyro Z（地面拘束なし）\nvisual_free\t6DoF 画像のみ（地面拘束なし）'
    if [[ "$profile" == vslam ]]; then
        modes+=$'\nvo\tカメラ基準 VO · 左右 IR のみ\nvio\tカメラ基準 VIO · 左右 IR ＋ 統合 IMU'
    fi
    selected="$(atd_bringup_pick "$modes" 'cuVSLAM · 追跡方式（6DoF は車体基準）')" || return 1
    case "$selected" in
        vo|vio) task_launch_arguments+=("tracking:=$selected"); return 0 ;;
        gyro_ground|gyro_free) task_launch_arguments+=(tracking:=gyro_z) ;;
        visual_ground|visual_free) task_launch_arguments+=(tracking:=visual) ;;
        *) return 1 ;;
    esac
    if [[ "$selected" == *_ground ]]; then
        task_launch_arguments+=(ground_constraint:=true)
    else
        task_launch_arguments+=(ground_constraint:=false)
    fi
    if [[ "$selected" == gyro_* ]]; then
        saved="$(atd_bringup_gyro_choices)" || return 1
        bias=$'auto\t起動時の静止 1 秒から推定（既定）'
        if [[ -n "$saved" ]]; then bias+=$'\n'"$saved"; fi
        bias+=$'\nmanual\t校正値を手入力（車体 Z 軸、rad/s）'
        bias="$(atd_bringup_pick "$bias" 'Gyro Z · バイアス補正（保存値は同じカメラ・近い温度を選択）')" || return 1
        case "$bias" in
            auto) printf 'ジャイロ受信開始から 1 秒間は車体を静止させてください。\n' >&2 ;;
            manual)
                read -r -p '車体 Z 軸のバイアス [rad/s]（空欄で中止）: ' bias || return 1
                [[ -n "$bias" ]] || return 1
                task_launch_arguments+=("gyro_bias_rad_s:=$bias") ;;
            *,*) task_launch_arguments+=("camera_serial:=${bias%%,*}" "gyro_bias_rad_s:=${bias#*,}") ;;
            *) return 1 ;;
        esac
        if [[ "$profile" != vslam && "$source" == cuvslam ]]; then
            fixed="$(atd_bringup_pick $'true\t固定する（既定）\nfalse\t固定しない（比較用）' 'cuVSLAM · 保存地図のキーフレーム姿勢')" || return 1
            [[ "$fixed" == true || "$fixed" == false ]] || return 1
            task_launch_arguments+=("fixed_map_poses:=$fixed")
        fi
    fi
}
