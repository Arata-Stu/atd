# Jetson が採用した設定の時刻。status.header.stamp は計画に使った元観測時刻。
int64 tuning_stamp_ns
atd_interfaces/SpeedControlStatus status
# status.valid かつ speed_cap_mps > 0 の場合の、同じ計算で使用した計画速度と上限。
float64 planned_speed_mps
float64 speed_cap_mps
# 校正表の前進側で FF＋PID の要求が上限を超えたとき true。等値・低速側の制限は false。
bool forward_output_limited
