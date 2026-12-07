# ボタンの押下やスイッチの安定した変化による操作要求・記録メモ。
uint8 RECORD_START=1
uint8 RECORD_STOP=2
uint8 VGL_TRIGGER=3
uint8 RECORD_MARK=4
# RECORD_MARK と同じ押下開始時刻で、その押下が長押しになったことを通知する。
uint8 RECORD_MARK_LONG=5
std_msgs/Header header
string source
uint8 action
