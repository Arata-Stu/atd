#pragma once

#include "auto_gate.hpp"
#include "atd_vehicle_interface/joy_gate.hpp"

namespace atd_vehicle_interface
{
template<typename Board>
class JoyModes
{
  struct ManualOutput
  {
    Board & board;
    void disarm() {board.disarm();}
    bool arm() {return board.arm();}
    bool drive(double steering, double throttle) {return board.drive_manual(steering, throttle);}
  };

  struct Input
  {
    bool manual, automatic;
    float steering, throttle;
    bool operator==(const Input &) const = default;
  };

public:
  bool manual_active() const {return manual_.active();}

  void invalidate()
  {
    input_.reset();
    interrupted_ = true;
    manual_press_ = auto_press_ = false;
    manual_.invalidate();
  }

  template<typename Message>
  void receive(const Message & msg, int64_t wall, int64_t steady)
  {
    const auto & cmd = msg.command;
    const auto stamp = JoyGate::valid_stamp(cmd, wall);
    if (!stamp) {invalidate(); return;}
    const Input input{cmd.enable_requested, msg.autonomous_pressed, cmd.steering, cmd.throttle};
    if (stamp <= stamp_) {
      if (stamp != stamp_ || input_ != input) {invalidate();}
      return;
    }
    if (input_ && (stamp - stamp_ >= kMaxAgeNs || !fresh(steady, received_, kMaxAgeNs))) {invalidate();}
    if (host_ && input_ && !interrupted_) {
      manual_press_ |= input.manual && !input_->manual;
      auto_press_ |= input.automatic && !input_->automatic && !input.manual &&
        !input_->manual && input.steering == 0. && input.throttle == 0.;
    }
    input_ = input;
    stamp_ = stamp;
    received_ = steady;
    if (input.manual) {manual_.receive(cmd, wall, steady);}
  }

  template<typename Calibration>
  std::string step(AutoGate<Calibration> & automatic, Board & board,
    const std::optional<BoardSample> & sample, int64_t wall, int64_t steady)
  {
    ManualOutput output{board};
    if (!sample || !sample->host) {
      invalidate();
      manual_.stop(output);
      host_ = manual_selected_ = auto_selected_ = interrupted_ = false;
      return automatic.step(board, sample, wall, steady);
    }
    const bool entered_host = !std::exchange(host_, true);
    if (entered_host) {
      manual_press_ = auto_press_ = false;
      manual_.invalidate();
    }
    const bool interrupted = std::exchange(interrupted_, false);
    const bool manual_press = std::exchange(manual_press_, false);
    const bool auto_press = std::exchange(auto_press_, false);
    if (interrupted || !input_ || !fresh(wall, stamp_, kMaxAgeNs) || !fresh(steady, received_, kMaxAgeNs)) {
      if (!interrupted) {invalidate(); interrupted_ = false;}
      manual_.stop(output);
      manual_selected_ = auto_selected_ = false;
      if (automatic.requested) {return automatic.trip(board, "DualSense の入力が失効しました", wall, steady);}
      return "有効な DualSense 入力とモード設定を待機中";
    }
    if (!automatic.rc_seen) {return "操作権スイッチを一度プロポ側にしてから HOST に切り替えてください";}
    if (manual_press || input_->manual) {
      auto_selected_ = false;
      automatic.standby(board);
    }
    if (input_->manual) {
      manual_selected_ |= manual_press;
      if (manual_selected_ && !board.braking()) {return manual_.step(output, sample, wall, steady);}
      return board.braking() ? "制動の終了を待機中" : "手動介入ボタンを離してから押してください";
    }
    manual_.stop(output);
    manual_selected_ = false;
    if (board.braking()) {return "制動の終了を待機中";}
    if (!automatic.fault.empty()) {
      if (std::exchange(auto_selected_, false)) {
        return automatic.step(board, sample, wall, steady);
      }
      return automatic.fault + "。操作権スイッチをプロポ側へ戻してください";
    }
    if (auto_press && !manual_press && !auto_selected_) {
      const auto speed = automatic.speeds.latest(wall, steady);
      if (!speed || std::abs(speed->estimated) > kStandstill || sample->report.path != 0 ||
        input_->steering != 0. || input_->throttle != 0.)
      {
        return "停止付近かつ入力中立を確認してから自動運転許可を押してください";
      }
      auto_selected_ = true;
    }
    if (auto_selected_) {return automatic.step(board, sample, wall, steady);}
    return "待機中・手動介入または自動運転許可を待機中";
  }

private:
  JoyGate manual_;
  std::optional<Input> input_;
  int64_t stamp_{}, received_{};
  bool host_{}, manual_selected_{}, auto_selected_{}, interrupted_{}, manual_press_{}, auto_press_{};
};
}  // namespace atd_vehicle_interface
