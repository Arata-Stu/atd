#pragma once

#include "atd_vehicle_interface/manual_board.hpp"

#include <cmath>
#include <optional>
#include <utility>

namespace atd_vehicle_interface
{
class JoyGate
{
public:
  JoyGate() = default;
  explicit JoyGate(bool require_enable) : require_enable_(require_enable) {}
  static constexpr int64_t kTimeoutNs = 250000000;
  int64_t dispatch_stamp{};  // Source of a successful drive() call in the current step only.
  bool active() const {return active_ && !interrupted_;}

  void invalidate()
  {
    axes_.reset();
    interrupted_ = true;
    enable_released_ = false;
  }

  template<typename Message>
  static int64_t valid_stamp(const Message & msg, int64_t wall)
  {
    const auto & stamp = msg.header.stamp;
    const auto source = static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
    if (!msg.valid || msg.source != "joy" || msg.header.frame_id != "atd_gamepad" ||
      stamp.sec < 0 || stamp.nanosec >= 1000000000 || source <= 0 || wall < source ||
      wall - source >= kTimeoutNs || !std::isfinite(msg.steering) || !std::isfinite(msg.throttle) ||
      std::abs(msg.steering) > 1. || std::abs(msg.throttle) > 1.)
    {
      return 0;
    }
    return source;
  }

  template<typename Message>
  void receive(const Message & msg, int64_t wall, int64_t steady)
  {
    const auto source = valid_stamp(msg, wall);
    const std::pair<double, double> axes{msg.steering, msg.throttle};
    if (!source) {invalidate(); return;}
    if (require_enable_ && !msg.enable_requested) {
      if (source < stamp_ || (source == stamp_ && axes_)) {invalidate(); return;}
      if (source == stamp_) {return;}
      enable_released_ = true;
      axes_.reset();
      interrupted_ |= requested_;
      stamp_ = source;
      received_ = steady;
      return;
    }
    if (source <= stamp_) {
      if (source != stamp_ || axes_ != std::optional(axes)) {invalidate();}
      return;
    }
    if ((axes_ || (require_enable_ && enable_released_)) &&
      (source - stamp_ >= kTimeoutNs || steady < received_ || steady - received_ >= kTimeoutNs))
    {
      invalidate();
    }
    if (require_enable_ && !enable_released_) {return;}
    if (require_enable_ && !axes_ && (axes.first != 0. || axes.second != 0.)) {
      invalidate();
      return;
    }
    axes_ = axes;
    stamp_ = source;
    received_ = steady;
  }

  template<typename Board>
  void stop(Board & board)
  {
    if (requested_) {board.disarm();}
    requested_ = active_ = false;
    host_since_.reset();
  }

  template<typename Board>
  const char * step(Board & board, const std::optional<BoardSample> & sample, int64_t wall, int64_t steady)
  {
    dispatch_stamp = 0;
    if (interrupted_) {
      stop(board);
      interrupted_ = false;
    }
    if (!sample || !sample->host) {
      stop(board);
      if (require_enable_) {
        invalidate();
        return "Pico の受信機なし HOST 許可を待機中";
      }
      return "プロポの操作権スイッチの HOST 選択を待機中";
    }
    if (!host_since_) {host_since_ = wall;}
    if (require_enable_) {
      if (wall < stamp_ || wall - stamp_ >= kTimeoutNs || steady < received_ || steady - received_ >= kTimeoutNs) {
        stop(board);
        invalidate();
      }
      if (!axes_) {return "運転許可ボタンを離してから中立で押してください";}
    }
    if (!axes_ || stamp_ <= *host_since_ || wall < stamp_ || wall - stamp_ >= kTimeoutNs ||
      steady < received_ || steady - received_ >= kTimeoutNs)
    {
      if (requested_) {stop(board);}
      return "新しい有効な Joy 入力を待機中";
    }
    if (!requested_) {
      if (axes_->first != 0. || axes_->second != 0.) {return "操舵・スロットルを中立に戻してください";}
      if (sample->report.path != 0) {return "Pico の HOST 待機状態を確認中";}
      if (!board.arm()) {
        stop(board);
        return "プロポの操作権スイッチの HOST 選択を待機中";
      }
      requested_ = true;
      return "Pico の HOST・中立出力を確認中";
    }
    if (!active_) {
      if (sample->report.path != 2) {return "Pico の HOST・中立出力を確認中";}
      if (sample->report.servo != 1500 || sample->report.esc != 1500) {
        stop(board);
        return "Pico の HOST 初期出力が中立と一致しません";
      }
      active_ = true;
    } else if (sample->report.path != 2) {
      stop(board);
      return "Pico の HOST 経路が解除されました";
    }
    if (!board.drive(axes_->first, axes_->second)) {
      stop(board);
      return "プロポの操作権スイッチの HOST 選択を待機中";
    }
    dispatch_stamp = stamp_;
    return require_enable_ ? "DualSense 手動運転中（受信機なし）" : "DualSense 手動運転中（操作権スイッチ HOST）";
  }

private:
  std::optional<int64_t> host_since_;
  int64_t stamp_{}, received_{};
  std::optional<std::pair<double, double>> axes_;
  bool requested_{}, active_{}, interrupted_{};
  bool require_enable_{}, enable_released_{};
};
}  // namespace atd_vehicle_interface
