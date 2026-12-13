#pragma once

#include "atd_vehicle_interface/manual_board.hpp"

#include <cstdint>
#include <optional>
#include <string_view>

namespace atd_vehicle_interface
{
struct BoardCommand
{
  int64_t stamp;
  uint32_t sequence;
  std::string_view kind;
  double steering, throttle;
  std::optional<int> servo, esc;
};

class AutoBoard : public ManualBoard
{
public:
  AutoBoard(double level, double hold)
  : level_(level), hold_(static_cast<int64_t>(validated_hold(level, hold) * 1e9)) {}
  ~AutoBoard() override {close();}

  std::optional<BoardCommand> latest_command(int64_t wall, int64_t steady) const
  {
    if (connected() && command_ && command_->stamp <= wall && wall - command_->stamp < kFreshNs &&
      sent_ns() <= steady && steady - sent_ns() < kFreshNs)
    {
      return command_;
    }
    return std::nullopt;
  }

  bool braking() const {return brake_until_.has_value();}

  void disarm() override
  {
    brake_until_.reset();
    first_forward_.reset();
    ManualBoard::disarm();
  }

  bool drive(double steering, double throttle) override
  {
    if (braking() || !(0. <= throttle && throttle <= 1.)) {
      disarm();
      throw std::invalid_argument("自動走行では制動中の再加速と後退指令を受理できません");
    }
    if (esc_pulse(-quantize(level_)) == 1500) {
      disarm();
      throw std::invalid_argument("現在の ESC 端点では制動指令が中立に丸められます");
    }
    if (!drive_normalized(steering, throttle, false)) {return false;}
    if (esc_pulse(quantize(throttle)) == 1500) {
      first_forward_.reset();
    } else if (!first_forward_) {
      first_forward_ = latest_report()->report.sequence;
    }
    return true;
  }

  bool drive_manual(double steering, double throttle)
  {
    if (braking()) {return false;}
    manual_write_ = true;
    try {
      const bool sent = ManualBoard::drive(steering, throttle);
      manual_write_ = false;
      return sent;
    } catch (...) {
      manual_write_ = false;
      throw;
    }
  }

  void stop_forward()
  {
    if (braking()) {return;}
    const auto sample = ManualBoard::poll();
    if (phase() != Phase::active || !sample || !sample->host || !first_forward_ ||
      sample->report.sequence == *first_forward_ || sample->report.esc >= 1500)
    {
      disarm();
      return;
    }
    first_forward_.reset();
    brake_until_ = steady_ns() + hold_;
    send_brake();
  }

  std::optional<BoardSample> poll() override
  {
    auto sample = ManualBoard::poll();
    if (braking()) {
      if (!sample || !sample->host || sample->report.path != 2 || sample->report.esc == 1500 ||
        steady_ns() >= *brake_until_)
      {
        disarm();
      } else {
        send_brake();
      }
    }
    return sample;
  }

protected:
  void write(double steering, double throttle, bool enabled, bool reverse) override
  {
    const auto seq = outgoing_sequence();
    try {
      ManualBoard::write(steering, throttle, enabled, reverse);
    } catch (...) {
      command_.reset();
      throw;
    }
    const auto steer = quantize(steering), drive = quantize(throttle);
    command_ = BoardCommand{wall_ns(), seq,
      !enabled ? "disable" : manual_write_ ? "manual" :
      drive < 0 ? "brake" : phase() == Phase::arming ? "arm" : "drive",
      steer / 1000., drive / 1000., enabled ? std::optional(1500 + steer / 2) : std::nullopt,
      enabled ? std::optional(esc_pulse(drive)) : std::nullopt};
  }

private:
  static double validated_hold(double level, double hold)
  {
    if (!(0. < level && level <= 1.) || quantize(level) < 2 || !(.1 <= hold && hold <= 2.)) {
      throw std::invalid_argument("実測したブレーキ量と保持時間 (0.1〜2 s) が必要です");
    }
    return hold;
  }

  void send_brake()
  {
    try {
      write(0., -level_, true, false);
    } catch (...) {
      close();
      throw;
    }
  }

  double level_;
  bool manual_write_{};
  int64_t hold_;
  std::optional<int64_t> brake_until_;
  std::optional<uint32_t> first_forward_;
  std::optional<BoardCommand> command_;
};
}  // namespace atd_vehicle_interface
