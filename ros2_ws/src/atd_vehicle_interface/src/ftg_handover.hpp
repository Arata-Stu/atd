#pragma once

#include "atd_vehicle_interface/manual_board.hpp"

namespace atd_vehicle_interface
{
// Rev6 reports the new switch pulse immediately, but retains the RC path
// during its 100 ms HOST confirmation. Only a confirmed HOST can pass.
class FtgHandover
{
public:
  bool update(const std::optional<BoardSample> & sample, int64_t steady)
  {
    if (!sample || sample->report.fault || sample->report.vbec_mv < 1000) {
      reset();
      return false;
    }
    const auto & r = sample->report;
    if (pending_since_ && steady - *pending_since_ >= ManualBoard::kFreshNs) {reset();}
    if (sample->host && host_selected(r)) {
      if (state_ == State::manual) {
        state_ = r.path == 0 ? State::host : State::waiting;
      }
      pending_since_.reset();
      return state_ == State::host;
    }
    if (r.selector == 0 && r.path == 1 && receiver_pulse(r.rc_steer) && receiver_pulse(r.rc_throttle)) {
      if (1000 <= r.rc_mode && r.rc_mode <= 1300) {
        state_ = State::manual;
        pending_since_.reset();
        return false;
      }
      if (state_ == State::manual && 1700 <= r.rc_mode && r.rc_mode <= 2000) {
        if (!pending_since_) {pending_since_ = steady;}
        return false;
      }
    }
    reset();
    return false;
  }

  void reset()
  {
    state_ = State::waiting;
    pending_since_.reset();
  }

private:
  enum class State {waiting, manual, host};
  State state_{State::waiting};
  std::optional<int64_t> pending_since_;
};
}  // namespace atd_vehicle_interface
