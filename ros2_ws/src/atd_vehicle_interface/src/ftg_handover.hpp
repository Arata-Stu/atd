#pragma once

#include "atd_vehicle_interface/manual_board.hpp"

namespace atd_vehicle_interface
{
// Rev6 reports the switch pulse before confirming the new path. A three-position
// switch may also dwell in MODE_UNKNOWN between manual and HOST.
class FtgHandover
{
public:
  static bool middle_path(const ControlReport & r)
  {
    constexpr uint32_t kModeUnknown = 1U << 3;  // REV6_FAULT_MODE_UNKNOWN
    return r.selector == 0 && r.path == 3 && r.fault == kModeUnknown &&
           r.servo == 1500 && r.esc == 1500;
  }

  bool at_center() const {return state_ == State::center && !pending_since_;}
  bool confirming() const {return pending_since_.has_value();}

  bool update(const std::optional<BoardSample> & sample, int64_t steady)
  {
    if (!sample || sample->report.vbec_mv < 1000) {
      reset();
      return false;
    }
    const auto & r = sample->report;
    if (pending_since_ && steady - *pending_since_ >= ManualBoard::kFreshNs) {reset();}
    const bool ready = state_ == State::manual || state_ == State::center;
    if (sample->host && host_selected(r)) {
      if (ready) {
        state_ = r.path == 0 ? State::host : State::waiting;
      }
      pending_since_.reset();
      return state_ == State::host;
    }
    const bool manual = r.selector == 0 && r.path == 1 && r.fault == 0;
    if ((manual || middle_path(r)) && receiver_pulse(r.rc_steer) &&
      receiver_pulse(r.rc_throttle) && receiver_pulse(r.rc_mode))
    {
      if (manual && r.rc_mode <= 1300) {
        state_ = State::manual;
        pending_since_.reset();
        return false;
      }
      // Center can carry an existing manual confirmation, never create one.
      // Returning to center after requesting HOST cancels the handover.
      if (ready && !pending_since_ && 1300 < r.rc_mode && r.rc_mode < 1700) {
        state_ = State::center;
        return false;
      }
      if (ready && (manual || state_ == State::center) && r.rc_mode >= 1700) {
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
  enum class State {waiting, manual, center, host};
  State state_{State::waiting};
  std::optional<int64_t> pending_since_;
};
}  // namespace atd_vehicle_interface
