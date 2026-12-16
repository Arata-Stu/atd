#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "throttle_minimum.hpp"

namespace atd_vehicle_interface
{
class FtgSpeed
{
public:
  FtgSpeed(double target, double throttle_limit, ThrottleMinimum minimum = {})
  : target_(target), cap_(std::floor(throttle_limit * 500.) / 500.), minimum_(minimum)
  {
    if (!(0. < target && target <= 1. && .002 <= throttle_limit && throttle_limit <= 1.)) {
      throw std::invalid_argument("目標車速は 0 超〜1 m/s、スロットル上限は 0.002〜1 を指定してください");
    }
    if (cap_ < minimum_.start) {
      throw std::invalid_argument("FTG スロットル上限が校正した発進下限を下回っています");
    }
  }

  double target(double planned) const {return std::min(target_, planned);}
  bool overspeed(double measured) const {return measured > target_ + .15;}

  double step(double planned, double measured, double dt)
  {
    if (!(planned > 0. && measured >= -.01 && dt > 0.) ||
      !std::isfinite(planned) || measured > target(planned) + .05)
    {
      reset();
      return 0.;
    }
    const double error = target(planned) - measured;
    // No FF table. Limit upward slew and prevent the integral from winding up behind the limiter.
    const double upper = std::min(cap_, output_ + .25 * dt);
    integral_ = std::clamp(integral_ + .4 * error * dt, 0., std::clamp(upper - .3 * error, 0., cap_));
    output_ = std::clamp(.3 * error + integral_, 0., upper);
    const auto command = minimum_.filter(output_, measured);
    if (!driving_ && command > 0.) {
      output_ = minimum_.minimum(measured);
      driving_ = true;
      return output_;
    }
    driving_ = command > 0.;
    return command;
  }

  void reset() {integral_ = output_ = 0.; driving_ = false;}

private:
  double target_, cap_, integral_{}, output_{};
  ThrottleMinimum minimum_;
  bool driving_{};
};
}  // namespace atd_vehicle_interface
