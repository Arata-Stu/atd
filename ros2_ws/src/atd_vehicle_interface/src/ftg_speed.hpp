#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace atd_vehicle_interface
{
class FtgSpeed
{
public:
  FtgSpeed(double target, double throttle_limit)
  : target_(target), cap_(std::floor(throttle_limit * 500.) / 500.)
  {
    if (!(0. < target && target <= 1. && .002 <= throttle_limit && throttle_limit <= 1.)) {
      throw std::invalid_argument("目標車速は 0 超〜1 m/s、スロットル上限は 0.002〜1 を指定してください");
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
    return output_;
  }

  void reset() {integral_ = output_ = 0.;}

private:
  double target_, cap_, integral_{}, output_{};
};
}  // namespace atd_vehicle_interface
