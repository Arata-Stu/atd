#pragma once

namespace atd_vehicle_interface
{
// 1500 µs 中立・1000 µs 前進端で、発進と維持の両方が1484 µs。
struct ThrottleMinimum
{
  double start{.032}, sustain{.032};

  double minimum(double speed) const {return speed > .05 ? sustain : start;}

  double filter(double request, double speed) const
  {
    // 下限を満たさない要求を増幅せず、中立で待つ。
    return request >= minimum(speed) ? request : 0.;
  }
};
}  // namespace atd_vehicle_interface
