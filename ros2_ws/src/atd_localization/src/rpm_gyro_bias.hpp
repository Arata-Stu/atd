#pragma once

#include <algorithm>
#include <cstdint>
#include <deque>
#include <optional>
#include <Eigen/Core>

namespace atd_localization
{
struct BodyGyro
{
  int64_t time;
  Eigen::Vector3d rate;
};

// Only use intervals bracketed by fresh, unchanged Pico counters. A moving
// start defers calibration until the first stop, without delaying odometry.
class StartupGyroBias
{
public:
  static constexpr int64_t gyro_gap_ns = 30'000'000;
  std::optional<double> value() const {return bias_;}

  void reset_window()
  {
    first_ = last_ = 0;
    count_ = 0;
    sum_.setZero();
    squares_.setZero();
  }

  // Called only for intervals with continuous IMU coverage. Each real
  // gyro sample is counted once, irrespective of the wheel publishing rate.
  bool observe(int64_t start, int64_t end, bool still, const std::deque<BodyGyro> & gyro)
  {
    if (bias_) {return false;}
    if (!still || end <= start || end - start > 50'000'000) {
      reset_window();
      return false;
    }
    if (last_ != start) {reset_window();}
    if (!first_) {first_ = start;}
    last_ = end;
    for (const auto & g : gyro) {
      if (g.time < start) {continue;}
      if (g.time >= end) {break;}
      if (!g.rate.allFinite() || g.rate.norm() > .050) {
        reset_window();
        return false;
      }
      ++count_;
      sum_ += g.rate;
      squares_ += g.rate.array().square();
    }
    if (end - first_ < 1'000'000'000) {return false;}

    // Same peak, sample count and per-axis sample deviation limits as Gyro Z.
    // Also reject a steady rotation even when no wheel pulse is detected.
    const auto mean = (sum_ / std::max(count_, 1)).eval();
    if (count_ >= 100 && mean.norm() <= .015 &&
        (squares_ - sum_.array() * mean.array()).maxCoeff() <= (count_ - 1) * .010 * .010) {
      bias_ = mean.z();
    }
    reset_window();
    return bias_.has_value();
  }

private:
  int64_t first_{0}, last_{0};
  int count_{0};
  Eigen::Vector3d sum_{Eigen::Vector3d::Zero()};
  Eigen::Array3d squares_{Eigen::Array3d::Zero()};
  std::optional<double> bias_;
};
}  // namespace atd_localization
