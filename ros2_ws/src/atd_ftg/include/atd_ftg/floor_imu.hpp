#ifndef ATD_FTG__FLOOR_IMU_HPP_
#define ATD_FTG__FLOOR_IMU_HPP_

#include "atd_ftg/planner.hpp"

#include <algorithm>
#include <cmath>
#include <deque>

namespace atd_ftg
{
// Observation only. A stationary accelerometer reports specific force pointing up.
struct FloorImu
{
  const char * state;
  XYZ up{};
  size_t accel_samples{}, gyro_samples{};
  double rms{}, peak{};
};

class FloorImuWindow
{
public:
  void push(bool accel, const std::string & frame, int64_t stamp, XYZ v, bool available)
  {
    auto & stream = accel ? accel_ : gyro_;
    if (frame.empty() || !available || stamp <= 0 ||
      !std::ranges::all_of(v, [](double n) {return std::isfinite(n) && std::abs(n) < 1000.;}))
    {
      stream = {};
      return;
    }
    if (frame != stream.frame || (!stream.data.empty() && stamp <= stream.data.back().stamp)) {
      stream.data.clear();
      stream.frame = frame;
    }
    stream.data.push_back({stamp, v});
    while (stream.data.size() > 512 || stamp - stream.data.front().stamp > 800'000'000) {
      stream.data.pop_front();
    }
  }

  const std::string & accel_frame() const {return accel_.frame;}

  FloorImu measure(int64_t depth_ns, const Axes & accel_to_base) const
  {
    FloorImu result{"ok"};
    XYZ sum{};
    double sq = 0.;
    if (!visit(accel_, depth_ns, [&](const XYZ & v) {
        ++result.accel_samples;
        for (size_t k = 0; k < 3; ++k) {sum[k] += v[k]; sq += v[k] * v[k];}
      })) {return {"accel"};}
    if (!visit(gyro_, depth_ns, [&](const XYZ & v) {
        ++result.gyro_samples;
        result.peak = std::max(result.peak, std::hypot(v[0], v[1], v[2]));
      })) {return {"gyro"};}

    const double norm = std::hypot(sum[0], sum[1], sum[2]);
    const double g = norm / result.accel_samples;
    result.rms = std::sqrt(std::max(0., sq / result.accel_samples - g * g));
    if (std::abs(g - 9.80665) > .5 || result.rms > .18 || result.peak > .05) {
      return {"motion"};
    }
    // Rows of optical_axes are the source basis vectors expressed in base_link.
    for (size_t k = 0; k < 3; ++k) {
      for (size_t j = 0; j < 3; ++j) {
        result.up[k] += accel_to_base[j][k] * sum[j] / norm;
      }
    }
    if (!(result.up[2] > .98)) {return {"orientation"};}
    return result;
  }

private:
  struct Sample {int64_t stamp; XYZ v;};
  struct Stream {std::string frame; std::deque<Sample> data;};
  Stream accel_, gyro_;

  template<typename Fn>
  static bool visit(const Stream & stream, int64_t depth_ns, Fn fn)
  {
    // Require both sensors to cover the preceding half-second. A later
    // callback cannot retroactively provide evidence for an earlier image.
    constexpr int64_t span = 500'000'000, gap = 40'000'000;
    int64_t previous = depth_ns - span;
    unsigned count = 0;
    for (const auto & s : stream.data) {
      if (s.stamp < depth_ns - span) {continue;}
      if (s.stamp > depth_ns) {break;}
      if (s.stamp - previous > gap) {return false;}
      previous = s.stamp;
      fn(s.v);
      ++count;
    }
    return count >= 20 && depth_ns - previous <= gap;
  }
};
}  // namespace atd_ftg
#endif  // ATD_FTG__FLOOR_IMU_HPP_
