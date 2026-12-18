#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>

namespace atd_vo
{
// Keyframe selection happens before the current pose is available. Predict
// the vehicle XY for this image using the two most recent VO samples.
class MappingDistance
{
  struct Sample
  {
    int64_t stamp;
    double x, y;
  };

public:
  explicit MappingDistance(double metres) : threshold_(metres)
  {
    if (!std::isfinite(metres) || metres < 0.) {
      throw std::invalid_argument("mapping keyframe distance must be finite and nonnegative");
    }
  }

  bool request(int64_t stamp) const
  {
    if (!reference_ || !previous_ || stamp <= previous_->stamp) {return false;}
    double dx = previous_->x - reference_->x;
    double dy = previous_->y - reference_->y;
    if (older_) {
      // Limit extrapolation across missing images to two sample intervals.
      const auto dt = previous_->stamp - older_->stamp;
      const double ratio = std::min(2., double(stamp - previous_->stamp) / double(dt));
      dx += ratio * (previous_->x - older_->x);
      dy += ratio * (previous_->y - older_->y);
    }
    return std::hypot(dx, dy) >= threshold_;
  }

  void observe(int64_t stamp, double x, double y, bool keyframe)
  {
    if (threshold_ == 0.) {return;}
    if (!std::isfinite(x) || !std::isfinite(y) || (previous_ && stamp <= previous_->stamp)) {
      throw std::runtime_error("invalid mapping position or timestamp");
    }
    older_ = previous_;
    previous_ = Sample{stamp, x, y};
    if (keyframe) {reference_ = previous_;}
  }

private:
  double threshold_;
  std::optional<Sample> reference_, previous_, older_;
};
}  // namespace atd_vo
