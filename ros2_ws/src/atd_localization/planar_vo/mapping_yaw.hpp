#pragma once

#include <cmath>
#include <optional>
#include <stdexcept>

namespace atd_vo
{
// Track chooses the keyframe before the current pose becomes available.
// Predict only the last image interval. Never integrate across a gyro gap.
class MappingYaw
{
public:
  explicit MappingYaw(double degrees)
  : threshold_(degrees * (std::acos(-1.) / 180.))
  {
    if (!std::isfinite(degrees) || degrees < 0. || degrees > 180.) {
      throw std::invalid_argument("mapping keyframe yaw must be in [0, 180] degrees");
    }
  }

  bool request(std::optional<double> gyro_delta) const
  {
    if (!reference_) {return false;}
    const double delta = previous_ - *reference_ + gyro_delta.value_or(0.);
    return std::abs(std::remainder(delta, 2. * std::acos(-1.))) >= threshold_;
  }

  // Reset the reference on every actual keyframe, including natural ones.
  void observe(double yaw, bool keyframe)
  {
    if (!std::isfinite(yaw)) {throw std::runtime_error("invalid mapping yaw");}
    previous_ = yaw;
    if (keyframe && threshold_ > 0.) {reference_ = yaw;}
  }

private:
  double threshold_;
  double previous_ = 0.;
  std::optional<double> reference_;
};
}  // namespace atd_vo
