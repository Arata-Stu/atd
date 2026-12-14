#ifndef ATD_FTG__PREVIEW_HPP_
#define ATD_FTG__PREVIEW_HPP_

#include "atd_ftg/floor_imu.hpp"

namespace atd_ftg
{
std::string diagnostics_json(const Plan & plan);
std::string decision_summary(const Plan & plan);

std::string depth_json(
  const DepthView & image, const CameraModel & model, int64_t stamp_ns,
  double rear_axle_height, double body_height, std::optional<FloorImu> imu = std::nullopt);

std::string preview_json(
  const std::string & frame, int64_t stamp_ns, const GapPlanner & planner, const Plan & plan,
  const std::vector<XYZ> & obstacles, double speed, const std::string & depth = {},
  const GapPlanner * trial = nullptr, const Plan * alternative = nullptr);
}
#endif  // ATD_FTG__PREVIEW_HPP_
