#pragma once

#include "atd_planning/reference_document.hpp"

namespace atd_planning
{
// Compare the two paths near the vehicle, including the part used for steering.
// These tolerances are conservative edit filters, not vehicle performance limits.
inline void check_join(
  const Reference & before, const Reference & after, double x, double y, double heading,
  double speed, double horizon)
{
  const auto project = [&](const Reference & ref) {
      Planner planner(ref, horizon, .75);
      const auto p = planner.update(1, x, y, heading, speed, "preview", 0);
      if (!p.reason.empty()) {throw std::invalid_argument(p.reason);}
      return p.station;
    };
  const auto a = project(before), b = project(after);
  const auto tangent = [](const Reference & ref, double s) {
      const auto p = ref.sample(s).first, q = ref.sample(s + .1).first;
      return std::atan2(q.y - p.y, q.x - p.x);
    };
  const auto turn = [&](const Reference & ref, double s) {
      return std::remainder(tangent(ref, s + .1) - tangent(ref, s), 2 * std::acos(-1.));
    };
  for (double d = 0.; d <= horizon; d += .05) {
    const auto p = before.sample(a + d).first, q = after.sample(b + d).first;
    const auto angle = tangent(before, a + d) - tangent(after, b + d);
    if (std::hypot(p.x - q.x, p.y - q.y) > .05 || std::cos(angle) < std::cos(.15) ||
      std::abs(turn(before, a + d) - turn(after, b + d)) > .10)
    {
      throw std::invalid_argument("車両付近の位置・方向・曲率の差が大きいため、別の区間で再度反映してください");
    }
  }
}
}  // namespace atd_planning
