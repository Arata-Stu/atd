#include "atd_ftg/preview.hpp"

#include <array>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>

namespace atd_ftg
{
namespace
{
constexpr int PREVIEW_ROWS = 24, PREVIEW_COLUMNS = 34;
constexpr double PREVIEW_CELL_M = .1, PREVIEW_X_MIN_M = -.4, PREVIEW_Y_MIN_M = -1.7;
constexpr std::array names{"clear", "obstacle", "missing", "outside", "occluded", "horizon"};
}

std::string diagnostics_json(const Plan & plan)
{
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << "{\"issue\":" << std::quoted(plan.input_issue) << ",\"required_m\":" << plan.required <<
    ",\"passed\":" << plan.passed << ",\"rejected\":[";
  const char * separator = "";
  for (const auto & [limit, point] : plan.rejected) {
    if (limit == Limit::none) {continue;}
    out << separator << "[\"" << names[static_cast<size_t>(limit)] << "\"";
    if (limit != Limit::horizon) {
      out << ',' << point[0] << ',' << point[1] << ',' << point[2];
    }
    out << ']';
    separator = ",";
  }
  out << "]}";
  return std::move(out).str();
}

std::string decision_summary(const Plan & plan)
{
  if (!plan.input_issue.empty()) {return plan.input_issue;}
  std::array<unsigned, names.size()> counts{};
  for (const auto & rejection : plan.rejected) {++counts[static_cast<size_t>(rejection.limit)];}
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << "通過 " << plan.passed << "/" << plan.rejected.size() <<
    " 車体干渉 " << counts[1] << " Depth欠測 " << counts[2] << " 視野外 " << counts[3] <<
    " 奥行き不足 " << counts[4] << " 探索距離不足 " << counts[5] << std::fixed <<
    std::setprecision(3) << " 通過可能 " << plan.clearance << " m / 必要 " << plan.required << " m";
  return std::move(out).str();
}

std::string preview_json(
  const std::string & frame, int64_t stamp_ns, const GapPlanner & planner, const Plan & plan,
  const std::vector<XYZ> & obstacles, double speed)
{
  std::array<uint8_t, PREVIEW_ROWS * PREVIEW_COLUMNS / 8> grid{};
  for (const auto & obstacle : obstacles) {
    const int row = std::floor((obstacle[0] - PREVIEW_X_MIN_M) / PREVIEW_CELL_M);
    const int column = std::floor((obstacle[1] - PREVIEW_Y_MIN_M) / PREVIEW_CELL_M);
    if (row >= 0 && row < PREVIEW_ROWS && column >= 0 && column < PREVIEW_COLUMNS) {
      const auto index = row * PREVIEW_COLUMNS + column;
      grid[index / 8] |= 1U << (index % 8);
    }
  }
  std::ostringstream report;
  report.imbue(std::locale::classic());
  report << std::setprecision(6) << "{\"stamp_ns\":" << stamp_ns <<
    ",\"frame\":" << std::quoted(frame) <<
    ",\"state\":\"" << plan.state << "\",\"input_speed_mps\":" << speed <<
    ",\"target_speed_mps\":" << plan.speed << ",\"steering_rad\":" << plan.steering <<
    ",\"clearance_m\":" << plan.clearance << ",\"diagnostics\":" << diagnostics_json(plan) <<
    ",\"occupied\":\"";
  constexpr char hex[] = "0123456789abcdef";
  for (const auto byte : grid) {
    report << hex[byte >> 4] << hex[byte & 15];
  }
  report << "\",\"trajectory\":[";
  if (plan.speed > 0.) {
    const char * separator = "";
    for (const auto & pose : planner.arc(plan.steering)) {
      if (pose.distance > plan.clearance) {
        break;
      }
      report << separator << '[' << pose.x << ',' << pose.y << ']';
      separator = ",";
    }
  }
  report << ']';
  if (plan.center_target) {
    report << ",\"center_target\":[" << (*plan.center_target)[0] << ',' << (*plan.center_target)[1] << ']';
  }
  report << '}';
  return std::move(report).str();
}
}  // namespace atd_ftg
