#include "atd_ftg/preview.hpp"

#include <algorithm>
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
  out << ']';
  if (plan.depth_filter) {
    const auto & f = *plan.depth_filter;
    out << ",\"depth_filter\":{\"missing\":" << f.missing << ",\"recovered\":" << f.recovered <<
      ",\"foreground\":" << f.foreground << ",\"valid3\":" << f.valid3 << ",\"valid5\":" << f.valid5 <<
      ",\"floor_removed\":" << f.floor_removed << ",\"floor_added\":" << f.floor_added;
    if (f.floor) {
      const auto & p = *f.floor;
      out << ",\"floor\":{\"height_m\":" << p.camera_height << ",\"delta_m\":" << p.height_delta <<
        ",\"forward\":" << p.forward << ",\"left\":" << p.left << ",\"rms_m\":" << p.rms <<
        ",\"support\":" << p.support << '}';
    }
    out << '}';
  }
  out << '}';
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
  if (plan.depth_filter) {
    const auto & f = *plan.depth_filter;
    out << " 孤立欠測の通過 " << f.recovered << "/" << f.missing <<
      " 近傍遮蔽 " << f.foreground << (f.floor ? " 床推定あり" : " 床推定保留");
  }
  return std::move(out).str();
}

// One bounded copy per preview. Pixel (i,j) samples the original (i*step,j*step).
// Scaled intrinsics preserve the exact ray, including an off-centre principal point.
std::string depth_json(
  const DepthView & image, const CameraModel & model, int64_t stamp_ns,
  double rear_axle_height, double body_height)
{
  if (!model.width || !model.height || !(model.fx > 0.) || !(model.fy > 0.) ||
    !std::isfinite(model.fx) || !std::isfinite(model.fy) ||
    !std::isfinite(model.cx) || !std::isfinite(model.cy)) {return "null";}
  const auto step = std::max((model.width + 127) / 128, (model.height + 95) / 96);
  const auto width = (model.width + step - 1) / step;
  const auto height = (model.height + step - 1) / step;
  std::string pixels;
  pixels.reserve(width * height * 4);
  constexpr char hex[] = "0123456789abcdef";
  for (uint32_t v = 0; v < model.height; v += step) {
    for (uint32_t u = 0; u < model.width; u += step) {
      const auto d = image.at(u, v);
      const unsigned mm = d > 0. && d < 65.535 ? std::lround(d * 1000.) : 0;
      for (int shift : {12, 8, 4, 0}) {pixels.push_back(hex[(mm >> shift) & 15U]);}
    }
  }
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::setprecision(10) << "{\"stamp_ns\":" << stamp_ns <<
    ",\"width\":" << width << ",\"height\":" << height << ",\"step\":" << step <<
    ",\"intrinsics\":[" << model.fx / step << ',' << model.fy / step << ',' <<
    model.cx / step << ',' << model.cy / step << "],\"rear_axle_m\":" << rear_axle_height <<
    ",\"body_m\":" << body_height << ",\"origin\":[" << model.origin[0] << ',' <<
    model.origin[1] << ',' << model.origin[2] << "],\"axes\":[";
  for (size_t i = 0; i < model.axes.size(); ++i) {
    const auto & a = model.axes[i];
    out << (i ? ",[" : "[") << a[0] << ',' << a[1] << ',' << a[2] << ']';
  }
  out << "],\"mm\":\"" << pixels << "\"}";
  return std::move(out).str();
}

std::string preview_json(
  const std::string & frame, int64_t stamp_ns, const GapPlanner & planner, const Plan & plan,
  const std::vector<XYZ> & obstacles, double speed, const std::string & depth)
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
  if (!depth.empty()) {report << ",\"depth\":" << depth;}
  report << '}';
  return std::move(report).str();
}
}  // namespace atd_ftg
