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
constexpr std::array causes{"none", "edge", "empty", "adjacent", "sparse", "range", "spread", "inconsistent",
  "coverage", "gap"};
constexpr std::array labels{"", "画像端", "5×5全欠測", "隣接欠測", "外周不足", "5m超", "距離差", "逆深度不一致",
  "高さ帯の観測不足", "高さ帯の連続欠測"};
constexpr std::array names{"clear", "obstacle", "missing", "outside", "occluded", "horizon"};
}

std::string diagnostics_json(const Plan & plan)
{
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << "{\"issue\":" << std::quoted(plan.input_issue) << ",\"required_m\":" << plan.required <<
    ",\"total\":" << plan.rejected.size() << ",\"passed\":" << plan.passed << ",\"rejected\":[";
  const char * separator = "";
  for (const auto & rejection : plan.rejected) {
    const auto & point = rejection.point;
    const auto limit = rejection.limit;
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
    out << ",\"missing_probes\":[";
    separator = "";
    for (size_t i = 0; i < plan.rejected.size(); ++i) {
      const auto & m = plan.rejected[i].missing;
      if (m.cause == Hole::none) {continue;}
      out << separator << '[' << i << ",\"" << causes[static_cast<size_t>(m.cause)] <<
        "\"," << m.upper << ',' << m.u << ',' << m.v << ',';
      if (m.cause == Hole::coverage || m.cause == Hole::gap) {
        out << m.min_valid << ',' << m.longest;
      } else {
        out << m.valid3 << ',' << m.valid5;
      }
      out << ']';
      separator = ",";
    }
    out << ']';
    if (f.scan) {
      const auto & s = *f.scan;
      out << ",\"vertical\":{\"bands\":" << s.bands << ",\"supported\":" << s.supported <<
        ",\"near\":" << s.near << ",\"sparse\":" << s.sparse << ",\"gaps\":" << s.gaps <<
        ",\"valid\":" << s.valid << ",\"samples\":" << s.samples;
      if (s.eye_origin) {
        out << ",\"eye_m\":" << (*s.eye_origin)[2] << ",\"half_height_m\":" << s.half_height_m;
      }
      out << '}';
    }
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
    if (f.scan) {
      const auto & s = *f.scan;
      if (s.eye_origin) {out << " 目線 " << (*s.eye_origin)[2] << " m";}
      out << " 高さ帯[補完 " << s.supported << " 手前 " << s.near << " 観測不足 " <<
        s.sparse << " 連続欠測 " << s.gaps << " 有効 " << s.valid << '/' << s.samples << ']';
    }
    std::array<unsigned, causes.size()> holes{};
    unsigned lower = 0, upper = 0;
    for (const auto & rejection : plan.rejected) {
      const auto & m = rejection.missing;
      if (m.cause == Hole::none) {continue;}
      ++holes[static_cast<size_t>(m.cause)];
      if (m.upper) {++upper;} else {++lower;}
    }
    if (lower + upper) {
      if (f.scan && f.scan->eye_origin) {
        out << " 欠測除外[目線 " << lower + upper;
      } else {
        out << " 欠測除外[下段 " << lower << " 上段 " << upper;
      }
      for (size_t i = 1; i < holes.size(); ++i) {
        if (holes[i]) {out << ' ' << labels[i] << ' ' << holes[i];}
      }
      out << ']';
      const auto & straight = plan.rejected[plan.rejected.size() / 2];
      const auto & m = straight.missing;
      if (m.cause != Hole::none) {
        out << " 直進 " << labels[static_cast<size_t>(m.cause)] <<
          " xyz=(" << straight.point[0] << ',' << straight.point[1] << ',' << straight.point[2] <<
          ")m uv=(" << m.u << ',' << m.v << ')';
        if (m.cause == Hole::coverage || m.cause == Hole::gap) {
          out << " 最小有効 " << m.min_valid << "/9 最長欠測 " << m.longest << "段";
        } else {
          out << " 有効 " << m.valid3 << "/9 " << m.valid5 << "/25";
        }
      }
    }
  }
  return std::move(out).str();
}

// One bounded copy per preview. Pixel (i,j) samples the original (i*step,j*step).
// Scaled intrinsics preserve the exact ray, including an off-centre principal point.
std::string depth_json(
  const DepthView & image, const CameraModel & model, int64_t stamp_ns,
  double rear_axle_height, double body_height, std::optional<FloorImu> imu)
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
  out << ']';
  if (imu) {
    out << ",\"floor_imu\":{\"state\":" << std::quoted(imu->state);
    if (imu->up[2] > .98) {
      out << ",\"up\":[" << imu->up[0] << ',' << imu->up[1] << ',' << imu->up[2] <<
        "],\"accel_samples\":" << imu->accel_samples << ",\"gyro_samples\":" << imu->gyro_samples <<
        ",\"rms\":" << imu->rms << ",\"peak\":" << imu->peak;
    }
    out << '}';
  }
  out << ",\"mm\":\"" << pixels << "\"}";
  return std::move(out).str();
}

std::string preview_json(
  const std::string & frame, int64_t stamp_ns, const GapPlanner & planner, const Plan & plan,
  const std::vector<XYZ> & obstacles, double speed, const std::string & depth,
  const GapPlanner * trial, const Plan * alternative)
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
  report << '"';
  const auto write_path = [&](const GapPlanner & source, const Plan & result) {
      const auto & t = source.settings().tuning;
      report << ",\"tuning\":[" << t.side_mm << ',' << t.longitudinal_mm << ',' <<
        t.wall_mm << ',' << t.candidates << ',' << t.step_mm << "],\"trajectory\":[";
      if (result.speed > 0.) {
        const char * separator = "";
        for (const auto & pose : source.arc(result.steering)) {
          if (pose.distance > result.clearance) {break;}
          report << separator << '[' << pose.x << ',' << pose.y << ']';
          separator = ",";
        }
      }
      report << ']';
    };
  write_path(planner, plan);
  const auto & vehicle = planner.settings();
  const double front = vehicle.vehicle_length - vehicle.rear_axle_to_rear;
  report << ",\"body\":[" << vehicle.vehicle_width << ',' << front << ',' <<
    vehicle.rear_axle_to_rear << ']';
  // Nearest opposed returns in each 50 mm slice along the vehicle axis.
  // This label is descriptive only. It is not a pass/fail condition.
  std::array<std::array<double, 2>, 25> slices{};
  for (auto & slice : slices) {slice = {-1.7, 1.7};}
  for (const auto & point : obstacles) {
    const double dx = point[0] - front;
    if (dx < 0. || dx >= 1.25 || std::abs(point[1]) >= 1.7) {continue;}
    auto & slice = slices[static_cast<size_t>(dx * 20)];
    if (point[1] < 0.) {slice[0] = std::max(slice[0], point[1]);}
    else {slice[1] = std::min(slice[1], point[1]);}
  }
  double narrowest = 3.4;
  std::optional<XYZ> gap;
  for (size_t i = 0; i < slices.size(); ++i) {
    const auto [right, left] = slices[i];
    if (right > -1.7 && left < 1.7 && left - right < narrowest) {
      narrowest = left - right;
      gap = XYZ{front + (i + .5) * .05, right, left};
    }
  }
  if (gap) {
    report << ",\"gap\":[" << (*gap)[0] << ',' << (*gap)[1] << ',' << (*gap)[2] << ']';
  }
  if (trial && alternative) {
    report << ",\"comparison\":{\"passed\":" << alternative->passed <<
      ",\"speed\":" << alternative->speed << ",\"clearance\":" << alternative->clearance;
    write_path(*trial, *alternative);
    report << '}';
  }
  if (plan.center_target) {
    report << ",\"center_target\":[" << (*plan.center_target)[0] << ',' << (*plan.center_target)[1] << ']';
  }
  if (!depth.empty()) {
    report << ",\"depth\":" << depth;
    if (plan.depth_filter && plan.depth_filter->scan) {
      report << ",\"scan_mm\":[";
      const auto & mm = plan.depth_filter->scan->mm;
      for (size_t i = 0; i < mm.size(); ++i) {report << (i ? "," : "") << mm[i];}
      report << ']';
    }
  }
  report << '}';
  return std::move(report).str();
}
}  // namespace atd_ftg
