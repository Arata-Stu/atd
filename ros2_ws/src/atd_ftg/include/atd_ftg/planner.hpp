#ifndef ATD_FTG__PLANNER_HPP_
#define ATD_FTG__PLANNER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace atd_ftg
{
inline constexpr double BODY_HEIGHT_M = .17;
inline constexpr int64_t COMMAND_AGE_NS = 150'000'000;
inline constexpr int64_t CORRIDOR_WIDTH_HOLD_NS = 1'000'000'000;

using XY = std::array<double, 2>;
using XYZ = std::array<double, 3>;
using Axes = std::array<XYZ, 3>;

enum class DepthEncoding {Float32Metres, UInt16Millimetres};

class DepthView
{
public:
  DepthView(
    uint32_t width, uint32_t height, uint32_t step, DepthEncoding encoding, bool big_endian,
    std::span<const uint8_t> bytes);

  double at(uint32_t column, uint32_t row) const;

private:
  uint32_t step_;
  DepthEncoding encoding_;
  bool swap_;
  std::span<const uint8_t> bytes_;
};

Axes optical_axes(const std::array<double, 4> & rotation);

struct CameraModel
{
  uint32_t width, height;
  double fx, fy, cx, cy;
  XYZ origin;
  Axes axes;
  bool operator==(const CameraModel &) const = default;
};

enum class Limit {none, obstacle, missing, outside, occluded, horizon};

// Failure of a masked probe. Keep this with the arc until the stopping-distance
// check: many short probes belong to candidates that still pass.
enum class Hole {none, edge, empty, adjacent, sparse, range, spread, inconsistent, coverage, gap};

struct MissingProbe
{
  Hole cause = Hole::none;
  unsigned valid3 = 0, valid5 = 0;
  uint32_t u = 0, v = 0;
  bool upper = false;
  // Band failures report the least observed column and the longest vertical gap.
  unsigned min_valid = 0, longest = 0;
};

// Boolean visibility callbacks remain usable by standalone planner clients.
struct Sight
{
  Sight(bool clear) : limit(clear ? Limit::none : Limit::occluded) {}
  Sight(Limit reason, MissingProbe probe = {}) : limit(reason), missing(probe) {}
  operator bool() const {return limit == Limit::none;}
  Limit limit;
  MissingProbe missing{};
};

struct Rejection
{
  Limit limit = Limit::none;
  XYZ point{};
  MissingProbe missing{};
};

struct FloorPlane
{
  static constexpr double inlier_m = .006;
  static constexpr double max_delta_m = .020;
  // z = intercept + forward*x + left*y in the configured ground frame.
  double intercept, forward, left, rms, support, camera_height, height_delta;
  double at(double x, double y) const {return intercept + forward * x + left * y;}
};

// Rebuilt from one image. Index 180 is forward, +1 is 0.5 degrees left.
// The nearest occupied range alone cannot establish free space.
struct VerticalScan
{
  static constexpr double spacing_m = .005;
  static constexpr int half_levels = 4;
  static constexpr double half_height_m = spacing_m * half_levels;
  std::optional<XYZ> eye_origin;
  std::array<uint16_t, 361> mm{};
  unsigned bands = 0, supported = 0, near = 0, sparse = 0, gaps = 0;
  unsigned samples = 0, valid = 0;
};

struct DepthFilter
{
  std::optional<FloorPlane> floor;
  std::optional<VerticalScan> scan;
  std::size_t missing = 0, recovered = 0, foreground = 0, valid3 = 0, valid5 = 0;
  std::size_t floor_removed = 0, floor_added = 0;
};

class DepthProjection
{
public:
  DepthProjection(CameraModel model, double body_height, bool allow_far_clip);

  std::optional<FloorPlane> estimate_floor(const DepthView & image) const;
  std::vector<XYZ> obstacles(
    const DepthView & image, DepthFilter * filter = nullptr, bool eye_level = false) const;
  Sight visible(
    const DepthView & image, double x, double y, double z, DepthFilter * filter = nullptr) const;
  const XYZ & origin() const {return model_.origin;}

private:
  Sight probe(
    const DepthView & image, double x, double y, double z, DepthFilter * filter) const;
  CameraModel model_;
  double max_height_;
  bool allow_far_clip_;
  std::vector<XYZ> columns_, rows_;
};

class RecentCorridorWidth
{
public:
  std::optional<double> get(int64_t now_ns);
  void observe(int64_t now_ns, double width);

private:
  std::optional<std::pair<int64_t, double>> sample_;
};

struct Tuning
{
  int64_t side_mm = 55, longitudinal_mm = 55, wall_mm = 350, candidates = 21, step_mm = 35;
  bool operator==(const Tuning &) const = default;
  std::vector<int64_t> values() const
  {
    return {side_mm, longitudinal_mm, wall_mm, candidates, step_mm};
  }
  static Tuning parse(std::span<const int64_t> values);
};

struct Settings
{
  double wheelbase = .257;
  double steering_limit = .4886921905584123;
  double speed_limit = .5;
  double speed_tau = .5;
  double deceleration = 1.8;
  double vehicle_length = .35;
  double vehicle_width = .19;
  double rear_axle_to_rear = .1065;
  double body_height = BODY_HEIGHT_M;
  Tuning tuning;
};

struct ArcPose
{
  double distance, x, y, cos_yaw, sin_yaw;
};

struct Plan
{
  std::string state = "waiting_input";
  double steering = 0.;
  double speed = 0.;
  double clearance = 0.;
  double required = 0.;
  std::string input_issue;
  std::optional<DepthFilter> depth_filter;
  std::vector<Rejection> rejected;  // left and right in the same order as angles_
  std::size_t passed = 0;
  std::vector<XY> gaps;
  std::string center_mode = "gap_only";
  std::optional<std::size_t> boundary_foreground_rejected;
  std::optional<double> corridor_width;
  std::optional<XY> center_target;
  std::optional<double> center_error;
  std::optional<double> wall_margin_deficit;
};

class GapPlanner
{
public:
  explicit GapPlanner(Settings settings);

  using Visibility = std::function<Sight(double, double, double)>;
  Plan plan(
    const std::vector<XYZ> & obstacles, const Visibility & visible, double speed, double steering,
    std::optional<double> recent_width = std::nullopt,
    std::optional<XY> camera_xy = std::nullopt, const VerticalScan * scan = nullptr) const;

  std::vector<ArcPose> arc(double steering) const;
  double stopping_distance(double speed) const;
  const Settings & settings() const {return settings_;}

private:
  struct CorridorLine;
  std::optional<CorridorLine> corridor_line(
    const std::vector<XYZ> & obstacles, bool eye_level) const;
  double clearance(
    const std::vector<ArcPose> & arc, const std::vector<XYZ> & obstacles,
    const Visibility & visible, std::span<const double> heights, Rejection & rejection) const;
  std::optional<double> lateral_at(double angle, double forward, double clearance) const;

  Settings settings_;
  double rear_, front_, half_width_;
  std::vector<double> angles_;
  std::vector<std::vector<ArcPose>> arcs_;
};
}  // namespace atd_ftg
#endif  // ATD_FTG__PLANNER_HPP_
