#include "atd_ftg/planner.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <numbers>
#include <ranges>
#include <set>
#include <stdexcept>

namespace atd_ftg
{
namespace
{
constexpr double NEAR_M = .025;
constexpr double FAR_M = 5.;
constexpr double VOXEL_M = .025;
constexpr double GROUND_TOLERANCE_M = .012;
constexpr double LOOKAHEAD_M = 1.25;
constexpr double NEAR_FIELD_M = .21;
constexpr double VERTICAL_PADDING_M = .025;
constexpr double CENTER_SLICE_M = .15;
constexpr double CENTER_FIRST_X_M = .45;
constexpr std::size_t CENTER_SLICE_COUNT = 10;
constexpr double CENTER_MAX_EXTRAPOLATION_M = .55;
constexpr double CENTER_WEIGHT = 3.;
constexpr double BOUNDARY_BEARING_BIN_RAD = 2. * std::numbers::pi / 180.;
constexpr double BOUNDARY_RANGE_THICKNESS_M = .15;
constexpr double INF = std::numeric_limits<double>::infinity();
constexpr int BEARING_BINS = 90;

std::size_t scan_bin(double dx, double dy)
{
  return static_cast<std::size_t>(180 + std::lround(std::atan2(dy, dx) * 360. / std::numbers::pi));
}

double dot(const XYZ & a, const XYZ & b)
{
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

bool positive_finite(double value)
{
  return std::isfinite(value) && value > 0.;
}

std::vector<XYZ> foreground_boundaries(const std::vector<XYZ> & obstacles, XY camera)
{
  struct Sample {std::size_t bearing; double radial;};
  std::array<double, 2 * BEARING_BINS + 1> nearest;
  nearest.fill(INF);
  std::vector<Sample> samples;
  samples.reserve(obstacles.size());
  for (const auto & point : obstacles) {
    const auto dx = point[0] - camera[0];
    const auto dy = point[1] - camera[1];
    const auto radial = std::hypot(dx, dy);
    const auto bin = static_cast<int>(std::floor(std::atan2(dy, dx) / BOUNDARY_BEARING_BIN_RAD));
    const auto bearing = static_cast<std::size_t>(std::clamp(bin, -BEARING_BINS, BEARING_BINS) +
      BEARING_BINS);
    nearest[bearing] = std::min(nearest[bearing], radial);
    samples.push_back({bearing, radial});
  }
  std::vector<XYZ> foreground;
  foreground.reserve(obstacles.size());
  for (std::size_t i = 0; i < samples.size(); ++i) {
    const auto [bearing, radial] = samples[i];
    if (radial <= nearest[bearing] + BOUNDARY_RANGE_THICKNESS_M) {
      foreground.push_back(obstacles[i]);
    }
  }
  return foreground;
}
}  // namespace

DepthView::DepthView(
  uint32_t width, uint32_t height, uint32_t step, DepthEncoding encoding, bool big_endian,
  std::span<const uint8_t> bytes)
: step_(step), encoding_(encoding), swap_(big_endian != (std::endian::native == std::endian::big)),
  bytes_(bytes)
{
  const auto pixel_size = encoding == DepthEncoding::Float32Metres ? 4UL : 2UL;
  if (width == 0 || height == 0 || step < pixel_size * width ||
    bytes.size() != static_cast<uint64_t>(height) * step)
  {
    throw std::invalid_argument("Depth の寸法・step・データ長が一致しません");
  }
}

double DepthView::at(uint32_t column, uint32_t row) const
{
  const auto * line = bytes_.data() + static_cast<std::size_t>(row) * step_;
  if (encoding_ == DepthEncoding::UInt16Millimetres) {
    uint16_t bits;
    std::memcpy(&bits, line + static_cast<std::size_t>(column) * 2, 2);
    if (swap_) {
      bits = static_cast<uint16_t>((bits >> 8) | (bits << 8));
    }
    return static_cast<float>(bits * .001);
  }
  uint32_t bits;
  std::memcpy(&bits, line + static_cast<std::size_t>(column) * 4, 4);
  if (swap_) {
    bits = (bits >> 24) | ((bits >> 8) & 0x0000ff00U) |
      ((bits << 8) & 0x00ff0000U) | (bits << 24);
  }
  return std::bit_cast<float>(bits);
}

Axes optical_axes(const std::array<double, 4> & rotation)
{
  const auto [qx, qy, qz, qw] = rotation;
  const auto norm = std::hypot(std::hypot(qx, qy), std::hypot(qz, qw));
  if (!positive_finite(norm)) {
    throw std::invalid_argument("Depth optical frame の回転が不正です");
  }
  const auto x = qx / norm;
  const auto y = qy / norm;
  const auto z = qz / norm;
  const auto w = qw / norm;
  return {{
    {1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)},
    {2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)},
    {2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)}
  }};
}

DepthProjection::DepthProjection(CameraModel model, double body_height, bool allow_far_clip)
: model_(model), max_height_(body_height + VERTICAL_PADDING_M + VOXEL_M / 2),
  allow_far_clip_(allow_far_clip)
{
  if (model.width == 0 || model.height == 0 || !positive_finite(model.fx) ||
    !positive_finite(model.fy) || !std::isfinite(model.cx) || !std::isfinite(model.cy) ||
    !std::ranges::all_of(model.origin, [](double v) {return std::isfinite(v);}))
  {
    throw std::invalid_argument("整列済み Depth の CameraInfo または取付位置が不正です");
  }
  const auto & [right, down, forward] = model.axes;
  for (uint32_t u = 0; u < model.width; ++u) {
    const auto offset = u - model.cx;
    columns_.push_back({
      right[0] * offset / model.fx, right[1] * offset / model.fx, right[2] * offset / model.fx});
  }
  for (uint32_t v = 0; v < model.height; ++v) {
    const auto offset = v - model.cy;
    rows_.push_back({
      down[0] * offset / model.fy + forward[0], down[1] * offset / model.fy + forward[1],
      down[2] * offset / model.fy + forward[2]});
  }
}

std::vector<XYZ> DepthProjection::obstacles(
  const DepthView & image, DepthFilter * filter, bool eye_level) const
{
  std::set<std::array<int, 3>> voxels;
  auto * scan = filter && filter->scan ? &*filter->scan : nullptr;
  if (scan) {*scan = {};}
  if (eye_level) {
    if (!scan || model_.origin[2] <= VerticalScan::half_height_m) {
      throw std::invalid_argument("目線スキャンには有効な光学中心高とスキャン設定が必要です");
    }
    scan->eye_origin = model_.origin;
  }
  // In filtered mode keep even one-pixel-wide returns, including odd rows/columns.
  const auto stride = filter ? 1U : 2U;
  const auto min_z = GROUND_TOLERANCE_M - (filter && filter->floor ? FloorPlane::max_delta_m : 0.);
  for (std::size_t v = 0; v < rows_.size(); v += stride) {
    const auto & row = rows_[v];
    for (std::size_t u = 0; u < columns_.size(); u += stride) {
      const auto d = image.at(u, v);
      if (!(d >= NEAR_M && d < FAR_M)) {
        continue;
      }
      const auto & column = columns_[u];
      const auto z = model_.origin[2] + d * (row[2] + column[2]);
      const bool in_eye = eye_level && std::abs(z - model_.origin[2]) <= VerticalScan::half_height_m;
      if (!(z > min_z && (z <= max_height_ || in_eye))) {
        continue;
      }
      const auto x = model_.origin[0] + d * (row[0] + column[0]);
      const auto y = model_.origin[1] + d * (row[1] + column[1]);
      if (x >= -FAR_M && x < CENTER_FIRST_X_M + CENTER_SLICE_COUNT * CENTER_SLICE_M &&
        std::abs(y) <= LOOKAHEAD_M + .4)
      {
        const bool raw_obstacle = z > GROUND_TOLERANCE_M;
        bool obstacle = raw_obstacle;
        if (filter && filter->floor && x >= .30 && x < 2.1 && std::abs(y) < .85) {
          const auto floor = filter->floor->at(x, y);
          // Only discard returns consistent with the plane. Never lift the
          // original ground cutoff above 20 mm or change the roof clearance.
          if (std::abs(floor) <= FloorPlane::max_delta_m) {
            const auto relative = z - floor;
            if (raw_obstacle && z <= .020 && std::abs(relative) <= FloorPlane::inlier_m) {
              obstacle = false;
              ++filter->floor_removed;
            } else if (!raw_obstacle && relative > GROUND_TOLERANCE_M) {
              obstacle = true;
              ++filter->floor_added;
            }
          }
        }
        if (!obstacle) {continue;}
        if (scan && (!eye_level || in_eye) && x > model_.origin[0]) {
          const auto dx = x - model_.origin[0], dy = y - model_.origin[1];
          auto & nearest = scan->mm[scan_bin(dx, dy)];
          const auto mm = std::max(1., std::floor(1000. * std::hypot(dx, dy)));
          if (mm < 65536 && (!nearest || mm < nearest)) {nearest = static_cast<uint16_t>(mm);}
        }
        // Preserve the complete collision cloud even when guidance uses one band.
        if (z > max_height_) {continue;}
        voxels.insert({static_cast<int>(std::floor(x / VOXEL_M)),
          static_cast<int>(std::floor(y / VOXEL_M)), static_cast<int>(std::floor(z / VOXEL_M))});
      }
    }
  }
  std::vector<XYZ> points;
  points.reserve(voxels.size());
  for (const auto & [x, y, z] : voxels) {
    points.push_back({(x + .5) * VOXEL_M, (y + .5) * VOXEL_M, (z + .5) * VOXEL_M});
  }
  return points;
}

Sight DepthProjection::probe(
  const DepthView & image, double x, double y, double z, DepthFilter * filter) const
{
  const XYZ offset{x - model_.origin[0], y - model_.origin[1], z - model_.origin[2]};
  const auto & [right, down, forward] = model_.axes;
  const auto d = dot(forward, offset);
  if (d < NEAR_M) {
    return Limit::outside;
  }
  const auto u = std::nearbyint(model_.cx + model_.fx * dot(right, offset) / d);
  const auto v = std::nearbyint(model_.cy + model_.fy * dot(down, offset) / d);
  if (!(0 <= u && u < model_.width && 0 <= v && v < model_.height)) {
    return Limit::outside;
  }
  const auto measured = image.at(static_cast<uint32_t>(u), static_cast<uint32_t>(v));
  const auto required = d + VOXEL_M;
  if (measured > 0. && (measured != INF || allow_far_clip_)) {
    return required <= std::min(measured, FAR_M);
  }
  if (!filter) {return Limit::missing;}
  ++filter->missing;

  // Evaluate masked box convolutions only at missing probes, on original pixels.
  // On a plane inverse depth is affine, so opposite pairs predict the same centre.
  unsigned inner = 0, valid = 0;
  double nearest = INF, farthest = 0., sum = 0.;
  std::array<double, 9> inverse{};
  for (int j = -2; j <= 2; ++j) {
    for (int i = -2; i <= 2; ++i) {
      if (u + i < 0 || u + i >= model_.width || v + j < 0 || v + j >= model_.height) {continue;}
      const auto z_m = image.at(static_cast<uint32_t>(u + i), static_cast<uint32_t>(v + j));
      if (!positive_finite(z_m)) {continue;}
      ++valid;
      nearest = std::min(nearest, z_m);
      farthest = std::max(farthest, z_m);
      if (std::abs(i) <= 1 && std::abs(j) <= 1) {
        ++inner;
        inverse[(j + 1) * 3 + i + 1] = 1. / z_m;
        sum += 1. / z_m;
      }
    }
  }
  filter->valid3 += inner;
  filter->valid5 += valid;
  if (nearest < required) {
    ++filter->foreground;
    return Limit::occluded;
  }
  const auto missing = [&](Hole reason) {
      return Sight{Limit::missing, {reason, inner, valid, static_cast<uint32_t>(u),
        static_cast<uint32_t>(v)}};
    };
  if (u < 2 || v < 2 || u + 2 >= model_.width || v + 2 >= model_.height) {
    return missing(Hole::edge);
  }
  if (!valid) {return missing(Hole::empty);}
  // Sparse neighbourhoods can enter the vertical fallback. Preserve edge vetoes.
  if (filter->scan || (inner == 8 && valid >= 22)) {
    if (farthest > FAR_M) {return missing(Hole::range);}
    if (farthest > 1.15 * nearest) {return missing(Hole::spread);}
  }
  if (inner != 8) {return missing(Hole::adjacent);}
  if (valid < 22) {return missing(Hole::sparse);}
  const auto mean = sum / inner;
  for (int i = 0; i < 4; ++i) {
    if (std::abs((inverse[i] + inverse[8 - i]) * .5 - mean) > .015 * mean) {
      return missing(Hole::inconsistent);
    }
  }
  ++filter->recovered;
  return true;
}

Sight DepthProjection::visible(
  const DepthView & image, double x, double y, double z, DepthFilter * filter) const
{
  const auto centre = probe(image, x, y, z, filter);
  if (!filter || !filter->scan || centre.limit == Limit::outside ||
    centre.limit == Limit::occluded) {return centre;}

  auto & scan = *filter->scan;
  const auto dx = x - model_.origin[0], dy = y - model_.origin[1];
  if (dx <= 0.) {return Limit::outside;}
  const auto nearest = scan.mm[scan_bin(dx, dy)];
  if (nearest && nearest * .001 < std::hypot(dx, dy) + VOXEL_M) {
    ++scan.near;
    return Limit::occluded;
  }
  // Never interpolate across a measured depth edge or an image boundary.
  if (!centre && centre.missing.cause != Hole::empty && centre.missing.cause != Hole::adjacent &&
    centre.missing.cause != Hole::sparse) {return centre;}

  // Project a vertical strip in vehicle coordinates. Reproject every height to
  // account for camera pitch/roll. Three adjacent columns must each have support.
  constexpr int middle = VerticalScan::half_levels;
  constexpr int levels = 2 * middle + 1;
  constexpr double spacing = VerticalScan::spacing_m;
  const auto & [right, down, forward] = model_.axes;
  std::array<unsigned, 3> valid{}, run{};
  unsigned longest = 0;
  auto detail = centre.missing;
  bool foreground = false;
  for (int i = -middle; i <= middle; ++i) {
    const XYZ offset{dx, dy, z + i * spacing - model_.origin[2]};
    const auto d = dot(forward, offset);
    if (d < NEAR_M) {return Limit::outside;}
    const auto u = std::nearbyint(model_.cx + model_.fx * dot(right, offset) / d);
    const auto v = std::nearbyint(model_.cy + model_.fy * dot(down, offset) / d);
    if (!(1 <= u && u + 1 < model_.width && 0 <= v && v < model_.height)) {
      return Limit::outside;
    }
    if (i == 0) {
      detail.u = static_cast<uint32_t>(u);
      detail.v = static_cast<uint32_t>(v);
    }
    for (int lane = 0; lane < 3; ++lane) {
      const auto measured = image.at(static_cast<uint32_t>(u) + lane - 1, static_cast<uint32_t>(v));
      if (positive_finite(measured) || (allow_far_clip_ && measured == INF)) {
        foreground |= std::min(measured, FAR_M) < d + VOXEL_M;
        ++valid[lane];
        run[lane] = 0;
      } else {
        longest = std::max(longest, ++run[lane]);
      }
    }
  }
  ++scan.bands;
  scan.samples += levels * valid.size();
  scan.valid += valid[0] + valid[1] + valid[2];
  if (foreground) {
    ++scan.near;
    return Limit::occluded;
  }
  if (std::ranges::min(valid) < 6 || longest > 2) {
    const bool sparse = std::ranges::min(valid) < 6;
    if (sparse) {++scan.sparse;} else {++scan.gaps;}
    detail.cause = sparse ? Hole::coverage : Hole::gap;
    detail.min_valid = std::ranges::min(valid);
    detail.longest = longest;
    return Sight{Limit::missing, detail};
  }
  if (!centre) {++scan.supported;}
  return true;
}

std::optional<double> RecentCorridorWidth::get(int64_t now_ns)
{
  if (sample_) {
    const auto [stamp, width] = *sample_;
    if (stamp <= now_ns && now_ns - stamp <= CORRIDOR_WIDTH_HOLD_NS) {
      return width;
    }
    sample_.reset();
  }
  return std::nullopt;
}

void RecentCorridorWidth::observe(int64_t now_ns, double width)
{
  if (const auto previous = get(now_ns); previous && std::abs(*previous - width) <= .25) {
    width = .75 * *previous + .25 * width;
  }
  sample_ = std::pair{now_ns, width};
}

Tuning Tuning::parse(std::span<const int64_t> v)
{
  if (v.size() != 5 || v[0] < 20 || v[0] > 120 || v[1] < 35 || v[1] > 150 ||
    v[2] < 100 || v[2] > 600 || v[3] < 21 || v[3] > 41 || v[3] % 2 != 1 ||
    v[4] < 20 || v[4] > 35 || v[4] % 5 != 0)
  {
    throw std::invalid_argument("FTG 調整値が範囲外です");
  }
  return {v[0], v[1], v[2], v[3], v[4]};
}

GapPlanner::GapPlanner(Settings settings)
: settings_(settings), rear_(settings.rear_axle_to_rear), front_(settings.vehicle_length - rear_),
  half_width_(settings.vehicle_width / 2)
{
  const std::array positive{settings.wheelbase, settings.steering_limit, settings.speed_limit,
    settings.speed_tau, settings.deceleration, settings.vehicle_length, settings.vehicle_width,
    settings.rear_axle_to_rear, settings.body_height};
  if (!std::ranges::all_of(positive, positive_finite) || front_ <= 0. ||
    settings.steering_limit >= std::numbers::pi / 2)
  {
    throw std::invalid_argument("FTG の車体寸法・操舵・速度設定が不正です");
  }
  const auto half = Tuning::parse(settings.tuning.values()).candidates / 2;
  for (auto index = -half; index <= half; ++index) {
    angles_.push_back(settings.steering_limit * index / half);
    arcs_.push_back(arc(angles_.back()));
  }
}

std::vector<ArcPose> GapPlanner::arc(double steering) const
{
  std::vector<ArcPose> poses;
  const auto curvature = std::tan(steering) / settings_.wheelbase;
  const double step_m = settings_.tuning.step_mm * .001;
  for (int step = 1; step * step_m <= LOOKAHEAD_M; ++step) {
    const auto distance = step * step_m;
    const auto yaw = distance * curvature;
    const auto s = std::sin(yaw);
    const auto c = std::cos(yaw);
    poses.push_back({distance, curvature ? s / curvature : distance,
      curvature ? (1 - c) / curvature : 0., c, s});
  }
  return poses;
}

double GapPlanner::clearance(
  const std::vector<ArcPose> & poses, const std::vector<XYZ> & obstacles,
  const Visibility & visible, std::span<const double> heights, Rejection & rejection) const
{
  double clear = 0.;
  for (const auto & [distance, x, y, c, s] : poses) {
    for (const auto & [ox, oy, oz] : obstacles) {
      const auto dx = ox - x;
      const auto dy = oy - y;
      const auto longitudinal = c * dx + s * dy;
      if (oz <= settings_.body_height + VERTICAL_PADDING_M &&
        longitudinal >= -rear_ - settings_.tuning.longitudinal_mm * .001 &&
        longitudinal <= front_ + settings_.tuning.longitudinal_mm * .001 &&
        std::abs(-s * dx + c * dy) <= half_width_ + settings_.tuning.side_mm * .001)
      {
        rejection = {Limit::obstacle, {ox, oy, oz}};
        return clear;
      }
    }
    if (distance < NEAR_FIELD_M) {
      continue;
    }
    const auto front_x = x + c * front_;
    const auto front_y = y + s * front_;
    for (const auto side : {-half_width_, 0., half_width_}) {
      for (const auto height : heights) {
        const XYZ point{front_x - s * side, front_y + c * side, height};
        const auto sight = visible(point[0], point[1], point[2]);
        if (!sight) {
          rejection = {sight.limit, point, sight.missing};
          rejection.missing.upper = heights.size() == 2 && height == heights.back();
          return clear;
        }
      }
    }
    clear = distance;
  }
  rejection.limit = Limit::horizon;
  return clear;
}

double GapPlanner::stopping_distance(double speed) const
{
  const auto tail_speed = std::min(speed, settings_.deceleration * settings_.speed_tau);
  const auto braking = (speed * speed - tail_speed * tail_speed) / (2 * settings_.deceleration);
  return .04 + speed * (COMMAND_AGE_NS / 1e9) + braking + tail_speed * settings_.speed_tau;
}

struct GapPlanner::CorridorLine
{
  double first_x, last_x, mean_x, mean_y, slope;
  std::optional<double> width;
  int side;
};

auto GapPlanner::corridor_line(const std::vector<XYZ> & obstacles, bool eye_level) const
-> std::optional<CorridorLine>
{
  using Walls = std::array<std::optional<double>, 2>;
  std::array<Walls, CENTER_SLICE_COUNT> slices{};
  for (const auto & [x, y, z] : obstacles) {
    if (x < CENTER_FIRST_X_M || (!eye_level &&
      (z <= GROUND_TOLERANCE_M || z > settings_.body_height + VERTICAL_PADDING_M)))
    {
      continue;
    }
    const auto index = static_cast<std::size_t>((x - CENTER_FIRST_X_M) / CENTER_SLICE_M);
    if (index < slices.size() && std::abs(y) > half_width_) {
      auto & current = slices[index][y < 0.];
      if (!current || std::abs(y) < std::abs(*current)) {
        current = y;
      }
    }
  }

  struct Sample {double x, y; double width;};
  const auto longest_run = [&](int side) {
      std::vector<Sample> longest, current;
      double previous_left = 0., previous_right = 0.;
      for (std::size_t i = 0; i < slices.size(); ++i) {
        const auto & [left, right] = slices[i];
        const auto primary = side < 0 ? right : left;
        const auto secondary = side == 0 ? right : primary;
        if (!primary || !secondary ||
          (side == 0 && *primary - *secondary < 2 * (half_width_ + settings_.tuning.side_mm * .001)))
        {
          current.clear();
          continue;
        }
        if (!current.empty() &&
          std::max(std::abs(*primary - previous_left), std::abs(*secondary - previous_right)) >
          2 * CENTER_SLICE_M)
        {
          current.clear();
        }
        current.push_back({CENTER_FIRST_X_M + (i + .5) * CENTER_SLICE_M,
          (*primary + *secondary) / 2, *primary - *secondary});
        if (current.size() > longest.size()) {
          longest = current;
        }
        previous_left = *primary;
        previous_right = *secondary;
      }
      return longest;
    };

  int side = 0;
  auto samples = longest_run(side);
  if (samples.size() < 3) {
    auto left = longest_run(1);
    auto right = longest_run(-1);
    if ((left.size() >= 3) == (right.size() >= 3)) {
      return std::nullopt;
    }
    side = left.size() >= 3 ? 1 : -1;
    samples = side == 1 ? std::move(left) : std::move(right);
  }

  double mean_x = 0., mean_y = 0.;
  for (const auto & sample : samples) {
    mean_x += sample.x;
    mean_y += sample.y;
  }
  mean_x /= samples.size();
  mean_y /= samples.size();
  double covariance = 0., variance = 0.;
  for (const auto & sample : samples) {
    covariance += (sample.x - mean_x) * (sample.y - mean_y);
    variance += (sample.x - mean_x) * (sample.x - mean_x);
  }
  const auto slope = covariance / variance;
  std::optional<double> width;
  if (side == 0) {
    std::vector<double> widths;
    for (const auto & sample : samples) {
      widths.push_back(sample.width);
    }
    std::ranges::sort(widths);
    const auto mid = widths.size() / 2;
    const auto median = widths.size() % 2 ? widths[mid] : (widths[mid - 1] + widths[mid]) / 2;
    width = median / std::hypot(1., slope);
  }
  return CorridorLine{samples.front().x, samples.back().x, mean_x, mean_y, slope, width, side};
}

std::optional<double> GapPlanner::lateral_at(double angle, double forward, double clear) const
{
  const auto curvature = std::tan(angle) / settings_.wheelbase;
  const auto offset = curvature * forward;
  if (std::abs(offset) >= 1.) {
    return std::nullopt;
  }
  const auto travel = curvature ? std::asin(offset) / curvature : forward;
  if (travel > clear) {
    return std::nullopt;
  }
  return forward * offset / (1 + std::sqrt(1 - offset * offset));
}

Plan GapPlanner::plan(
  const std::vector<XYZ> & obstacles, const Visibility & visible, double speed, double steering,
  std::optional<double> recent_width, std::optional<XY> camera_xy, const VerticalScan * scan) const
{
  Plan result;
  result.steering = steering;
  result.required = stopping_distance(speed);
  std::vector<XYZ> collision_points;
  for (const auto & point : obstacles) {
    if (point[0] <= LOOKAHEAD_M + .4) {
      collision_points.push_back(point);
    }
  }
  const bool eye_level = scan && scan->eye_origin.has_value();
  const std::array heights{eye_level ? (*scan->eye_origin)[2] : std::min(.05, settings_.body_height / 2),
    std::min(.15, settings_.body_height)};
  const auto probes = std::span(heights).first(eye_level ? 1 : 2);
  result.rejected.resize(arcs_.size());
  std::array<double, 41> distances{};
  using Gap = std::array<std::size_t, 2>;
  std::vector<Gap> gaps;
  for (std::size_t i = 0; i < arcs_.size(); ++i) {
    const auto distance = clearance(arcs_[i], collision_points, visible, probes, result.rejected[i]);
    distances[i] = distance;
    if (distance <= result.required) {
      continue;
    }
    result.rejected[i] = {};
    ++result.passed;
    if (!gaps.empty() && gaps.back()[1] + 1 == i) {
      gaps.back()[1] = i;
    } else {
      gaps.push_back({i, i});
    }
  }
  if (gaps.empty()) {
    result.state = "blocked";
    result.clearance = *std::ranges::max_element(distances);
    return result;
  }

  std::vector<XYZ> foreground;
  if (eye_level) {
    // Use the same nearest returns as visibility and the live scan. Reusing
    // the full-height voxels here would let a low wall bias the steering.
    const auto & origin = *scan->eye_origin;
    recent_width.reset();
    for (std::size_t i = 0; i < scan->mm.size(); ++i) {
      if (!scan->mm[i]) {continue;}
      const auto angle = (static_cast<double>(i) - 180.) * std::numbers::pi / 360.;
      const auto range = scan->mm[i] * .001;
      foreground.push_back({origin[0] + range * std::cos(angle),
        origin[1] + range * std::sin(angle), origin[2]});
    }
  } else {
    if (camera_xy) {foreground = foreground_boundaries(obstacles, *camera_xy);}
    result.boundary_foreground_rejected = camera_xy ? obstacles.size() - foreground.size() : 0;
  }
  const auto corridor = corridor_line(eye_level || camera_xy ? foreground : obstacles, eye_level);
  std::array<std::optional<double>, 41> center_errors;
  std::optional<XY> target;
  std::string mode;
  if (corridor) {
    result.corridor_width = corridor->width;
    const auto preferred = std::max(
      .95, corridor->first_x - CENTER_MAX_EXTRAPOLATION_M + CENTER_SLICE_M / 2);
    const auto far_x = std::min({corridor->last_x, preferred, 1.10});
    for (const auto x : {far_x, far_x - .15, far_x - .30}) {
      if (x < .55 || x < corridor->first_x - CENTER_MAX_EXTRAPOLATION_M) {
        continue;
      }
      auto y = corridor->mean_y + corridor->slope * (x - corridor->mean_x);
      mode = "both_walls";
      if (corridor->side) {
        mode = recent_width ? "recent_width" : "wall_margin";
        const auto normal_offset = recent_width ? *recent_width / 2 : half_width_ + settings_.tuning.wall_mm * .001;
        y -= corridor->side * normal_offset * std::hypot(1., corridor->slope);
      }
      for (const auto & [start, stop] : gaps) {
        for (auto i = start; i <= stop; ++i) {
          if (const auto lateral = lateral_at(angles_[i], x, distances[i])) {
            center_errors[i] = mode == "wall_margin" ?
              std::max(0., corridor->side * (*lateral - y)) : std::abs(*lateral - y);
            target = XY{x, y};
          }
        }
      }
      if (target) {
        break;
      }
    }
  }

  double best_score = -INF;
  std::size_t chosen = 0;
  for (const auto & [start, stop] : gaps) {
    result.gaps.push_back({angles_[start], angles_[stop]});
    for (auto i = start; i <= stop; ++i) {
      auto progress = distances[i];
      if (target) {
        if (!center_errors[i]) {
          continue;
        }
        if (mode != "wall_margin") {
          progress = std::min(progress, (*target)[0] + .10);
        }
        progress -= CENTER_WEIGHT * *center_errors[i];
      }
      const auto edge = std::min(i - start, stop - i);
      const auto score = progress + .025 * edge * 20. / (angles_.size() - 1) -
        .12 * std::abs(angles_[i] - steering) / settings_.steering_limit -
        .06 * std::abs(angles_[i]) / settings_.steering_limit;
      if (score > best_score) {
        best_score = score;
        chosen = i;
      }
    }
  }
  result.state = "tracking_gap";
  result.clearance = distances[chosen];
  result.steering = angles_[chosen];
  const auto speed_limit =
    settings_.speed_limit * (1 - .35 * std::abs(result.steering) / settings_.steering_limit);
  double low = 0., high = speed_limit;
  for (int iteration = 0; iteration < 10; ++iteration) {
    const auto candidate = (low + high) / 2;
    if (stopping_distance(candidate) <= result.clearance) {
      low = candidate;
    } else {
      high = candidate;
    }
  }
  result.speed = low;
  if (target) {
    result.center_mode = mode;
    if (mode == "wall_margin") {
      result.wall_margin_deficit = center_errors[chosen];
    } else {
      result.center_target = target;
      result.center_error = center_errors[chosen];
    }
  }
  return result;
}
}  // namespace atd_ftg
