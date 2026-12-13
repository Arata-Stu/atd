#include "atd_ftg/planner.hpp"
#include "atd_ftg/preview.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

using namespace atd_ftg;

namespace
{
constexpr double INF = std::numeric_limits<double>::infinity();
constexpr auto ALWAYS_VISIBLE = [](double, double, double) {return true;};

void check(bool passed, const char * description)
{
  if (!passed) {
    std::cerr << description << '\n';
    std::exit(1);
  }
}

double radians(double degrees)
{
  return degrees * std::numbers::pi / 180.;
}

CameraModel model(double hfov)
{
  CameraModel camera{424, 240, 0., 0., 211.5, 119.5, {.18, 0., .12},
    optical_axes({-.5, .5, -.5, .5})};
  camera.fx = camera.fy = camera.width / (2 * std::tan(hfov / 2));
  return camera;
}

auto bytes(const std::vector<float> & image)
{
  return std::span(reinterpret_cast<const uint8_t *>(image.data()), image.size() * sizeof(float));
}

DepthView depth(const CameraModel & camera, const std::vector<float> & image)
{
  return DepthView(camera.width, camera.height, camera.width * 4, DepthEncoding::Float32Metres,
           std::endian::native == std::endian::big, bytes(image));
}

void depth_encoding_and_unknown()
{
  const std::array<uint8_t, 12> padded{1, 244, 0, 0, 42, 42, 9, 196, 3, 232, 42, 42};
  const DepthView mm(2, 2, 6, DepthEncoding::UInt16Millimetres, true, padded);
  check(mm.at(0, 0) == .5 && mm.at(1, 0) == 0. && mm.at(0, 1) == 2.5 && mm.at(1, 1) == 1.,
    "16UC1 must support big-endian rows with padding");
  const std::array<uint8_t, 4> big_float{0x3f, 0x80, 0, 0};
  check(DepthView(1, 1, 4, DepthEncoding::Float32Metres, true, big_float).at(0, 0) == 1.,
    "32FC1 must support big-endian bytes");
  try {
    (void)DepthView(2, 2, 6, DepthEncoding::Float32Metres, true, padded);
    check(false, "invalid step must be rejected");
  } catch (const std::invalid_argument &) {
  }
  auto camera = model(radians(75));
  const std::vector<float> image(camera.width * camera.height, INF);
  const auto input = depth(camera, image);
  const DepthProjection simulated(camera, BODY_HEIGHT_M, true);
  const DepthProjection real(camera, BODY_HEIGHT_M, false);
  check(simulated.visible(input, 1., 0., .08) && !real.visible(input, 1., 0., .08),
    "infinite depth is free only if the source reports known far clipping");
  const GapPlanner planner({});
  check(planner.plan({}, [&](double x, double y, double z) {
      return real.visible(input, x, y, z);
    }, 0., 0.).speed == 0.,
    "unknown image must not command movement");
  check(camera.axes == Axes{{{0., -1., 0.}, {0., 0., -1.}, {1., 0., 0.}}},
    "ROS optical TF must use right/down/forward convention");
}

void diagnostics()
{
  const auto camera = model(radians(75));
  const DepthProjection projection(camera, BODY_HEIGHT_M, false);
  std::vector<float> image(camera.width * camera.height, 0.f);
  const auto input = depth(camera, image);
  const auto inspect = [&](double x, double y, double z) {
      return projection.visible(input, x, y, z);
    };
  check(inspect(1., 0., .1).limit == Limit::missing, "invalid depth");
  check(inspect(1., 5., .1).limit == Limit::outside, "outside the field of view");
  const GapPlanner planner({});
  const auto blocked = planner.plan({}, inspect, 0., 0.);
  check(blocked.state == "blocked" && blocked.passed == 0 && blocked.required == .04,
    "no viable candidates");
  check(blocked.rejected[10].limit == Limit::missing && blocked.rejected[10].point[0] > .4,
    "missing depth includes the tested point");
  check(blocked.rejected.front().limit == Limit::outside ||
    blocked.rejected.back().limit == Limit::outside, "extreme steering may leave the image first");
  std::fill(image.begin(), image.end(), .25f);
  check(inspect(1., 0., .1).limit == Limit::occluded, "finite foreground depth");
  const auto collision = planner.plan({{.15, 0., .05}}, ALWAYS_VISIBLE, 0., 0.);
  check(collision.rejected[10].limit == Limit::obstacle &&
    collision.rejected[10].point[0] == .15, "first collision");
  const auto valid = planner.plan({}, ALWAYS_VISIBLE, 0., 0.);
  check(valid.passed == 21 && diagnostics_json(valid).find("\"rejected\":[]") != std::string::npos,
    "no false rejection at horizon");
  const auto preview = preview_json("base_link", 1, planner, blocked, {}, 0.);
  const auto snapshot = depth_json(input, camera, 1, .036, .17);
  const auto full = preview_json("base_link", 1, planner, blocked, {}, 0., snapshot);
  check(preview.find("\"depth\":") == std::string::npos && full.size() <= 65536 &&
    snapshot.find("\"width\":106,\"height\":60,\"step\":4") != std::string::npos &&
    snapshot.find("\"mm\":\"00fa00fa") != std::string::npos, "bounded depth in mm only on opt-in");
  check(preview.find("\"missing\"") != std::string::npos && preview.size() < 8192,
    "preview contains bounded reasons");
}

void masked_depth()
{
  auto camera = model(radians(87));
  camera.cx = 212.;
  camera.cy = 120.;
  const DepthProjection projection(camera, BODY_HEIGHT_M, false);
  std::vector<float> image(camera.width * camera.height, 2.f);
  const auto input = depth(camera, image);
  const auto centre = 120 * camera.width + 212;
  DepthFilter filter;
  const auto probe = [&]() {return projection.visible(input, 1., 0., .12, &filter);};
  image[centre] = 0.f;
  check(!projection.visible(input, 1., 0., .12) && probe() && filter.missing == 1 &&
    filter.recovered == 1 && filter.valid3 == 8 && filter.valid5 == 24,
    "only opt-in may recover an isolated hole");
  image[centre+1] = 0.f;
  check(probe().limit == Limit::missing, "a contiguous hole remains unknown");
  image[centre+1] = 1.8f;
  check(probe().limit == Limit::missing, "inconsistent opposing depths");
  image[centre+1] = 2.f;
  image[centre+2] = 4.f;
  check(probe().limit == Limit::missing, "background at box edge cannot fill a hole");
  image[centre+2] = .5f;
  check(probe().limit == Limit::occluded && filter.foreground == 1, "single near pixel veto");
  image[centre+2] = 2.f;
  image[centre] = .5f;
  check(!probe() && filter.missing == 5, "measured foreground is never smoothed away");
  image[centre] = NAN;
  check(probe(), "isolated NaN");
  image[centre-212] = 0.f;
  check(!projection.visible(input, 1., .82 * camera.cx / camera.fx, .12, &filter),
    "truncated kernel at the image boundary");
  std::fill(image.begin(), image.end(), 0.f);
  check(!probe() && !projection.estimate_floor(input), "broad dropout must stay unknown");
  auto plan = GapPlanner({}).plan({}, [&](double x, double y, double z) {
      return projection.visible(input, x, y, z, &filter);
    }, 0., 0.);
  plan.depth_filter = filter;
  check(plan.speed == 0. && diagnostics_json(plan).find("\"recovered\":2") != std::string::npos,
    "missing depth stops and exports actual probe counts");
}

void fitted_floor()
{
  const auto camera = model(radians(87));
  const DepthProjection projection(camera, BODY_HEIGHT_M, false);
  std::vector<float> pixels(camera.width * camera.height);
  const auto input = depth(camera, pixels);
  const auto generate = [&](double height, double a, double b) {
      for (uint32_t v = 0; v < camera.height; ++v) {
        for (uint32_t u = 0; u < camera.width; ++u) {
          const auto den = (v-camera.cy)/camera.fy + a + b*(camera.cx-u)/camera.fx;
          pixels[v*camera.width+u] = den > 0. ? (camera.origin[2]-height)/den : 0.;
        }
      }
    };
  generate(.015, 0., 0.);
  DepthFilter filter;
  filter.floor = projection.estimate_floor(input);
  check(filter.floor && std::abs(filter.floor->height_delta + .015) < .0001 &&
    filter.floor->support > .99, "floor height and support");
  const auto raw = projection.obstacles(input);
  const auto clean = projection.obstacles(input, &filter);
  const auto in_lane = [](const XYZ & p) {return std::abs(p[1]) < .15 && p[0] < 1.5;};
  check(std::ranges::any_of(raw, in_lane) && !std::ranges::any_of(clean, in_lane) &&
    filter.floor_removed > 0, "remove supported floor in the lane");
  pixels[121*camera.width+211] = .20f;
  const auto thin = projection.obstacles(input, &filter);
  check(std::ranges::any_of(thin, in_lane) &&
    GapPlanner({}).plan(thin, ALWAYS_VISIBLE, 0., 0.).speed == 0.,
    "an odd-row odd-column obstacle remains in the collision test");
  generate(-.008, .012, -.006);
  for (uint32_t v = 0; v < camera.height; ++v) {
    for (uint32_t u = 0; u < camera.width; ++u) {
      if (u % 13 == 0) {pixels[v*camera.width+u] = 0.f;}
      else if (v > 80 && u > 178 && u < 246) {pixels[v*camera.width+u] = .67f;}
    }
  }
  filter.floor = projection.estimate_floor(input);
  check(filter.floor && std::abs(filter.floor->forward-.012) < .001 &&
    std::abs(filter.floor->left+.006) < .001 && std::abs(filter.floor->camera_height-.128) < .001,
    "RANSAC recovers tilted floor despite a box and holes");
  check(std::ranges::any_of(projection.obstacles(input, &filter), in_lane), "retain box");
  generate(-.015, 0., 0.);
  filter.floor = projection.estimate_floor(input);
  pixels[199 * camera.width + 211] = .32f;
  check(filter.floor && std::ranges::any_of(projection.obstacles(input, &filter), in_lane) &&
    filter.floor_added > 0, "low point above a negatively shifted floor remains an obstacle");
  generate(.045, 0., 0.);
  check(!projection.estimate_floor(input), "reject high platform");
  generate(.005, .08, 0.);
  check(!projection.estimate_floor(input), "reject excessive slope");
  std::fill(pixels.begin(), pixels.end(), .5f);
  check(!projection.estimate_floor(input), "wall is not a floor");
}

void forward_depth_centres()
{
  const auto camera = model(radians(75));
  const DepthProjection projection(camera, BODY_HEIGHT_M, true);
  const GapPlanner planner({});
  for (const auto offset : {-.3, 0., .3}) {
    std::vector<float> image;
    image.reserve(camera.width * camera.height);
    for (uint32_t v = 0; v < camera.height; ++v) {
      const auto vertical = (camera.cy - v) / camera.fy;
      const auto floor = vertical < 0. ? -.12 / vertical : INF;
      for (uint32_t u = 0; u < camera.width; ++u) {
        const auto lateral = (camera.cx - u) / camera.fx;
        const auto wall = lateral ? (std::copysign(.7, lateral) - offset) / lateral : INF;
        const auto height = .12 + wall * vertical;
        image.push_back(static_cast<float>(
            std::isfinite(wall) && 0. <= height && height <= .10 ? std::min(wall, floor) : floor));
      }
    }
    const auto input = depth(camera, image);
    const auto result = planner.plan(projection.obstacles(input), [&](double x, double y, double z) {
        return projection.visible(input, x, y, z);
      }, .3, 0., std::nullopt, XY{.18, 0.});
    check(result.speed > 0. && result.center_target &&
      std::abs((*result.center_target)[1] + offset) < .04 &&
      result.center_error && *result.center_error < .04 &&
      (offset ? result.steering * offset < 0. : result.steering == 0.),
      "valid two-wall image must steer toward centre with forward-only depth");
  }
}

void filter_comparison()
{
  const CameraModel c{640, 480, 350., 350., 319.5, 239.5, {.19, 0., .123},
    optical_axes({-.5, .5, -.5, .5})};
  const DepthProjection projection(c, BODY_HEIGHT_M, false);
  const GapPlanner planner({});
  std::vector<uint16_t> frame(c.width * c.height);
  const DepthView input(c.width, c.height, c.width * 2, DepthEncoding::UInt16Millimetres,
    std::endian::native == std::endian::big,
    {reinterpret_cast<const uint8_t *>(frame.data()), frame.size() * 2});
  const auto plan = [&](DepthFilter * f) {
      if (f) {f->floor = projection.estimate_floor(input);}
      const auto points = projection.obstacles(input, f);
      return planner.plan(points, [&](double x, double y, double z) {
          return projection.visible(input, x, y, z, f);
        }, .3, 0.);
    };
  for (int scene = 0; scene < 4; ++scene) {
    for (uint32_t v = 0; v < c.height; ++v) {
      for (uint32_t u = 0; u < c.width; ++u) {
        // Floor at +15 mm, then a box, an odd-column pole or a broad dropout.
        double d = v > c.cy ? std::min(2.5, .108 * c.fy / (v - c.cy)) : 2.5;
        if (scene == 1 && u > 180 && u < 460 && v > 110) {d = std::min(d, .33);}
        if (scene == 2 && u == 319 && v > 110) {d = std::min(d, .33);}
        if (scene == 3 && v > 180 && v < 390) {d = 0.;}
        frame[v * c.width + u] = std::lround(d * 1000);
      }
    }
    DepthFilter filter;
    auto result = plan(&filter);
    if (scene == 0) {
      check(plan(nullptr).passed == 0 && result.passed > 0, "floor-only scene recovers progress");
      result.depth_filter = filter;
      const auto payload = preview_json("base_link", 1, planner, result, {}, .3,
        depth_json(input, c, 1, .036, .17));
      check(payload.size() < 65536 && payload.find("\"height_m\":") != std::string::npos,
        "full-size depth preview and filter diagnostics must fit bridge packet");
    } else {
      check(result.passed == 0 && result.speed == 0., "no route through box, pole or unknown band");
    }
  }
}

void corridor_fallback()
{
  const GapPlanner planner({});
  for (const auto side : {-1, 1}) {
    std::vector<XYZ> near, both;
    for (int step = 24; step < 70; ++step) {
      near.push_back({step * .025, side * .28, .075});
      both.push_back({step * .025, -side * 1.12, .075});
    }
    both.insert(both.end(), near.begin(), near.end());
    const auto observed = planner.plan(both, ALWAYS_VISIBLE, .2, 0.);
    check(observed.corridor_width && std::abs(*observed.corridor_width - 1.4) < .01,
      "two walls must give measured corridor width");
    RecentCorridorWidth width;
    width.observe(10, *observed.corridor_width);
    const auto estimate = planner.plan(near, ALWAYS_VISIBLE, .2, 0., width.get(100));
    check(estimate.steering * side < 0. && estimate.center_mode == "recent_width" &&
      estimate.center_target && std::abs((*estimate.center_target)[1] + side * .42) < .03,
      "one wall must reuse recent measured width");
    const auto expired = width.get(11 + CORRIDOR_WIDTH_HOLD_NS);
    check(!expired, "width expires");
    const auto margin = planner.plan(near, ALWAYS_VISIBLE, .2, 0., expired);
    check(margin.steering * side < 0. && margin.center_mode == "wall_margin" && !margin.center_target,
      "expired width must retain only the one-wall margin");
  }

  std::vector<XYZ> walls;
  for (int step = 24; step < 70; ++step) {
    walls.push_back({step * .025, .4, .075});
    walls.push_back({step * .025, -1., .075});
  }
  const auto nearer = planner.plan(
    walls, [](double x, double, double) {return x < .98;}, .2, 0.);
  check(nearer.center_mode == "both_walls" && nearer.center_target && (*nearer.center_target)[0] < .95,
    "unreachable centre must be moved nearer");
  const auto gap = planner.plan(walls, [](double x, double, double) {return x < .72;}, .2, 0.);
  check(gap.speed > 0. && gap.center_mode == "gap_only",
    "when all centre targets are unreachable the old gap remains available");
}

void foreground_and_clearance()
{
  const GapPlanner planner({});
  std::vector<XYZ> obstacles;
  for (int step = 42; step < 67; ++step) {
    const auto x = step * .025;
    obstacles.push_back({x, .48, .075});
    obstacles.push_back({.63, .48 * (.63 - .18) / (x - .18), .075});
    obstacles.push_back({x, -.62, .075});
  }
  check(planner.plan(obstacles, ALWAYS_VISIBLE, .2, 0.).corridor_width.has_value(),
    "unfiltered points can have a false paired wall");
  const auto filtered = planner.plan(obstacles, ALWAYS_VISIBLE, .2, 0., std::nullopt, XY{.18, 0.});
  check(filtered.speed > 0. && filtered.boundary_foreground_rejected &&
    *filtered.boundary_foreground_rejected >= 25 && !filtered.corridor_width,
    "wall behind the near wall must not influence the corridor estimate");

  const auto camera = model(radians(87));
  const DepthProjection projection(camera, BODY_HEIGHT_M, true);
  for (const auto height : {0., .045, .30}) {
    std::vector<float> image(camera.width * camera.height, INF);
    const auto slab_distance = height == .045 ? .17 : .5;
    unsigned rows = 0;
    for (uint32_t v = 0; v < camera.height; ++v) {
      const auto z = camera.origin[2] + slab_distance * (camera.cy - v) / camera.fy;
      if (z >= height && z < height + (height == 0. ? .008 : .028)) {
        ++rows;
        std::fill_n(image.begin() + v * camera.width, camera.width, static_cast<float>(slab_distance));
      }
    }
    check(rows > 0, "slab must reach camera");
    const auto input = depth(camera, image);
    const auto points = projection.obstacles(input);
    const auto result = planner.plan(points, [&](double x, double y, double z) {
        return projection.visible(input, x, y, z);
      }, 0., 0.);
    check(height == .045 ? result.speed == 0. && !points.empty() : result.speed >= .49,
      "floor and high crossbar must pass, low obstacle must stop");
  }

  std::vector<XYZ> partial_wall;
  for (int i = -18; i < 3; ++i) {
    partial_wall.push_back({.78, i * .025, .075});
  }
  const std::vector<float> image(camera.width * camera.height, INF);
  const auto input = depth(camera, image);
  const auto turn = planner.plan(partial_wall, [&](double x, double y, double z) {
      return projection.visible(input, x, y, z);
    }, .15, 0.);
  check(turn.steering > 0. && turn.speed > 0. && turn.state == "tracking_gap",
    "vehicle must turn away from an obstructed side");
}
}  // namespace

int main()
{
  depth_encoding_and_unknown();
  diagnostics();
  masked_depth();
  fitted_floor();
  forward_depth_centres();
  filter_comparison();
  corridor_fallback();
  foreground_and_clearance();
}
