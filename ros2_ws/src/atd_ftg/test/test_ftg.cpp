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
  check(probe().missing.cause == Hole::adjacent, "a contiguous hole remains unknown");
  image[centre+1] = 1.8f;
  check(probe().missing.cause == Hole::inconsistent, "inconsistent opposing depths");
  image[centre+1] = 2.f;
  image[centre+2] = 4.f;
  check(probe().missing.cause == Hole::spread, "background at box edge cannot fill a hole");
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

void rejected_probes()
{
  const auto camera = model(radians(100));
  const DepthProjection projection(camera, BODY_HEIGHT_M, false);
  const GapPlanner planner({});
  std::vector<float> pixels(camera.width * camera.height, 2.f);
  const auto image = depth(camera, pixels);
  const auto inspect = [&](bool upper) {
      // Both scenes used to report exactly the same 21 missing candidates.
      for (uint32_t v = 0; v < camera.height; ++v) {
        const bool drop = upper ? v < camera.cy : v > camera.cy;
        std::fill_n(pixels.begin() + v * camera.width, camera.width, drop ? 0.f : 2.f);
      }
      DepthFilter f;
      auto plan = planner.plan({}, [&](double x, double y, double z) {
          return projection.visible(image, x, y, z, &f);
        }, 0., 0.);
      plan.depth_filter = f;
      check(plan.passed == 0 && plan.clearance == 0. && f.missing == 21 &&
        f.foreground == 0 && f.recovered == 0, "all arcs lost at the first visibility sample");
      const auto & m = plan.rejected[10].missing;
      check(m.cause == Hole::empty && m.upper == upper && m.valid5 == 0 && m.u < camera.width &&
        m.v < camera.height, "report exact dropped band and pixel");
      const auto summary = decision_summary(plan);
      check(summary.find(upper ? "下段 0 上段 21" : "下段 21 上段 0") != std::string::npos &&
        summary.find("5×5全欠測 21") != std::string::npos, "log distinguishes upper and lower dropout");
      const auto json = diagnostics_json(plan);
      check(json.find(upper ? "[10,\"empty\",1," : "[10,\"empty\",0,") != std::string::npos &&
        json.size() < 4096, "bounded probe data for web and stop snapshots");
    };
  inspect(true);
  inspect(false);
  // A probe past the stopping distance shortens clearance but does not reject the arc.
  auto plan = planner.plan({}, [](double x, double, double) {
      return x < .7 ? Sight(true) : Sight(Limit::missing, {Hole::empty});
    }, 0., 0.);
  plan.depth_filter.emplace();
  check(plan.passed == 21 && diagnostics_json(plan).find("\"missing_probes\":[]") != std::string::npos,
    "exclude probes on passing arcs from rejection details");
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

void vertical_scan()
{
  const CameraModel c{640, 480, 350., 350., 320., 240., {.19, 0., .123},
    optical_axes({-.5, .5, -.5, .5})};
  const DepthProjection projection(c, BODY_HEIGHT_M, false);
  std::vector<float> pixels(c.width * c.height, 2.5f);
  const auto input = depth(c, pixels);
  DepthFilter f;
  f.scan.emplace();
  const auto check_band = [&]() {return projection.visible(input, .54, 0., .123, &f);};
  const auto centre = 240 * c.width + 320;
  // At 350 mm range each 5 mm step is 5 pixels.
  for (int i = -2; i <= 2; ++i) {
    std::fill_n(pixels.begin() + centre + i*640 - 2, 5, 0.f);
  }
  DepthFilter legacy;
  check(!projection.visible(input, .54, 0., .123, &legacy) && check_band() &&
    f.scan->supported == 1 && f.scan->valid == 24, "bounded hole supported above and below");
  pixels[centre + 10*640 + 1] = .32f;
  check(check_band().limit == Limit::occluded, "a single foreground sample takes priority");
  pixels[centre + 10*640 + 1] = 2.5f;
  pixels[centre - 5*640] = 0.f;
  pixels[centre + 5*640] = 0.f;
  const auto gap = check_band();
  check(gap.limit == Limit::missing && gap.missing.cause == Hole::gap &&
    gap.missing.longest == 3 && gap.missing.min_valid == 6, "three adjacent levels remain unknown");
  pixels[centre] = 2.5f;
  pixels[centre - 15*640] = 0.f;
  pixels[centre + 15*640] = 0.f;
  check(check_band().missing.cause == Hole::coverage,
    "insufficient scattered samples reject even a valid centre");
  std::fill(pixels.begin(), pixels.end(), 2.5f);
  // Off the queried strip, but still within the vehicle height in the same bearing bin.
  pixels[centre + 31*640] = .32f;
  pixels[centre + 36*640] = .65f;
  (void)projection.obstacles(input, &f);
  check(f.scan->mm[180] >= 319 && f.scan->mm[180] <= 320 &&
    check_band().limit == Limit::occluded, "nearest obstacle overrides a clear vertical strip");
  std::fill(pixels.begin(), pixels.end(), 2.5f);
  (void)projection.obstacles(input, &f);
  check(!f.scan->mm[180] && check_band(), "no previous range survives into a new frame");
  std::fill(pixels.begin(), pixels.end(), 0.f);
  check(!check_band(), "missing returns do not imply free space");
  std::fill(pixels.begin(), pixels.end(), INF);
  check(!check_band(), "unknown infinity stays unknown on real hardware");
  check(projection.visible(input, .54, 1., .123, &f).limit == Limit::outside,
    "out-of-view samples cannot be recovered");
}

void eye_level_scan()
{
  const CameraModel c{640, 480, 350., 350., 320., 240., {.19, 0., .123},
    optical_axes({-.5, .5, -.5, .5})};
  const DepthProjection projection(c, BODY_HEIGHT_M, false);
  Settings settings;
  settings.vehicle_length = .43;
  const GapPlanner planner(settings);
  std::vector<float> pixels(c.width * c.height, 2.5f);
  const auto input = depth(c, pixels);
  const auto evaluate = [&](bool eye) {
      DepthFilter f;
      f.scan.emplace();
      f.floor = projection.estimate_floor(input);
      const auto obstacles = projection.obstacles(input, &f, eye);
      auto plan = planner.plan(obstacles, [&](double x, double y, double z) {
          if (eye) {check(z == c.origin[2], "probe follows optical centre");}
          return projection.visible(input, x, y, z, &f);
        }, 0., 0., std::nullopt, XY{c.origin[0], c.origin[1]}, &*f.scan);
      plan.depth_filter = f;
      return plan;
    };
  // The first lower probe sees no return, while eye level has valid depth.
  std::fill(pixels.begin() + 270 * c.width, pixels.end(), 0.f);
  const auto dual = evaluate(false);
  const auto eye = evaluate(true);
  check(dual.passed == 0 && eye.passed > 0 && eye.speed > 0.,
    "eye mode evaluates paths independently of lower dropout");
  check(diagnostics_json(eye).find("\"eye_m\":0.123") != std::string::npos &&
    diagnostics_json(dual).find("\"eye_m\"") == std::string::npos, "identify the scan band");
  // Same bearing, a measured low object and a more distant eye-level return.
  pixels[382*c.width+320] = .18f;
  pixels[240*c.width+320] = 1.f;
  const auto low = evaluate(true);
  check(low.depth_filter->scan->mm[180] == 1000 && low.speed == 0. &&
    low.rejected[10].limit == Limit::obstacle && low.rejected[10].point[2] < .10,
    "nearest scan excludes low object but full vehicle collision test keeps it");
  pixels[382*c.width+320] = 0.f;
  pixels[240*c.width+320] = .18f;
  check(evaluate(true).speed == 0., "measured obstacle at camera height stops the plan");
  std::fill(pixels.begin(), pixels.end(), 2.5f);
  std::fill(pixels.begin() + 210*c.width, pixels.begin() + 271*c.width, 0.f);
  const auto missing = evaluate(true);
  check(!missing.passed && missing.speed == 0. && missing.rejected[10].limit == Limit::missing &&
    missing.rejected[10].point[2] == c.origin[2] &&
    decision_summary(missing).find("欠測除外[目線") != std::string::npos,
    "do not use lower returns or old frames to fill a missing eye band");

  // Low roadside objects cannot supply a centre target to eye-level guidance.
  std::vector<XYZ> walls;
  for (int i = 20; i < 60; ++i) {
    walls.push_back({i*.025, .65, .05});
    walls.push_back({i*.025, -.65, .05});
  }
  VerticalScan scan;
  scan.eye_origin = XYZ{.19, 0., .139};
  check(planner.plan(walls, ALWAYS_VISIBLE, 0., 0.).corridor_width.has_value() &&
    !planner.plan(walls, ALWAYS_VISIBLE, 0., 0., std::nullopt, {}, &scan).corridor_width,
    "corridor ignores walls below eye height");
  for (int i = 30; i < 120; ++i) {
    const double angle = i * std::numbers::pi / 360.;
    scan.mm[180-i] = scan.mm[180+i] = std::lround(650. / std::sin(angle));
  }
  const auto guided = planner.plan({}, [](double, double, double z) {return z == .139;},
    0., 0., std::nullopt, {}, &scan);
  check(guided.corridor_width && std::abs(*guided.corridor_width - 1.3) < .01,
    "eye scan supplies corridor guidance at the current camera height");
}

void all_arcs_missing()
{
  const CameraModel c{640, 480, 300., 300., 319.5, 239.5, {.19, 0., .123},
    optical_axes({-.5, .5, -.5, .5})};
  const DepthProjection projection(c, BODY_HEIGHT_M, false);
  Settings settings;
  settings.vehicle_length = .43;  // keep all steering candidates in the synthetic camera FOV
  const GapPlanner planner(settings);
  std::vector<float> pixels(c.width*c.height, 2.5f);
  const auto image = depth(c, pixels);
  // Mask the first low, middle probe of each candidate. The synthetic holes
  // share the reported failure mode, not the recorded camera measurements.
  for (int i = -10; i <= 10; ++i) {
    const auto pose = planner.arc(i * planner.settings().steering_limit / 10).at(5);
    const auto front = planner.settings().vehicle_length - planner.settings().rear_axle_to_rear;
    const auto d = pose.x + pose.cos_yaw * front - c.origin[0];
    const int u = std::nearbyint(c.cx - (pose.y + pose.sin_yaw * front) * c.fx / d);
    const int v = std::nearbyint(c.cy + (c.origin[2] - .05) * c.fy / d);
    for (int j = -2; j <= 2; ++j) {
      std::fill_n(pixels.begin() + (v+j)*c.width + u-2, 5, 0.f);
    }
  }
  const auto evaluate = [&](DepthFilter & f) {
      const auto obstacles = projection.obstacles(image, &f);
      return planner.plan(obstacles, [&](double x, double y, double z) {
          return projection.visible(image, x, y, z, &f);
        }, 0., 0.);
    };
  DepthFilter baseline, filtered;
  filtered.scan.emplace();
  const auto before = evaluate(baseline);
  const auto after = evaluate(filtered);
  check(before.passed == 0 && baseline.missing == 21 && before.clearance == 0.,
    "synthetic dropout rejects all 21 arcs in point mode");
  check(after.passed > 0 && after.speed > 0. && filtered.scan->supported > 0,
    "short vertical gaps admit a path");
  // Remove the entire lower region without changing any other input.
  std::fill(pixels.begin() + 240*c.width, pixels.end(), 0.f);
  const auto lost = evaluate(filtered);
  check(lost.speed == 0. && lost.passed == 0 && filtered.scan->supported == 0,
    "a whole missing lower band cannot be borrowed from the previous frame");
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
    DepthFilter vertical;
    vertical.scan.emplace();
    auto scan_plan = plan(&vertical);
    scan_plan.depth_filter = vertical;
    const auto scan_preview = preview_json("base_link", 1, planner, scan_plan, {}, .3,
      depth_json(input, c, 1, .036, .17));
    check(scan_preview.size() < 65536 && scan_preview.find("\"scan_mm\":[") != std::string::npos &&
      diagnostics_json(scan_plan).find("\"vertical\":") != std::string::npos,
      "real planner scan fits the existing preview");
    if (scene == 0) {
      check(scan_plan.passed > 0, "vertical scan passes clear corrected floor");
      check(plan(nullptr).passed == 0 && result.passed > 0, "floor-only scene recovers progress");
      result.depth_filter = filter;
      const auto payload = preview_json("base_link", 1, planner, result, {}, .3,
        depth_json(input, c, 1, .036, .17));
      check(payload.size() < 65536 && payload.find("\"height_m\":") != std::string::npos,
        "full-size depth preview and filter diagnostics must fit bridge packet");
    } else {
      check(result.passed == 0 && result.speed == 0., "no route through box, pole or unknown band");
      check(scan_plan.passed == 0 && scan_plan.speed == 0., "vertical scan stops at box, pole or unknown band");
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

void floor_imu()
{
  constexpr int64_t t = 2'000'000'000;
  const Axes optical{{{0., -1., 0.}, {0., 0., -1.}, {1., 0., 0.}}};
  const auto samples = [&](XYZ accel, double rate) {
      FloorImuWindow window;
      for (int i = 0; i <= 200; ++i) {
        const auto stamp = t - 500'000'000 + i * 2'500'000;
        if (i % 2 == 0) {window.push(true, "accel", stamp, accel, true);}
        window.push(false, "gyro", stamp, {rate, 0., 0.}, true);
      }
      return window;
    };
  auto window = samples({.0981, -9.81, -.14715}, 0.);
  const auto g = window.measure(t, optical);
  check(std::string(g.state) == "ok" && g.accel_samples == 101 && g.gyro_samples == 201 &&
    std::abs(g.up[0] / g.up[2] + .015) < 1e-8 && std::abs(g.up[1] / g.up[2] + .01) < 1e-8,
    "specific force rotated to vehicle up and aligned with Depth");
  const auto camera = model(90.);
  const std::vector<float> pixels(camera.width * camera.height, 1.f);
  const auto image = depth(camera, pixels);
  check(depth_json(image, camera, t, .036, .17, g).find("\"floor_imu\":{\"state\":\"ok\"") !=
    std::string::npos && depth_json(image, camera, t, .036, .17).find("floor_imu") == std::string::npos,
    "IMU preview is opt-in");
  window.push(false, "gyro", t + 1, {1., 0., 0.}, true);
  check(std::string(window.measure(t, optical).state) == "ok", "future IMU cannot affect this Depth");
  check(std::string(window.measure(t + 1, optical).state) == "motion", "gyro motion rejected");
  check(std::string(window.measure(t + 50'000'000, optical).state) == "accel", "stale sample rejected");
  window.push(true, "different", t + 1, {0., -9.81, 0.}, true);
  check(std::string(window.measure(t + 1, optical).state) == "accel", "do not mix IMU frames");
  check(std::string(samples({0., 9.81, 0.}, 0.).measure(t, optical).state) == "orientation",
    "upside down gravity rejected");
  check(std::string(samples({0., -8., 0.}, 0.).measure(t, optical).state) == "motion",
    "abnormal gravity rejected");
  auto missing = samples({0., -9.81, 0.}, 0.);
  missing.push(false, "gyro", t+1, {}, false);
  check(std::string(missing.measure(t+1, optical).state) == "gyro", "unavailable gyro rejected");
}

void tuning()
{
  Settings settings;
  const GapPlanner original(settings);
  const std::vector<XYZ> walls{{.32, -.14, .1}, {.32, .14, .1}};
  const auto before = original.plan(walls, ALWAYS_VISIBLE, 0., 0.);
  check(before.speed == 0. && before.rejected[10].limit == Limit::obstacle,
    "default footprint blocks 280 mm opening");
  settings.tuning = {30, 55, 150, 41, 20};
  const GapPlanner trial(settings);
  const auto after = trial.plan(walls, ALWAYS_VISIBLE, 0., 0.);
  check(after.speed > 0. && after.passed && after.rejected.size() == 41 &&
    after.rejected[20].limit == Limit::none && trial.arc(0.).size() == 62,
    "denser paths with smaller side padding pass synthetic opening");
  const auto json = preview_json("base_link", 1, original, before, walls, 0., {}, &trial, &after);
  check(json.find("\"tuning\":[55,55,350,21,35]") != std::string::npos &&
    json.find("\"comparison\":{") != std::string::npos &&
    json.find("\"tuning\":[30,55,150,41,20]") != std::string::npos &&
    json.find("\"gap\":[") != std::string::npos && original.plan(walls, ALWAYS_VISIBLE, 0., 0.).speed == 0.,
    "comparison preserves original target and reports direct section");
  check(trial.plan({{.32, 0., .1}}, ALWAYS_VISIBLE, 0., 0.).speed == 0. &&
    trial.stopping_distance(.8) == original.stopping_distance(.8),
    "lateral tuning does not shorten stopping distance or remove central collision");
  settings.tuning.longitudinal_mm = 100;
  const GapPlanner longer(settings);
  check(longer.plan({{.53, 0., .1}}, ALWAYS_VISIBLE, 0., 0.).rejected[20].limit == Limit::obstacle &&
    trial.plan({{.53, 0., .1}}, ALWAYS_VISIBLE, 0., 0.).rejected[20].limit == Limit::none,
    "longitudinal padding changes forward collision separately");
  for (const Tuning bad : {Tuning{19}, Tuning{55, 34}, Tuning{55, 55, 601},
    Tuning{55, 55, 350, 22}, Tuning{55, 55, 350, 41, 0}})
  {
    bool rejected = false;
    try {Tuning::parse(bad.values());} catch (const std::invalid_argument &) {rejected = true;}
    check(rejected, "invalid tuning rejected");
  }
}
}  // namespace

int main()
{
  floor_imu();
  tuning();
  depth_encoding_and_unknown();
  diagnostics();
  masked_depth();
  rejected_probes();
  fitted_floor();
  forward_depth_centres();
  vertical_scan();
  eye_level_scan();
  all_arcs_missing();
  filter_comparison();
  corridor_fallback();
  foreground_and_clearance();
}
