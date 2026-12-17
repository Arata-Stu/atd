#include <chrono>
#include <cmath>
#include <string_view>
#include <iostream>
#include <stdexcept>
#include <vector>
#include "../planar_vo/planar_solver.hpp"

using namespace atd_vo::pnp;
namespace
{
void require(bool ok, const char * why)
{
  if (!ok) {throw std::runtime_error(why);}
}

void near(double x, double y, double tol)
{
  if (!(std::abs(x - y) <= tol * (1 + std::abs(y)))) {
    std::cerr << x << " != " << y << " tolerance=" << tol << '\n';
    throw std::runtime_error("PnP numerical mismatch");
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  const Pose previous{1., 0., 0., 0.};
  const auto truth = update(previous, {-.063, -.14, .046});
  Scene scene{};
  scene.huber = .02;
  scene.min_depth = .01;
  std::vector<Observation> points;
  for (int cam = 0; cam < 2; ++cam) {
    const double offset = -.095 * cam;
    scene.cameras[cam] = {{{0., -1., 0., offset}, {0., 0., -1., .087}, {1., 0., 0., -.185}}};
    for (int i = 0; i < 270; ++i) {
      const float x = 1. + (i % 17) * .19, y = (i % 23 - 11) * .07, z = (i % 13 - 6) * .055;
      const double depth = truth.c * x - truth.s * y + truth.tx - .185;
      const double u = (-truth.s * x - truth.c * y - truth.ty + offset) / depth;
      points.push_back({x, y, z, float(u), float((.087 - z) / depth), 250.f, 7.f, 190.f, cam});
    }
  }
  points.push_back({-2.f, 1.f, 1.f, 0.f, 0.f, 100.f, 0.f, 100.f, 0});
  auto cpu = [&](Pose pose) {
      Normal n{};
      for (const auto & p : points) {n.add(contribution(p, scene, pose));}
      return n;
    };
  CudaNormal device;
  device.upload(points.data(), points.size());
  auto gpu = [&](Pose pose) {return device.evaluate(scene, pose);};
  Settings cfg{13, 30, .001, .6, 0., 0.};
  const auto probe = update(previous, {-.03, .01, .008});
  for (auto pose : {previous, probe, truth}) {
    auto host = cpu(pose);
    auto cuda = gpu(pose);
    near(host.values[10], 540., 0.);
    for (int i = 0; i < 11; ++i) {near(cuda.values[i], host.values[i], 1e-9);}
  }
  for (const double precision : {0., 10000.}) {
    cfg.yaw_precision = precision;
    cfg.delta_yaw = .063;
    auto objective = [&](Pose p) {return linearize(cpu(p), cfg, previous, p);};
    const auto center = objective(probe);
    for (int axis = 0; axis < 3; ++axis) {
      const Eigen::Vector3d h = Eigen::Vector3d::Unit(axis) * 1e-6;
      const double fd = (objective(update(probe, h)).cost - objective(update(probe, -h)).cost) / 2.e-6;
      near(center.g[axis], fd, 1.e-7);
    }
    auto ref = solve(cfg, previous, cpu);
    auto got = solve(cfg, previous, gpu);
    require(ref && got, "solve");
    near(got->pose.s, truth.s, 1.e-6);
    near(got->pose.tx, truth.tx, 1.e-6);
    near(got->pose.ty, truth.ty, 1.e-6);
    near(got->pose.s, ref->pose.s, 1.e-10);
    near(got->pose.tx, ref->pose.tx, 1.e-10);
    near(got->pose.ty, ref->pose.ty, 1.e-10);
    require(got->world_info.llt().info() == Eigen::Success, "world information");
  }
  cfg.delta_yaw = .068;
  const auto soft = solve(cfg, previous, gpu);
  require(soft && soft->pose.s < truth.s && soft->pose.s > std::sin(-.068), "soft yaw constraint");
  const auto before = update(previous, {-3.13, 0., 0.});
  const auto after = update(before, {-.068, 0., 0.});
  near(linearize({}, cfg, before, after).cost, 0., 1.e-12);
  require(!solve(cfg, previous, [](Pose) {return Normal{};}), "gyro-only update");
  if (argc == 2 && std::string_view(argv[1]) == "--benchmark") {
    // 同じ観測配列から始め、転送・起動・同期・LM を含む。初回確保は除外する。
    points.pop_back();
    cfg.max_iterations = 13;
    cfg.delta_yaw = .063;
    constexpr int repeats = 200;
    for (bool cuda : {false, true}) {
      double sum = 0.;
      const auto start = std::chrono::steady_clock::now();
      for (int i = 0; i < repeats; ++i) {
        if (cuda) {device.upload(points.data(), points.size());}
        const auto result = cuda ? solve(cfg, previous, gpu) : solve(cfg, previous, cpu);
        require(result.has_value(), "benchmark solve");
        sum += result->pose.tx;
      }
      const auto t = std::chrono::steady_clock::now() - start;
      const double us = std::chrono::duration<double, std::micro>(t).count() / repeats;
      near(sum / repeats, truth.tx, 1.e-6);
      std::cout << (cuda ? "CUDA" : "CPU") << " 540 observations, mean us/solve = " << us << '\n';
    }
  }
  std::cout << "CPU/CUDA stereo PnP, derivatives, wrapped yaw, soft prior and missing points OK\n";
}
