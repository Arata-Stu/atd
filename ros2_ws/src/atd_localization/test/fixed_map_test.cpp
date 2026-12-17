// Exercise cuVSLAM's real optimizer with a deliberately non-planar saved pose.
#include <cmath>
#include <iostream>
#include <stdexcept>
#include "math/pgo.h"

namespace {
using namespace cuvslam;
using namespace cuvslam::math;

void check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

void run(PGO& pgo, PGOInput& input, bool planar, bool freeze) {
  input.clear();
  check(input.fixed_pose_ids.empty(), "fixed IDs leaked from a previous subgraph");
  input.poses.resize(3, Isometry3T::Identity());
  input.use_planar_constraint = planar;
  input.planar_weight = 1000.f;
  input.plane_normal = {0.f, 1.f, 0.f, 0.f};

  // Index 0 is live. The saved frame at 1 and an ordinary boundary at 2
  // must behave differently under the planar constraint when freeze is on.
  input.poses[0].translation() = Eigen::Vector3f{1.2f, 0.02f, 0.f};
  input.poses[1].translation() = Eigen::Vector3f{2.f, -0.15f, 0.f};
  input.poses[1].rotate(Eigen::AngleAxisf(0.1f, Eigen::Vector3f::UnitZ()));
  input.poses[2].translation() = Eigen::Vector3f{0.f, 0.15f, 0.f};
  input.constrained_pose_ids = {1, 2};
  if (freeze) input.fixed_pose_ids.insert(1);
  const Isometry3T displacement(Eigen::Translation3f(1.f, -0.15f, 0.f));
  input.deltas.push_back({2, 0, displacement, Matrix6T::Identity()});
  input.deltas.push_back({0, 1, displacement, Matrix6T::Identity()});

  const auto initial = input.poses;
  check(pgo.run(input), "optimizer failed");
  for (const auto& pose : input.poses) check(pose.matrix().allFinite(), "non-finite pose");
  std::cout << "planar=" << planar << " freeze=" << freeze
            << " live_x=" << input.poses[0].translation().x()
            << " saved_y=" << input.poses[1].translation().y()
            << " boundary_y=" << input.poses[2].translation().y() << '\n';
  check(std::abs(input.poses[0].translation().x() - 1.f) < 0.03f, "active pose failed to move");
  if (freeze || !planar) {
    check(input.poses[1].matrix() == initial[1].matrix(), "saved pose changed");
  } else {
    check(std::abs(input.poses[1].translation().y()) < 0.001f, "normal planar update missing");
  }
  if (planar) {
    check(std::abs(input.poses[2].translation().y()) < 0.001f, "ordinary boundary was frozen");
  } else {
    check(input.poses[2].matrix() == initial[2].matrix(), "non-planar boundary changed");
  }
}
}  // namespace

int main() {
  cuvslam::math::PGO pgo;
  cuvslam::math::PGOInput input;
  for (bool planar : {true, false}) {
    run(pgo, input, planar, true);
    run(pgo, input, planar, false);
  }
  std::cout << "PASS 4/4\n";
}
