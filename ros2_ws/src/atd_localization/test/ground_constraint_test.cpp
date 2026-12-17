#include <cmath>
#include <iostream>
#include <optional>
#include <Eigen/Geometry>
#include "../planar_vo/ground_constraint.hpp"
#include "../planar_vo/slam_axes.hpp"
#include "slam/async_slam/tail.h"

namespace
{
cuvslam::Pose pose(const Eigen::Quaternionf & q, const Eigen::Vector3f & t)
{
  cuvslam::Pose p;
  p.rotation = {q.x(), q.y(), q.z(), q.w()};
  p.translation = {t.x(), t.y(), t.z()};
  return p;
}

bool agrees(const cuvslam::Pose & p, const Eigen::Quaternionf & q, const Eigen::Vector3f & t)
{
  const auto & v = p.translation;
  const auto & r = p.rotation;
  const Eigen::Quaternionf actual(r[3], r[0], r[1], r[2]);
  return (Eigen::Vector3f(v[0], v[1], v[2]) - t).norm() < 1e-5f &&
         actual.angularDistance(q) < 1e-5f;
}

using Threshold = cuvslam::Slam::CorrectionThreshold;
using Transform = cuvslam::Isometry3T;

bool check_tail(
  const char * label, const Transform & original, const Transform & proposed,
  bool should_apply, std::optional<Threshold> threshold = std::nullopt)
{
  cuvslam::slam::Tail tail;
  if (!tail.UpdateTimeByOdometry(1, original)) {
    std::cerr << label << ": could not seed the tail\n";
    return false;
  }
  // The return value is true even for a deferred correction. Check the stored pose.
  const bool ok = threshold ? tail.UpdatePoseBySLAM(1, proposed, threshold) :
    tail.UpdatePoseBySLAM(1, proposed);
  const auto tip = tail.GetTip();
  const auto & expected = should_apply ? proposed : original;
  if (!ok || !tip || tip->first != 1 ||
    !((tip->second.matrix() - expected.matrix()).norm() < 1e-5f))
  {
    std::cerr << label << ": unexpected tail pose at " << original.translation().x() << " m\n";
    return false;
  }
  return true;
}

bool check_correction_threshold()
{
  using V = Eigen::Vector3f;
  using A = Eigen::AngleAxisf;
  // Use binary fractions for an exact translation boundary at both map positions.
  const Threshold limit{.125f, .05f};
  for (const float x : {0.f, 100.f}) {
    Transform original = Transform::Identity();
    original.translation().x() = x;
    Transform proposed = original;
    proposed.translation().x() += .125f;
    if (!check_tail("legacy relative threshold", original, proposed, x == 0.f) ||
      !check_tail("translation at threshold", original, proposed, true, limit))
    {
      return false;
    }
    // SLAM uses Y up. A horizontal-only test would miss this displacement.
    proposed.translation() = original.translation() + V(.08f, .08f, .08f);
    if (!check_tail("3D translation", original, proposed, true, limit)) {return false;}
    proposed.translation() = original.translation() + V(.0625f, 0.f, 0.f);
    proposed.linear() = A(.03f, V::UnitY()).toRotationMatrix();
    if (!check_tail("both below threshold", original, proposed, false, limit)) {return false;}

    proposed = original;
    proposed.linear() = A(-.06f, V::UnitY()).toRotationMatrix();
    if (!check_tail("yaw only", original, proposed, true, limit)) {return false;}
    proposed.linear() = A(.06f, V::UnitX()).toRotationMatrix();
    if (!check_tail("tilt only", original, proposed, true, limit)) {return false;}
  }

  Transform a = Transform::Identity(), b = Transform::Identity();
  b.linear() << 0.f, 0.f, 1.f, 0.f, 1.f, 0.f, -1.f, 0.f, 0.f;
  if (!check_tail("rotation at threshold", a, b, true, Threshold{.125f, std::acos(0.f)})) {
    return false;
  }
  const float near_pi = std::acos(-1.f) - .01f;
  a.linear() = A(near_pi, V::UnitY()).toRotationMatrix();
  b.linear() = A(-near_pi, V::UnitY()).toRotationMatrix();
  if (!check_tail("shortest rotation across pi", a, b, false, limit)) {return false;}

  cuvslam::slam::Tail tail(10);
  Transform start = Transform::Identity(), next = start, correction = start;
  next.translation().x() = 1.f;
  correction.translation().x() = .001f;
  if (!tail.UpdateTimeByOdometry(10, start) || !tail.UpdateTimeByOdometry(20, next) ||
    tail.UpdatePoseBySLAM(9, correction, Threshold{0.f, 0.f}) ||
    !tail.UpdatePoseBySLAM(10, correction, Threshold{0.f, 0.f}))
  {
    std::cerr << "retention window changed\n";
    return false;
  }
  const auto tip = tail.GetTip();
  return tip && tip->first == 20 && std::abs(tip->second.translation().x() - 1.001f) < 1e-5f;
}
}  // namespace

int main()
{
  if (!check_correction_threshold()) {return 1;}
  using V = Eigen::Vector3f;
  using Q = Eigen::Quaternionf;
  using A = Eigen::AngleAxisf;
  const Q heading(A(1.5707963268f, V::UnitZ()));
  const Q pitch(A(.4f, V::UnitY()));
  const Q roll(A(-.3f, V::UnitX()));
  const V offset(1.f, 2.f, .7f);
  const auto both = pose(heading * pitch * roll, offset);
  if (!agrees(atd_vo::base_axes(atd_vo::ground_axes(both)), heading * pitch * roll, offset)) {
    std::cerr << "basis conversion failed\n";
    return 1;
  }
  // Physical axes of the saved map are right, up, back. The camera stays optical.
  const auto c = atd_vo::slam_from_base().linear().cast<float>().eval();
  const Q to_slam(c);
  cuvslam::Odometry::State state{};
  state.delta = both;
  state.landmarks.push_back({42, {1.f, 2.f, .7f}});
  state.gravity = cuvslam::Vector3f{0.f, 0.f, -9.81f};
  atd_vo::slam_state(state);
  if (!(c * offset).isApprox(V(-2.f, .7f, -1.f)) || std::abs(c.determinant() - 1.f) > 1e-6f ||
    !agrees(state.delta, to_slam * heading * pitch * roll * to_slam.inverse(), c * offset) ||
    !agrees(atd_vo::slam_to_base(state.delta), heading * pitch * roll, offset) ||
    state.landmarks.front().coords != cuvslam::Vector3f{-2.f, .7f, -1.f} ||
    state.gravity != cuvslam::Vector3f{0.f, -9.81f, 0.f})
  {
    std::cerr << "legacy SLAM basis mismatch\n";
    return 1;
  }
  atd_vo::GroundTrack track;
  track.update(cuvslam::Pose{});
  if (!agrees(track.update(pose(heading, offset)), heading, V(1.f, 2.f, 0.f))) {
    std::cerr << "Z or heading is wrong\n";
    return 1;
  }
  // Tilt first, then advance by one body metre. The output must still move
  // by one metre on level ground. Dropping world Z alone gives cos(pitch).
  track.update(pose(heading * pitch, offset));
  const V next = offset + heading * pitch * V::UnitX();
  if (!agrees(track.update(pose(heading * pitch, next)), heading, V(1.f, 3.f, 0.f))) {
    std::cerr << "relative motion was not integrated on ground\n";
    return 1;
  }
  track.reset();
  if (!agrees(track.update(pose(roll, offset)), Q::Identity(), V(1.f, 2.f, 0.f))) {
    std::cerr << "pose crossed a lost segment or roll was kept\n";
    return 1;
  }
  return 0;
}
