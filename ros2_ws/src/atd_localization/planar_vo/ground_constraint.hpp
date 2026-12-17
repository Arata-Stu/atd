#pragma once

#include <optional>
#include "cuvslam/ground_constraint2.h"

namespace atd_vo
{
// GroundConstraint uses OpenCV axes (+X right, +Y down, +Z forward).
// Change both world and rig bases by the same proper rotation C:
// translation C t, rotation C R C^T, i.e. quaternion vector part C v.
// The origin stays at base_link. No camera lever arm is introduced.
inline cuvslam::Pose ground_axes(const cuvslam::Pose & pose)
{
  const auto & t = pose.translation;
  const auto & q = pose.rotation;
  cuvslam::Pose result;
  result.translation = {-t[1], -t[2], t[0]};
  result.rotation = {-q[1], -q[2], q[0], q[3]};
  return result;
}

inline cuvslam::Pose base_axes(const cuvslam::Pose & pose)
{
  const auto & t = pose.translation;
  const auto & q = pose.rotation;
  cuvslam::Pose result;
  result.translation = {t[2], -t[0], -t[1]};
  result.rotation = {q[2], -q[0], -q[1], q[3]};
  return result;
}

class GroundTrack
{
public:
  void reset() {integrator_.reset();}
  cuvslam::Pose update(const cuvslam::Pose & raw)
  {
    const auto pose = ground_axes(raw);
    if (integrator_) {
      integrator_->AddNextPose(pose);
    } else {
      integrator_.emplace(cuvslam::Pose{}, pose, pose);
    }
    return base_axes(integrator_->GetPoseOnGround());
  }

private:
  std::optional<cuvslam::GroundConstraint> integrator_;
};
}  // namespace atd_vo
