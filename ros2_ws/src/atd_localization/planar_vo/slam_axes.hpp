#pragma once

#include <Eigen/Geometry>
#include "cuvslam/cuvslam2.h"

namespace atd_vo
{
// ATD の create_map_offline.py + OpenCV 互換設定で作った .mdb は
// 旧 cuVSLAM の rig 軸（右・上・後）。TUM と VO は ROS（前・左・上）。
// GroundConstraint の OpenCV（右・下・前）とは Y/Z の向きが逆になる。
inline Eigen::Isometry3d slam_from_base()
{
  Eigen::Isometry3d c = Eigen::Isometry3d::Identity();
  c.linear() << 0., -1., 0., 0., 0., 1., -1., 0., 0.;
  return c;
}

inline cuvslam::Vector3f slam_vector(const cuvslam::Vector3f & v)
{
  return {-v[1], v[2], -v[0]};
}

// 相対姿勢は C T C^-1、各特徴点は C p。画素・画像コンテキストは変えない。
inline void slam_state(cuvslam::Odometry::State & state)
{
  auto & p = state.delta;
  const auto q = p.rotation;
  p.translation = slam_vector(p.translation);
  p.rotation = {-q[1], q[2], -q[0], q[3]};
  for (auto & landmark : state.landmarks) {
    landmark.coords = slam_vector(landmark.coords);
  }
  if (state.gravity) {state.gravity = slam_vector(*state.gravity);}
}

inline cuvslam::Pose slam_to_base(const cuvslam::Pose & pose)
{
  const auto & t = pose.translation;
  const auto & q = pose.rotation;
  cuvslam::Pose result;
  result.translation = {-t[2], -t[0], t[1]};
  result.rotation = {-q[2], -q[0], q[1], q[3]};
  return result;
}
}  // namespace atd_vo
