#pragma once

#include <cmath>

#include <Eigen/Geometry>

namespace atd_localization::ndt
{
inline float planar_yaw(const Eigen::Matrix4f & pose)
{
  return std::atan2(pose(1, 0), pose(0, 0));
}

inline Eigen::Matrix4f planar_map_from_odom(const Eigen::Matrix4f & map_from_base,
  const Eigen::Matrix4f & odom_from_base, float height_offset)
{
  const float angle = planar_yaw(map_from_base) - planar_yaw(odom_from_base);
  Eigen::Isometry3f correction = Eigen::Isometry3f::Identity();
  correction.rotate(Eigen::AngleAxisf(angle, Eigen::Vector3f::UnitZ()));
  correction.translation().head<2>() =
    map_from_base.block<2, 1>(0, 3) -
    correction.linear().topLeftCorner<2, 2>() * odom_from_base.block<2, 1>(0, 3);
  correction.translation().z() = height_offset;
  return correction.matrix();
}
}  // namespace atd_localization::ndt
