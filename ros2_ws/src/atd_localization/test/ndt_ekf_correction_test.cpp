#include "../src/ndt_ekf_correction.hpp"

#include <stdexcept>

int main()
{
  using namespace atd_localization::ndt;
  Eigen::Matrix4f odom = Eigen::Matrix4f::Identity();
  odom(0, 3) = 3.f;
  Eigen::Isometry3f ndt = Eigen::Isometry3f::Identity();
  const float yaw = std::acos(-1.f) / 2.f;
  ndt.rotate(Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()) *
    Eigen::AngleAxisf(.1f, Eigen::Vector3f::UnitY()));
  ndt.translation() = Eigen::Vector3f(1.f, 2.f, .8f);
  const auto map_from_odom = planar_map_from_odom(ndt.matrix(), odom, .25f);
  const Eigen::Matrix4f fixed = map_from_odom * odom;
  if (!fixed.block<3, 1>(0, 3).isApprox(Eigen::Vector3f(1.f, 2.f, .25f)) ||
    std::abs(planar_yaw(fixed) - yaw) > 1e-6f || fixed(2, 0) != 0.f)
  {
    throw std::runtime_error("NDT の平面補正が XY・yaw または高さを正しく適用していません");
  }
  odom(0, 3) += .4f;
  const Eigen::Matrix4f propagated = map_from_odom * odom;
  if (!propagated.block<3, 1>(0, 3).isApprox(Eigen::Vector3f(1.f, 2.4f, .25f))) {
    throw std::runtime_error("補正後の odometry 増分が地図座標に正しく反映されません");
  }
}
