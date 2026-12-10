#include "../src/ndt_quality.hpp"

#include <stdexcept>

int main()
{
  using namespace atd_localization::ndt;
  using Cloud = pcl::PointCloud<pcl::PointXYZ>;
  const auto identity = Eigen::Matrix4f::Identity().eval();
  auto wall = std::make_shared<Cloud>();
  auto corner = std::make_shared<Cloud>();
  auto floor = std::make_shared<Cloud>();
  for (int x = -20; x <= 20; ++x) {
    for (int z = 2; z <= 20; ++z) {
      wall->push_back(pcl::PointXYZ(x * .03f, 1.f, z * .03f));
      corner->push_back(pcl::PointXYZ(x * .03f, 1.f, z * .03f));
      corner->push_back(pcl::PointXYZ(1.f, x * .03f, z * .03f));
      floor->push_back(pcl::PointXYZ(x * .03f, z * .03f, .0002f * ((x + z) % 3)));
    }
  }
  const auto straight = QualityMap(wall, .13, true).score(*wall, identity);
  const QualityMap orthogonal(corner, .13, true);
  const auto turn = orthogonal.score(*corner, identity);
  const auto ground = QualityMap(floor, .13, true).score(*floor, identity);
  if (!(rigid_pose(identity) && straight.inlier_fraction == 1. && straight.rmse < 1e-5 &&
    straight.geometry_ratio < 1e-4 && turn.geometry_ratio > .005))
  {
    throw std::runtime_error("共通品質判定が長手方向を拘束できない壁と直交2面を区別できません");
  }
  if (ground.inlier_fraction != 1. || std::isfinite(ground.geometry_ratio)) {
    throw std::runtime_error("浅い凹凸のある床を平面内の幾何拘束に数えています");
  }
  Eigen::Matrix4f shifted = identity;
  shifted(2, 3) = 2.f;
  if (orthogonal.score(*corner, shifted).inlier_fraction != 0.) {
    throw std::runtime_error("大きく外れた点群は対応点として採用できません");
  }
}
