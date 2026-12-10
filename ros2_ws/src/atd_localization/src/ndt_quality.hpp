#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <pcl/features/normal_3d.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace atd_localization::ndt
{
inline constexpr double missing = std::numeric_limits<double>::quiet_NaN();

inline bool rigid_pose(const Eigen::Matrix4f & pose)
{
  if (!pose.allFinite() || !pose.row(3).isApprox(Eigen::RowVector4f(0, 0, 0, 1), 1e-5f)) {
    return false;
  }
  const Eigen::Matrix3f rotation = pose.block<3, 3>(0, 0);
  return std::abs(rotation.determinant() - 1.f) < 1e-3f &&
         (rotation.transpose() * rotation).isApprox(Eigen::Matrix3f::Identity(), 1e-3f);
}

struct Quality
{
  double inlier_fraction{};
  double rmse{missing};
  double geometry_ratio{missing};
};

// Backend-independent evaluation. Nearest-point distance measures the overlap;
// normals measure planar constraints without counting sampling-grid artifacts as structure.
class QualityMap
{
  using Cloud = pcl::PointCloud<pcl::PointXYZ>;

public:
  QualityMap(const Cloud::ConstPtr & map, double inlier_distance, bool assess_geometry)
  : max_distance_sq_(inlier_distance * inlier_distance)
  {
    index_.setInputCloud(map);
    if (assess_geometry) {
      pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> estimation;
      estimation.setInputCloud(map);
      estimation.setRadiusSearch(inlier_distance);
      estimation.compute(normals_);
    }
  }

  Quality score(const Cloud & scan, const Eigen::Matrix4f & pose) const
  {
    const size_t stride = std::max<size_t>(1, (scan.size() + 1023) / 1024);
    size_t sampled = 0, hits = 0, normal_hits = 0;
    double sum_sq = 0.;
    Eigen::Matrix3d information = Eigen::Matrix3d::Zero();
    const Eigen::Vector3f translation = pose.block<3, 1>(0, 3);
    pcl::Indices neighbors(1);
    std::vector<float> distances(1);
    for (size_t i = 0; i < scan.size(); i += stride) {
      ++sampled;
      const Eigen::Vector3f offset = pose.block<3, 3>(0, 0) * scan[i].getVector3fMap();
      const Eigen::Vector3f p = offset + translation;
      if (!p.allFinite() || index_.nearestKSearch(pcl::PointXYZ(p.x(), p.y(), p.z()), 1,
        neighbors, distances) != 1 || distances[0] > max_distance_sq_)
      {
        continue;
      }
      ++hits;
      sum_sq += distances[0];
      if (!normals_.empty()) {
        const auto & n = normals_[neighbors[0]];
        const double horizontal = std::hypot(n.normal_x, n.normal_y);
        // A nearly horizontal plane contributes no reliable XY/yaw constraint.
        if (std::isfinite(horizontal) && horizontal >= .25) {
          const Eigen::Vector3d j(n.normal_x, n.normal_y,
            -n.normal_x * offset.y() + n.normal_y * offset.x());
          information.noalias() += j * j.transpose();
          ++normal_hits;
        }
      }
    }
    Quality result;
    if (sampled) {result.inlier_fraction = static_cast<double>(hits) / sampled;}
    if (hits) {result.rmse = std::sqrt(sum_sq / hits);}
    if (normal_hits >= 20) {
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> spectrum(information, Eigen::EigenvaluesOnly);
      if (spectrum.info() == Eigen::Success && spectrum.eigenvalues()[2] > 0.) {
        result.geometry_ratio = std::max(0., spectrum.eigenvalues()[0]) / spectrum.eigenvalues()[2];
      }
    }
    return result;
  }

private:
  double max_distance_sq_;
  pcl::KdTreeFLANN<pcl::PointXYZ> index_;
  pcl::PointCloud<pcl::Normal> normals_;
};
}  // namespace atd_localization::ndt
