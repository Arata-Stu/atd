#pragma once

#include <cstddef>
#include <limits>
#include <memory>
#include <string>

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace atd_localization::ndt
{
struct Match
{
  Eigen::Matrix4f pose = Eigen::Matrix4f::Constant(std::numeric_limits<float>::quiet_NaN());
  double solve_ms{};
  double upload_ms{};
  std::size_t upload_bytes{};
  bool converged{};
  bool convergence_available{};
  bool output_unwritten{};
  bool insufficient_support{};
  double download_ms{};
  std::size_t download_bytes{};
};

class Matcher
{
public:
  virtual ~Matcher() = default;
  virtual Match align(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & scan,
    const Eigen::Matrix4f & guess) = 0;
  virtual std::size_t map_upload_bytes() const {return 0;}
};

std::unique_ptr<Matcher> make_matcher(const std::string & name,
  const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & map, double resolution, int max_iterations,
  std::size_t max_scan_points, const std::string & cun_dt_library);
}  // namespace atd_localization::ndt
