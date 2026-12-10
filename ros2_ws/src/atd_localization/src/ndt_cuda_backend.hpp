#pragma once

#include "ndt_backend.hpp"

namespace atd_localization::ndt
{
std::unique_ptr<Matcher> make_cuda_matcher(
  const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & map, double resolution,
  int max_iterations, std::size_t max_scan_points);
}  // namespace atd_localization::ndt
