#pragma once

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>

#include <pcl/conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace atd_localization::ndt
{
inline pcl::PointCloud<pcl::PointXYZ>::Ptr load_xyz_map(const std::string & path)
{
  pcl::PCLPointCloud2 stored;
  if (pcl::io::loadPCDFile(path, stored) < 0) {throw std::invalid_argument("PCD を読み込めません");}
  for (const auto * axis : {"x", "y", "z"}) {
    const auto is_coordinate = [axis](const auto & field) {
      return field.name == axis && field.datatype == pcl::PCLPointField::FLOAT32 && field.count == 1;
    };
    if (std::count_if(stored.fields.begin(), stored.fields.end(), is_coordinate) != 1) {
      throw std::invalid_argument("PCD 地図に float32 の XYZ フィールドが必要です");
    }
  }
  auto map = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  pcl::fromPCLPointCloud2(stored, *map);
  if (map->empty() ||
    std::any_of(map->begin(), map->end(), [](const auto & point) {return !point.getVector3fMap().allFinite();}))
  {
    throw std::invalid_argument("有限な XYZ を持つ PCD 地図が必要です");
  }
  return map;
}
}  // namespace atd_localization::ndt
