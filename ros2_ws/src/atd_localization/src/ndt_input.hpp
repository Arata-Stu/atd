#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <builtin_interfaces/msg/time.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace atd_localization::ndt
{
inline int64_t input_stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec < 0 || stamp.nanosec >= 1'000'000'000u) {return -1;}
  return static_cast<int64_t>(stamp.sec) * 1'000'000'000 + stamp.nanosec;
}

struct Projected
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
  size_t valid_pixels;
};

inline float read_depth_metres(const uint8_t * pixel, bool millimetres, bool big_endian)
{
  if (millimetres) {
    const uint16_t value = big_endian ?
      (static_cast<uint16_t>(pixel[0]) << 8) | pixel[1] :
      (static_cast<uint16_t>(pixel[1]) << 8) | pixel[0];
    return .001f * static_cast<float>(value);
  }
  uint32_t bits = 0;
  for (size_t i = 0; i != sizeof(bits); ++i) {
    bits = (bits << 8) | pixel[big_endian ? i : sizeof(bits) - i - 1];
  }
  static_assert(sizeof(float) == sizeof(bits) && std::numeric_limits<float>::is_iec559);
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

inline Projected project_depth(
  const sensor_msgs::msg::Image & depth, const sensor_msgs::msg::CameraInfo & info,
  const Eigen::Matrix4f & base_from_optical, double min_depth, double max_depth, double leaf,
  size_t max_points)
{
  using Cloud = pcl::PointCloud<pcl::PointXYZ>;
  const auto stamp = input_stamp_ns(depth.header.stamp);
  const auto info_stamp = input_stamp_ns(info.header.stamp);
  const bool millimetres = depth.encoding == "16UC1";
  const size_t bytes_per_pixel = millimetres ? 2u : 4u;
  if ((!millimetres && depth.encoding != "32FC1") || stamp <= 0 || info_stamp < 0 ||
    info_stamp > stamp || depth.header.frame_id.empty() || depth.header.frame_id != info.header.frame_id ||
    !depth.width || !depth.height || depth.width != info.width || depth.height != info.height ||
    depth.is_bigendian > 1 || depth.width > depth.step / bytes_per_pixel ||
    depth.height > depth.data.size() / depth.step || depth.data.size() != size_t(depth.height) * depth.step ||
    uint64_t(depth.width) * depth.height > std::numeric_limits<int32_t>::max())
  {
    throw std::invalid_argument("Depth の形式・サイズ・時刻または CameraInfo との対応が不正です");
  }
  const auto & p = info.p;
  if (!std::all_of(p.begin(), p.end(), [](double value) {return std::isfinite(value);}) ||
    p[0] <= 0. || p[5] <= 0. || p[1] != 0. || p[4] != 0. || p[8] != 0. || p[9] != 0. ||
    p[10] != 1. || p[11] != 0.)
  {
    throw std::invalid_argument("CameraInfo に有効な整列済み投影行列 P がありません");
  }
  const Eigen::Matrix3f rotation = base_from_optical.block<3, 3>(0, 0);
  const auto voxel = static_cast<float>(leaf);
  const auto inverse_voxel = 1.f / voxel;
  if (!base_from_optical.allFinite() || !base_from_optical.row(3).isApprox(Eigen::RowVector4f(0, 0, 0, 1)) ||
    !(rotation.transpose() * rotation).isApprox(Eigen::Matrix3f::Identity(), 1e-4f) || rotation.determinant() <= 0.f ||
    !std::isfinite(min_depth) || !std::isfinite(max_depth) || min_depth < 0. || max_depth <= min_depth ||
    voxel <= 0.f || !std::isfinite(voxel) || !std::isfinite(inverse_voxel) || !max_points)
  {
    throw std::invalid_argument("Depth の TF・距離範囲または点群の間引き設定が不正です");
  }

  const Eigen::Vector3f dx = rotation.col(0) / static_cast<float>(p[0]);
  const Eigen::Vector3f dy = rotation.col(1) / static_cast<float>(p[5]);
  const Eigen::Vector3f origin = base_from_optical.block<3, 1>(0, 3) -
    static_cast<float>(p[3]) * dx - static_cast<float>(p[7]) * dy;
  const auto cx = static_cast<float>(p[2]), cy = static_cast<float>(p[6]);
  if (!dx.allFinite() || !dy.allFinite() || dx.isZero(0.f) || dy.isZero(0.f) || !origin.allFinite() ||
    !std::isfinite(cx) || !std::isfinite(cy))
  {
    throw std::invalid_argument("CameraInfo の投影行列を点群の数値範囲で表せません");
  }
  Cloud::Ptr raw(new Cloud);
  raw->reserve(size_t(depth.width) * depth.height);
  const auto * data = depth.data.data();
  Eigen::Vector3f low = Eigen::Vector3f::Constant(std::numeric_limits<float>::infinity());
  Eigen::Vector3f high = -low;
  for (uint32_t row = 0; row < depth.height; ++row) {
    const auto * bytes = data + size_t(row) * depth.step;
    const Eigen::Vector3f row_direction = rotation.col(2) + (static_cast<float>(row) - cy) * dy;
    for (uint32_t col = 0; col < depth.width; ++col) {
      const auto z = read_depth_metres(bytes + size_t(col) * bytes_per_pixel, millimetres, depth.is_bigendian);
      if (!(z > 0.f && min_depth <= z && z <= max_depth)) {continue;}
      const Eigen::Vector3f xyz = origin + z * (row_direction + (static_cast<float>(col) - cx) * dx);
      if (!xyz.allFinite()) {continue;}
      low = low.cwiseMin(xyz);
      high = high.cwiseMax(xyz);
      raw->points.emplace_back(xyz.x(), xyz.y(), xyz.z());
    }
  }
  const auto valid = raw->size();
  if (!valid) {return {raw, 0};}
  raw->width = static_cast<uint32_t>(valid);
  raw->height = 1;
  // PCL VoxelGrid uses a signed integer linear index for the bounding grid.
  double cells = 1.;
  const auto max_index = static_cast<double>(std::numeric_limits<int32_t>::max());
  for (Eigen::Index axis = 0; axis < 3; ++axis) {
    const double first = std::floor(low[axis] * inverse_voxel);
    const double last = std::floor(high[axis] * inverse_voxel);
    if (first < -max_index || last > max_index || (cells *= last - first + 1.) > max_index) {
      throw std::invalid_argument("点群の範囲に対して間引きボクセルが小さすぎます");
    }
  }
  Cloud::Ptr scan(new Cloud);
  pcl::VoxelGrid<pcl::PointXYZ> filter;
  filter.setLeafSize(voxel, voxel, voxel);
  filter.setDownsampleAllData(false);
  filter.setInputCloud(raw);
  filter.filter(*scan);
  const size_t filtered = scan->size();
  if (filtered > max_points) {
    // VoxelGrid orders its output by voxel, so spread the cap across that order.
    for (size_t i = 0; i < max_points; ++i) {
      scan->points[i] = scan->points[static_cast<uint64_t>(i) * filtered / max_points];
    }
    scan->resize(max_points);
  }
  return {std::move(scan), valid};
}

struct OdomPose
{
  Eigen::Matrix4f odom_from_base;
  std::string frame;
};

class OdomIndex
{
public:
  bool add(const nav_msgs::msg::Odometry & message)
  {
    if (message.child_frame_id != "base_link") {return false;}
    const auto & position = message.pose.pose.position;
    const auto & rotation = message.pose.pose.orientation;
    return add(input_stamp_ns(message.header.stamp), message.header.frame_id,
      Eigen::Vector3d(position.x, position.y, position.z),
      Eigen::Quaterniond(rotation.w, rotation.x, rotation.y, rotation.z));
  }

  bool add(int64_t stamp, const std::string & frame, const Eigen::Vector3d & translation,
    Eigen::Quaterniond orientation)
  {
    if (ready_) {throw std::logic_error("OdomIndex は確定済みです");}
    const auto norm = orientation.norm();
    if (stamp <= 0 || frame.empty() || frame == "base_link" || !translation.cast<float>().allFinite() ||
      !std::isfinite(norm) || std::abs(norm - 1.) > .01)
    {
      return false;
    }
    orientation.normalize();
    samples_.push_back({stamp, frame, translation, orientation});
    return true;
  }

  void finish()
  {
    std::sort(samples_.begin(), samples_.end(), [](const auto & left, const auto & right) {
      return left.stamp < right.stamp;
    });
    const auto end = std::unique(samples_.begin(), samples_.end(), [](const auto & left, const auto & right) {
      if (left.stamp != right.stamp) {return false;}
      if (left.frame != right.frame || !left.translation.isApprox(right.translation, 1e-12) ||
        left.orientation.angularDistance(right.orientation) > 1e-12)
      {
        throw std::invalid_argument("同一時刻に異なるオドメトリ姿勢があります");
      }
      return true;
    });
    samples_.erase(end, samples_.end());
    ready_ = true;
  }

  std::optional<OdomPose> at(int64_t stamp_ns, int64_t max_gap_ns) const
  {
    if (!ready_) {throw std::logic_error("OdomIndex を確定してから検索してください");}
    if (stamp_ns <= 0 || max_gap_ns < 0) {return std::nullopt;}
    const auto next = std::lower_bound(samples_.begin(), samples_.end(), stamp_ns,
      [](const auto & sample, int64_t stamp) {return sample.stamp < stamp;});
    if (next == samples_.end()) {return std::nullopt;}
    if (next->stamp == stamp_ns) {
      return OdomPose{matrix(next->translation, next->orientation), next->frame};
    }
    if (next == samples_.begin()) {return std::nullopt;}
    const auto previous = next - 1;
    const auto span = next->stamp - previous->stamp;
    if (previous->frame != next->frame || span > max_gap_ns) {return std::nullopt;}
    const auto fraction = static_cast<double>(stamp_ns - previous->stamp) / span;
    const Eigen::Vector3d translation = (1. - fraction) * previous->translation + fraction * next->translation;
    return OdomPose{matrix(translation, previous->orientation.slerp(fraction, next->orientation)), previous->frame};
  }

private:
  struct Sample
  {
    int64_t stamp;
    std::string frame;
    Eigen::Vector3d translation;
    Eigen::Quaterniond orientation;
  };

  static Eigen::Matrix4f matrix(const Eigen::Vector3d & translation, const Eigen::Quaterniond & orientation)
  {
    Eigen::Matrix4f result = Eigen::Matrix4f::Identity();
    result.block<3, 3>(0, 0) = orientation.toRotationMatrix().cast<float>();
    result.block<3, 1>(0, 3) = translation.cast<float>();
    return result;
  }

  std::vector<Sample> samples_;
  bool ready_{};
};
}  // namespace atd_localization::ndt
