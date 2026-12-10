#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <vector>

#include <Eigen/Eigenvalues>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "ndt_cuda_types.hpp"

namespace atd_localization::ndt::cuda_ndt
{
namespace detail
{
using VoxelKey = std::array<std::int32_t, 3>;
constexpr std::size_t min_voxel_points = 6;

struct VoxelMoments
{
  void add(const Eigen::Vector3d & point)
  {
    // Welford の逐次更新で、地図原点から離れたセルでも桁落ちを抑える。
    ++count;
    const auto weight = 1. / static_cast<double>(count);
    const Eigen::Vector3d delta = point - mean;
    mean += weight * delta;
    scatter.noalias() += (1. - weight) * (delta * delta.transpose());
  }

  std::size_t count{};
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
};
}  // namespace detail

inline std::vector<Voxel> build_target(
  const pcl::PointCloud<pcl::PointXYZ> & map, double resolution)
{
  const double inverse_resolution = 1. / resolution;
  const double stddev_floor = .01 * resolution;
  const double variance_floor = stddev_floor * stddev_floor;
  if (!(inverse_resolution > 0.) || !std::isfinite(inverse_resolution) ||
    !(variance_floor > 0.) || !std::isfinite(variance_floor))
  {
    throw std::invalid_argument("CUDA NDT の地図ボクセル幅が不正です");
  }

  std::map<detail::VoxelKey, detail::VoxelMoments> cells;
  for (const auto & point : map) {
    detail::VoxelKey key;
    if (!voxel_coordinate(point.x, inverse_resolution, key[0]) ||
      !voxel_coordinate(point.y, inverse_resolution, key[1]) ||
      !voxel_coordinate(point.z, inverse_resolution, key[2]))
    {
      throw std::invalid_argument("CUDA NDT の地図点が有限なボクセル座標の範囲外です");
    }
    cells[key].add(Eigen::Vector3d(point.x, point.y, point.z));
  }

  std::vector<Voxel> gaussian_voxels;
  gaussian_voxels.reserve(std::min(map.size() / detail::min_voxel_points, cells.size()));
  for (const auto & [key, moments] : cells) {
    if (moments.count < detail::min_voxel_points) {
      continue;
    }
    const Eigen::Matrix3d covariance = moments.scatter / static_cast<double>(moments.count - 1);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> spectrum(covariance);
    if (spectrum.info() != Eigen::Success || !(spectrum.eigenvalues()[2] > 0.)) {
      continue;
    }
    // 少数点・重複点のセルを除き、平面上の有効なセルは分散の下限で正則化する。
    const double smallest = std::max(variance_floor, .01 * spectrum.eigenvalues()[2]);
    const Eigen::Vector3d inverse = spectrum.eigenvalues().cwiseMax(smallest).cwiseInverse();
    if (!inverse.allFinite() || inverse.maxCoeff() > std::numeric_limits<float>::max() ||
      inverse.minCoeff() < std::numeric_limits<float>::min())
    {
      throw std::invalid_argument("CUDA NDT の地図ボクセル幅では逆共分散を float で表現できません");
    }
    const Eigen::Matrix3f precision =
      (spectrum.eigenvectors() * inverse.asDiagonal() * spectrum.eigenvectors().transpose()).cast<float>();
    const Eigen::Vector3f mean = moments.mean.cast<float>();
    gaussian_voxels.push_back({
      key[0], key[1], key[2], 1, {mean.x(), mean.y(), mean.z()},
      {precision(0, 0), precision(0, 1), precision(0, 2),
        precision(1, 1), precision(1, 2), precision(2, 2)}});
  }

  if (gaussian_voxels.empty()) {
    throw std::invalid_argument("CUDA NDT の地図に6点以上で広がりを持つボクセルがありません");
  }
  constexpr std::size_t max_table_size = std::size_t{1} << 31;
  if (gaussian_voxels.size() > max_table_size / 2) {
    throw std::invalid_argument("CUDA NDT の地図のボクセル数が多すぎます");
  }
  std::size_t capacity = 2;
  while (capacity < gaussian_voxels.size() * 2) {
    capacity *= 2;
  }
  std::vector<Voxel> table(capacity);
  const auto mask = static_cast<std::uint32_t>(capacity - 1);
  for (const auto & voxel : gaussian_voxels) {
    auto slot = hash_voxel(voxel.x, voxel.y, voxel.z) & mask;
    while (table[slot].occupied) {
      slot = (slot + 1) & mask;
    }
    table[slot] = voxel;
  }
  return table;
}
}  // namespace atd_localization::ndt::cuda_ndt
