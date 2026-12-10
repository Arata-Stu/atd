#include "../src/ndt_cuda_backend.hpp"
#include "../src/ndt_cuda_kernel.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

#include <Eigen/Geometry>
#include <cuda_runtime_api.h>

namespace
{
using Cloud = pcl::PointCloud<pcl::PointXYZ>;

void append(Cloud & cloud, const Eigen::Vector3f & point)
{
  cloud.push_back(pcl::PointXYZ(point.x(), point.y(), point.z()));
}
}  // namespace

int main()
{
  int device_count = 0;
  const auto status = cudaGetDeviceCount(&device_count);
  if (status == cudaErrorNoDevice || (status == cudaSuccess && device_count == 0)) {
    std::cout << "CUDA デバイスがありません\n";
    return 77;
  }
  if (status != cudaSuccess) {
    throw std::runtime_error(std::string("CUDA デバイスの確認に失敗しました: ") + cudaGetErrorString(status));
  }

  constexpr double resolution = .5;
  const std::array<Eigen::Vector3f, 8> centers{{
    {1.25f, -.75f, .25f}, {1.75f, .25f, .75f}, {2.25f, 1.25f, .25f}, {2.75f, -.25f, 1.25f},
    {1.25f, .75f, -.25f}, {2.25f, -.75f, -.25f}, {.75f, -.25f, .75f}, {2.75f, .75f, .75f}}};
  Eigen::Isometry3f target_from_scan = Eigen::Isometry3f::Identity();
  target_from_scan.linear() =
    Eigen::AngleAxisf(.12f, Eigen::Vector3f(.5f, -.3f, .8f).normalized()).toRotationMatrix();
  target_from_scan.translation() = Eigen::Vector3f(.21f, -.12f, .09f);
  const Eigen::Isometry3f scan_from_target = target_from_scan.inverse();

  const auto map = std::make_shared<Cloud>();
  const auto scan = std::make_shared<Cloud>();
  for (std::size_t cell = 0; cell < centers.size(); ++cell) {
    for (int axis = 0; axis < 3; ++axis) {
      Eigen::Vector3f offset = Eigen::Vector3f::Zero();
      offset[axis] = .065f + .008f * static_cast<float>((cell + axis) % 4);
      for (const float sign : {-1.f, 1.f}) {
        append(*map, centers[cell] + sign * offset);
        for (int repeat = 1; repeat <= 4; ++repeat) {
          append(*scan, scan_from_target * (centers[cell] + sign * (.1f * repeat) * offset));
        }
      }
    }
  }

  Eigen::Isometry3f guess = target_from_scan;
  guess.translation() += Eigen::Vector3f(.035f, -.012f, .022f);
  guess.linear() = Eigen::AngleAxisf(.027f, Eigen::Vector3f(-.2f, .9f, .3f).normalized())
    .toRotationMatrix() * target_from_scan.linear();
  auto matcher = atd_localization::ndt::make_cuda_matcher(map, resolution, 30, scan->size());
  const auto match = matcher->align(scan, guess.matrix());
  if (!match.convergence_available || !match.converged || match.insufficient_support ||
    !match.pose.allFinite())
  {
    throw std::runtime_error("既知変換の点群で CUDA NDT が収束しません");
  }
  const Eigen::Isometry3f estimated(match.pose);
  const auto translation_error = (estimated.translation() - target_from_scan.translation()).norm();
  const auto rotation_error = Eigen::AngleAxisf(
    estimated.linear() * target_from_scan.linear().transpose()).angle();
  if (translation_error > .003f || rotation_error > .002f) {
    throw std::runtime_error("CUDA NDT が既知変換を復元できません");
  }
  constexpr auto evaluation_bytes = sizeof(atd_localization::ndt::cuda_ndt::Evaluation);
  if (matcher->map_upload_bytes() == 0 ||
    match.upload_bytes != scan->size() * sizeof(pcl::PointXYZ) ||
    match.download_bytes < 2 * evaluation_bytes || match.download_bytes % evaluation_bytes != 0 ||
    !std::isfinite(match.solve_ms) || !std::isfinite(match.upload_ms) || !std::isfinite(match.download_ms))
  {
    throw std::runtime_error("CUDA NDT の転送量または時間の記録が不正です");
  }

  guess.translation().x() += 10.f;
  const auto missed = matcher->align(scan, guess.matrix());
  if (!missed.convergence_available || missed.converged || !missed.insufficient_support ||
    missed.pose.allFinite())
  {
    throw std::runtime_error("対応なしの CUDA NDT が姿勢を返しました");
  }
}
