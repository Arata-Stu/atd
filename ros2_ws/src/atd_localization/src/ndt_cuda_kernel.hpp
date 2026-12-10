#pragma once

#include <cstddef>
#include <cstdint>

#include <cuda_runtime_api.h>

#include "ndt_cuda_types.hpp"

namespace atd_localization::ndt::cuda_ndt
{

struct Pose
{
  float rotation[9];  // Row-major
  float translation[3];
};

struct Evaluation
{
  float hessian[21];  // Lower triangle, row by row
  float gradient[6];  // Translation followed by rotation, both in map coordinates
  float cost;
  std::uint32_t matched;
};

inline constexpr unsigned int kEvaluationBlockSize = 128;
inline constexpr float kSquaredDistanceLimit = 16.f;

constexpr std::size_t evaluation_blocks(std::size_t count)
{
  return count / kEvaluationBlockSize + (count % kEvaluationBlockSize != 0);
}

// device_scan contains count 16-byte records whose first three floats are XYZ.
// device_blocks has room for evaluation_blocks(count) entries.
cudaError_t launch_evaluation(
  const void * device_scan, std::size_t count, const Voxel * device_map,
  std::uint32_t table_mask, double inverse_resolution, const Pose & pose,
  Evaluation * device_blocks, Evaluation * device_result, cudaStream_t stream);

}  // namespace atd_localization::ndt::cuda_ndt
