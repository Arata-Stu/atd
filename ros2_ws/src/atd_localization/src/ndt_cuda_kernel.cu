#include "ndt_cuda_kernel.hpp"

#include <limits>

#include <cuda_runtime.h>

namespace atd_localization::ndt::cuda_ndt
{
namespace
{

constexpr unsigned int kWarpSize = 32;
constexpr unsigned int kWarpsPerBlock = kEvaluationBlockSize / kWarpSize;
constexpr unsigned int kHessianTerms = 21;
constexpr unsigned int kGradientTerms = 6;
constexpr unsigned int kFloatTerms = kHessianTerms + kGradientTerms + 1;
static_assert(kEvaluationBlockSize % kWarpSize == 0 && kFloatTerms + 1 <= kWarpSize);

__device__ float dot(const float3 & a, const float3 & b)
{
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

__device__ float3 multiply_precision(const float * precision, const float3 & v)
{
  return make_float3(
    precision[0] * v.x + precision[1] * v.y + precision[2] * v.z,
    precision[1] * v.x + precision[3] * v.y + precision[4] * v.z,
    precision[2] * v.x + precision[4] * v.y + precision[5] * v.z);
}

__device__ const Voxel * nearest_gaussian(
  const Voxel * map, std::uint32_t mask, double inverse_resolution, const float3 & point,
  float3 & residual, float & distance)
{
  std::int32_t x, y, z;
  if (!voxel_coordinate(point.x, inverse_resolution, x) ||
    !voxel_coordinate(point.y, inverse_resolution, y) ||
    !voxel_coordinate(point.z, inverse_resolution, z))
  {
    return nullptr;
  }

  const Voxel * best = nullptr;
  // DIRECT7: the containing voxel and its six face neighbors.
  constexpr int offsets[7][3] = {
    {0, 0, 0}, {-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}, {0, 0, -1}, {0, 0, 1}};
  #pragma unroll
  for (unsigned int i = 0; i < 7; ++i) {
    const auto * voxel = find_voxel(map, mask, x + offsets[i][0], y + offsets[i][1], z + offsets[i][2]);
    if (voxel != nullptr) {
      const auto difference = make_float3(
        point.x - voxel->mean[0], point.y - voxel->mean[1], point.z - voxel->mean[2]);
      const float squared = dot(difference, multiply_precision(voxel->precision, difference));
      if (squared < distance) {
        best = voxel;
        residual = difference;
        distance = fmaxf(squared, 0.f);
      }
    }
  }
  return best;
}

template<typename T>
__device__ T warp_sum(T value)
{
  #pragma unroll
  for (int offset = kWarpSize / 2; offset > 0; offset /= 2) {
    value += __shfl_down_sync(0xffffffffu, value, offset);
  }
  return value;
}

__device__ float get_term(const Evaluation & evaluation, unsigned int term)
{
  if (term < kHessianTerms) {return evaluation.hessian[term];}
  if (term < kHessianTerms + kGradientTerms) {
    return evaluation.gradient[term - kHessianTerms];
  }
  return evaluation.cost;
}

__device__ void set_term(Evaluation & evaluation, unsigned int term, float value)
{
  if (term < kHessianTerms) {
    evaluation.hessian[term] = value;
  } else if (term < kHessianTerms + kGradientTerms) {
    evaluation.gradient[term - kHessianTerms] = value;
  } else {
    evaluation.cost = value;
  }
}

__device__ bool evaluate_point(
  const float4 & p, const Voxel * map, std::uint32_t mask, double inverse_resolution,
  const Pose & pose, float (& terms)[kFloatTerms])
{
  const auto rotated = make_float3(
    pose.rotation[0] * p.x + pose.rotation[1] * p.y + pose.rotation[2] * p.z,
    pose.rotation[3] * p.x + pose.rotation[4] * p.y + pose.rotation[5] * p.z,
    pose.rotation[6] * p.x + pose.rotation[7] * p.y + pose.rotation[8] * p.z);
  const auto transformed = make_float3(
    rotated.x + pose.translation[0], rotated.y + pose.translation[1], rotated.z + pose.translation[2]);
  float3 residual;
  float distance = kSquaredDistanceLimit;
  const auto * voxel = nearest_gaussian(map, mask, inverse_resolution, transformed, residual, distance);
  // Capped Gaussian negative log likelihood (dropping the covariance-dependent constant).
  // Unmatched points pay the same cap, so losing overlap cannot improve the objective.
  terms[kFloatTerms - 1] = .5f * distance;
  if (voxel == nullptr) {
    return false;
  }

  // Left rotation of R about the transformed scan origin. Translation is additive.
  const float3 jacobian[6] = {
    {1.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, {0.f, 0.f, 1.f},
    {0.f, -rotated.z, rotated.y}, {rotated.z, 0.f, -rotated.x}, {-rotated.y, rotated.x, 0.f}};
  #pragma unroll
  for (unsigned int row = 0; row < kGradientTerms; ++row) {
    const auto weighted = multiply_precision(voxel->precision, jacobian[row]);
    terms[kHessianTerms + row] = dot(weighted, residual);
    #pragma unroll
    for (unsigned int col = 0; col <= row; ++col) {
      terms[row * (row + 1) / 2 + col] = dot(weighted, jacobian[col]);
    }
  }
  return true;
}

__global__ void evaluate_scan(
  const float4 * scan, std::size_t count, const Voxel * map, std::uint32_t mask,
  double inverse_resolution, Pose pose, Evaluation * partials)
{
  const auto point_index = static_cast<std::size_t>(blockIdx.x) * kEvaluationBlockSize + threadIdx.x;
  float terms[kFloatTerms]{};
  const std::uint32_t matched =
    point_index < count && evaluate_point(scan[point_index], map, mask, inverse_resolution, pose, terms);

  __shared__ float sums[kWarpsPerBlock][kFloatTerms];
  __shared__ std::uint32_t matches[kWarpsPerBlock];
  const unsigned int lane = threadIdx.x % kWarpSize;
  const unsigned int warp = threadIdx.x / kWarpSize;
  #pragma unroll
  for (unsigned int i = 0; i < kFloatTerms; ++i) {
    const auto sum = warp_sum(terms[i]);
    if (lane == 0) {sums[warp][i] = sum;}
  }
  const auto match_sum = warp_sum(matched);
  if (lane == 0) {matches[warp] = match_sum;}
  __syncthreads();

  if (threadIdx.x < kFloatTerms) {
    float sum = 0.f;
    #pragma unroll
    for (unsigned int i = 0; i < kWarpsPerBlock; ++i) {sum += sums[i][lane];}
    set_term(partials[blockIdx.x], lane, sum);
  } else if (threadIdx.x == kFloatTerms) {
    std::uint32_t sum = 0;
    #pragma unroll
    for (unsigned int i = 0; i < kWarpsPerBlock; ++i) {sum += matches[i];}
    partials[blockIdx.x].matched = sum;
  }
}

__global__ void finish_evaluation(
  const Evaluation * partials, unsigned int blocks, Evaluation * result)
{
  __shared__ float sums[kWarpsPerBlock][kFloatTerms];
  __shared__ std::uint32_t matches[kWarpsPerBlock];
  const unsigned int lane = threadIdx.x % kWarpSize;
  const unsigned int warp = threadIdx.x / kWarpSize;
  if (lane < kFloatTerms) {
    float sum = 0.f;
    for (unsigned int i = warp; i < blocks; i += kWarpsPerBlock) {
      sum += get_term(partials[i], lane);
    }
    sums[warp][lane] = sum;
  } else if (lane == kFloatTerms) {
    std::uint32_t sum = 0;
    for (unsigned int i = warp; i < blocks; i += kWarpsPerBlock) {
      sum += partials[i].matched;
    }
    matches[warp] = sum;
  }
  __syncthreads();

  if (threadIdx.x < kFloatTerms) {
    float sum = 0.f;
    #pragma unroll
    for (unsigned int i = 0; i < kWarpsPerBlock; ++i) {sum += sums[i][lane];}
    set_term(*result, lane, sum);
  } else if (threadIdx.x == kFloatTerms) {
    std::uint32_t sum = 0;
    #pragma unroll
    for (unsigned int i = 0; i < kWarpsPerBlock; ++i) {sum += matches[i];}
    result->matched = sum;
  }
}

}  // namespace

cudaError_t launch_evaluation(
  const void * device_scan, std::size_t count, const Voxel * device_map,
  std::uint32_t table_mask, double inverse_resolution, const Pose & pose,
  Evaluation * device_blocks, Evaluation * device_result, cudaStream_t stream)
{
  if (count == 0 || count > std::numeric_limits<std::uint32_t>::max()) {
    return cudaErrorInvalidValue;
  }
  const auto blocks = static_cast<unsigned int>(evaluation_blocks(count));
  evaluate_scan<<<blocks, kEvaluationBlockSize, 0, stream>>>(
    static_cast<const float4 *>(device_scan), count, device_map, table_mask, inverse_resolution,
    pose, device_blocks);
  const auto launch_status = cudaGetLastError();
  if (launch_status != cudaSuccess) {
    return launch_status;
  }
  finish_evaluation<<<1, kEvaluationBlockSize, 0, stream>>>(device_blocks, blocks, device_result);
  return cudaGetLastError();
}

}  // namespace atd_localization::ndt::cuda_ndt
