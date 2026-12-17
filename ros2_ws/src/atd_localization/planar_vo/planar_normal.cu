#include <cuda_runtime.h>

#include <algorithm>
#include <stdexcept>
#include <string>

#include "planar_normal.hpp"

namespace atd_vo::pnp
{
namespace
{
constexpr int threads = 128;
constexpr int warps = threads / 32;

void check(cudaError_t result)
{
  if (result != cudaSuccess) {
    throw std::runtime_error(std::string("planar PnP CUDA: ") + cudaGetErrorString(result));
  }
}

__device__ double sum_warp(double value)
{
  for (int step = 16; step; step >>= 1) {
    value += __shfl_down_sync(0xffffffffu, value, step);
  }
  return value;
}

__global__ void reduce(
  const Observation * observations, int count, Scene scene, Pose pose, Normal * partial)
{
  __shared__ double sums[11][warps];
  const int id = blockIdx.x * threads + threadIdx.x;
  const int lane = threadIdx.x % 32, warp = threadIdx.x / 32;
  const Normal n = id < count ? contribution(observations[id], scene, pose) : Normal{};
  #pragma unroll
  for (int i = 0; i < 11; ++i) {
    const double value = sum_warp(n.values[i]);
    if (lane == 0) {sums[i][warp] = value;}
  }
  __syncthreads();
  if (threadIdx.x < 11) {
    double value = 0.;
    for (int i = 0; i < warps; ++i) {value += sums[threadIdx.x][i];}
    partial[blockIdx.x].values[threadIdx.x] = value;
  }
}
}  // namespace

struct CudaNormal::Buffers
{
  cudaStream_t stream{};
  Observation * points{};
  Normal * device{};
  Normal * host{};
  int capacity{}, count{}, blocks{};

  Buffers() {check(cudaStreamCreateWithFlags(&stream, cudaStreamNonBlocking));}
  ~Buffers()
  {
    cudaStreamSynchronize(stream);
    cudaFree(points);
    cudaFree(device);
    cudaFreeHost(host);
    cudaStreamDestroy(stream);
  }
};

CudaNormal::CudaNormal() : buffers_(new Buffers) {}
CudaNormal::~CudaNormal() {delete buffers_;}

void CudaNormal::upload(const Observation * observations, int count)
{
  if (count <= 0) {throw std::invalid_argument("Empty PnP batch");}
  const int blocks = (count + threads - 1) / threads;
  if (blocks > buffers_->capacity) {
    Buffers * next = new Buffers;
    try {
      next->capacity = std::max(blocks, 8);
      check(cudaMalloc(&next->points, next->capacity * threads * sizeof(Observation)));
      check(cudaMalloc(&next->device, next->capacity * sizeof(Normal)));
      check(cudaMallocHost(&next->host, next->capacity * sizeof(Normal)));
    } catch (...) {
      delete next;
      throw;
    }
    delete buffers_;
    buffers_ = next;
  }
  auto & b = *buffers_;
  b.count = count;
  b.blocks = blocks;
  check(cudaMemcpyAsync(b.points, observations, count * sizeof(Observation), cudaMemcpyHostToDevice, b.stream));
}

Normal CudaNormal::evaluate(const Scene & scene, Pose pose) const
{
  const auto & b = *buffers_;
  reduce<<<b.blocks, threads, 0, b.stream>>>(b.points, b.count, scene, pose, b.device);
  check(cudaGetLastError());
  check(cudaMemcpyAsync(b.host, b.device, b.blocks * sizeof(Normal), cudaMemcpyDeviceToHost, b.stream));
  check(cudaStreamSynchronize(b.stream));
  Normal result{};
  for (int i = 0; i < b.blocks; ++i) {result.add(b.host[i]);}
  return result;
}
}  // namespace atd_vo::pnp
