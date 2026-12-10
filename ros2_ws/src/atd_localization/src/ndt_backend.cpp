#include "ndt_backend.hpp"

#ifdef ATD_HAVE_CUDA_NDT
#include "ndt_cuda_backend.hpp"
#endif

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>

#include <pcl/registration/ndt.h>

#ifdef ATD_HAVE_CUNDT
#include <cuda.h>
#include <cuda_runtime.h>
#include <cudaNDT.h>
#include <filesystem>
#endif

namespace atd_localization::ndt
{
namespace
{
using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;
using Clock = std::chrono::steady_clock;
constexpr double kTransformationEpsilon = .01;
constexpr double kStepSize = .1;

double elapsed_ms(Clock::time_point start)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

void check_scan(const Cloud::ConstPtr & scan, std::size_t capacity, const Eigen::Matrix4f & guess)
{
  if (!scan || scan->empty() || scan->size() > capacity) {
    throw std::invalid_argument("NDT 入力点群が空か、起動時に指定した点数上限を超えています");
  }
  if (!guess.allFinite()) {throw std::invalid_argument("NDT の初期姿勢に非有限値があります");}
}

class PclMatcher final : public Matcher
{
public:
  PclMatcher(const Cloud::ConstPtr & map, float resolution, int iterations, std::size_t capacity)
  : capacity_(capacity)
  {
    ndt_.setResolution(resolution);
    ndt_.setMaximumIterations(iterations);
    ndt_.setTransformationEpsilon(kTransformationEpsilon);
    ndt_.setStepSize(kStepSize);
    ndt_.setInputTarget(map);
    aligned_.reserve(capacity_);
  }

  Match align(const Cloud::ConstPtr & scan, const Eigen::Matrix4f & guess) override
  {
    check_scan(scan, capacity_, guess);
    const auto start = Clock::now();
    ndt_.setInputSource(scan);
    ndt_.align(aligned_, guess);
    Match result;
    result.solve_ms = elapsed_ms(start);
    result.pose = ndt_.getFinalTransformation();
    result.converged = ndt_.hasConverged();
    result.convergence_available = true;
    return result;
  }

private:
  std::size_t capacity_;
  Cloud aligned_;
  pcl::NormalDistributionsTransform<Point, Point> ndt_;
};

#ifdef ATD_HAVE_CUNDT
// Follow the vendor's sample ABI: points are four contiguous floats and poses
// use Eigen's column-major ordering. Copy the PointXYZ array in one transfer.
static_assert(sizeof(Point) == 4 * sizeof(float));
static_assert(offsetof(Point, x) == 0 && offsetof(Point, y) == sizeof(float) &&
  offsetof(Point, z) == 2 * sizeof(float));
using CudaPose = Eigen::Matrix<float, 4, 4, Eigen::ColMajor>;
constexpr std::size_t kPoseElements = 16;
constexpr std::size_t kPoseBytes = kPoseElements * sizeof(float);
// Distinguish an unwritten buffer from a matrix explicitly filled with zeros or NaNs.
constexpr std::uint32_t kUnwrittenPose = 0x7fc0d455u;

void check_cuda(CUresult error, const char * operation)
{
  if (error != CUDA_SUCCESS) {
    const char * name = nullptr;
    (void)cuGetErrorName(error, &name);
    throw std::runtime_error(std::string("cuNDT: ") + operation + ": " +
      (name ? name : std::to_string(static_cast<int>(error))));
  }
}

// NVIDIA's .so supplies its own CUDA runtime. Use the driver's primary context
// and stream directly, so a second, newer runtime does not create its resources.
class PrimaryContext
{
public:
  PrimaryContext()
  {
    check_cuda(cuInit(0), "cuInit");
    check_cuda(cuDeviceGet(&device_, 0), "cuDeviceGet");
    check_cuda(cuCtxGetCurrent(&previous_), "cuCtxGetCurrent");
    CUcontext primary;
    check_cuda(cuDevicePrimaryCtxRetain(&primary, device_), "cuDevicePrimaryCtxRetain");
    const auto activated = cuCtxSetCurrent(primary);
    if (activated != CUDA_SUCCESS) {
      (void)cuDevicePrimaryCtxRelease(device_);
      check_cuda(activated, "cuCtxSetCurrent");
    }
  }
  ~PrimaryContext()
  {
    (void)cuCtxSetCurrent(previous_);
    (void)cuDevicePrimaryCtxRelease(device_);
  }
  PrimaryContext(const PrimaryContext &) = delete;
  PrimaryContext & operator=(const PrimaryContext &) = delete;

private:
  CUdevice device_{};
  CUcontext previous_{};
};

class Stream
{
public:
  Stream() {check_cuda(cuStreamCreate(&value, CU_STREAM_DEFAULT), "cuStreamCreate");}
  ~Stream() {(void)cuStreamDestroy(value);}
  Stream(const Stream &) = delete;
  Stream & operator=(const Stream &) = delete;

  CUstream value{};
};

class CudaBuffer
{
public:
  CudaBuffer(std::size_t bytes, CUstream stream)
  {
    check_cuda(cuMemAllocManaged(&address, bytes, CU_MEM_ATTACH_HOST), "cuMemAllocManaged");
    const auto attached = cuStreamAttachMemAsync(stream, address, 0, CU_MEM_ATTACH_SINGLE);
    if (attached != CUDA_SUCCESS) {
      (void)cuMemFree(address);
      check_cuda(attached, "cuStreamAttachMemAsync");
    }
  }
  ~CudaBuffer() {(void)cuMemFree(address);}
  CudaBuffer(const CudaBuffer &) = delete;
  CudaBuffer & operator=(const CudaBuffer &) = delete;

  float * data() const {return reinterpret_cast<float *>(address);}
  CUdeviceptr address{};
};

class CuNdtMatcher final : public Matcher
{
public:
  CuNdtMatcher(const Cloud::ConstPtr & map, float resolution, int iterations, std::size_t capacity)
  : capacity_(capacity), target_count_(static_cast<int>(map->size())),
    scan_(capacity * sizeof(Point), stream_.value), target_(map->size() * sizeof(Point), stream_.value),
    guess_(kPoseBytes, stream_.value), pose_(kPoseBytes, stream_.value)
  {
    check_cuda(cuMemcpyHtoDAsync(target_.address, map->points.data(), map_upload_bytes(), stream_.value),
      "地図のアップロード");
    check_cuda(cuStreamSynchronize(stream_.value), "地図のアップロード完了");
    solver_ = std::make_unique<cudaNDT>(static_cast<int>(capacity_), target_count_, stream_.value);
    solver_->setResolution(resolution);
    solver_->setMaximumIterations(iterations);
    solver_->setTransformationEpsilon(kTransformationEpsilon);
    solver_->setStepSize(kStepSize);
    solver_->setInputTarget(target_.data());
    check_cuda(cuStreamSynchronize(stream_.value), "初期化完了");
  }

  std::size_t map_upload_bytes() const override
  {
    return static_cast<std::size_t>(target_count_) * sizeof(Point);
  }

  Match align(const Cloud::ConstPtr & scan, const Eigen::Matrix4f & guess) override
  {
    check_scan(scan, capacity_, guess);
    const auto scan_bytes = scan->size() * sizeof(Point);
    const CudaPose initial = guess;
    CudaPose pose;
    Match result;
    auto start = Clock::now();
    check_cuda(cuMemcpyHtoDAsync(scan_.address, scan->points.data(), scan_bytes, stream_.value),
      "スキャンのアップロード");
    check_cuda(cuMemcpyHtoDAsync(guess_.address, initial.data(), kPoseBytes, stream_.value),
      "初期姿勢のアップロード");
    // The library may write the managed output on the host. Finish initialization first.
    check_cuda(cuMemsetD32Async(pose_.address, kUnwrittenPose, kPoseElements, stream_.value),
      "姿勢バッファの初期化");
    check_cuda(cuStreamSynchronize(stream_.value), "照合バッファの準備完了");
    result.upload_ms = elapsed_ms(start);
    result.upload_bytes = scan_bytes + kPoseBytes;

    start = Clock::now();
    solver_->setInputSource(scan_.data());
    solver_->ndt(scan_.data(), static_cast<int>(scan->size()), target_.data(), target_count_,
      guess_.data(), pose_.data(), stream_.value);
    check_cuda(cuStreamSynchronize(stream_.value), "照合完了");
    result.solve_ms = elapsed_ms(start);

    start = Clock::now();
    check_cuda(cuMemcpyDtoHAsync(pose.data(), pose_.address, kPoseBytes, stream_.value), "姿勢の読み戻し");
    check_cuda(cuStreamSynchronize(stream_.value), "姿勢の読み戻し完了");
    result.download_ms = elapsed_ms(start);
    result.download_bytes = kPoseBytes;
    result.pose = pose;
    std::array<std::uint32_t, kPoseElements> output_bits;
    static_assert(sizeof(output_bits) == kPoseBytes);
    std::memcpy(output_bits.data(), pose.data(), kPoseBytes);
    result.output_unwritten = std::all_of(output_bits.begin(), output_bits.end(),
      [](std::uint32_t part) {return part == kUnwrittenPose;});
    // The public API has a void return and exposes neither convergence status
    // nor iteration count. The same independent quality check is used for both backends.
    return result;
  }

private:
  std::size_t capacity_;
  int target_count_;
  PrimaryContext context_;
  Stream stream_;
  CudaBuffer scan_, target_, guess_, pose_;
  std::unique_ptr<cudaNDT> solver_;
};
#endif
}  // namespace

std::unique_ptr<Matcher> make_matcher(const std::string & name, const Cloud::ConstPtr & map,
  double resolution, int max_iterations, std::size_t max_scan_points, const std::string & cun_dt_library)
{
  constexpr auto kMaxPoints = static_cast<std::size_t>(std::numeric_limits<int>::max());
  if (!map || map->empty() || map->size() > kMaxPoints ||
    max_scan_points == 0 || max_scan_points > kMaxPoints || max_iterations <= 0 ||
    !std::isfinite(resolution) || resolution < std::numeric_limits<float>::min() ||
    resolution > std::numeric_limits<float>::max())
  {
    throw std::invalid_argument("NDT の地図・ボクセル幅・反復上限・入力点数上限が不正です");
  }
  const auto cell = static_cast<float>(resolution);
  if (name == "pcl") {return std::make_unique<PclMatcher>(map, cell, max_iterations, max_scan_points);}
  if (name == "cuda") {
#ifdef ATD_HAVE_CUDA_NDT
    return make_cuda_matcher(map, resolution, max_iterations, max_scan_points);
#else
    throw std::runtime_error("CUDA NDT が無効です。-DATD_ENABLE_CUDA_NDT=ON でビルドしてください");
#endif
  }
  if (name != "cundt") {
    throw std::invalid_argument("NDT バックエンドは pcl、cuda、cundt のいずれかを指定してください");
  }

#ifdef ATD_HAVE_CUNDT
  if (!cun_dt_library.empty()) {
    std::error_code error;
    if (!std::filesystem::equivalent(cun_dt_library, ATD_CUNDT_LIBRARY_PATH, error)) {
      throw std::invalid_argument("指定した cuNDT ライブラリがビルド時のライブラリと一致しません");
    }
  }
  return std::make_unique<CuNdtMatcher>(map, cell, max_iterations, max_scan_points);
#else
  (void)cun_dt_library;
  throw std::runtime_error("cuNDT が無効です。対応する NVIDIA cuNDT のヘッダと共有ライブラリを指定してビルドしてください");
#endif
}
}  // namespace atd_localization::ndt
