#include "ndt_cuda_backend.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <stdexcept>
#include <type_traits>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include "ndt_cuda_kernel.hpp"
#include "ndt_cuda_map.hpp"

namespace atd_localization::ndt
{
namespace
{
using Clock = std::chrono::steady_clock;
using Cloud = pcl::PointCloud<pcl::PointXYZ>;
using cuda_ndt::Evaluation;
using cuda_ndt::Pose;
using cuda_ndt::Voxel;
using Vector6 = Eigen::Matrix<double, 6, 1>;
using Matrix6 = Eigen::Matrix<double, 6, 6>;

constexpr int kMinCorrespondences = 6;
constexpr int kMaxDampingTrials = 5;
constexpr double kInitialDamping = .001;
constexpr double kTranslationEpsilon = .001;  // meters
constexpr double kRotationEpsilon = .001;  // radians
constexpr double kMaxRotationStep = .15;

static_assert(sizeof(pcl::PointXYZ) == 4 * sizeof(float));
static_assert(offsetof(pcl::PointXYZ, x) == 0 && offsetof(pcl::PointXYZ, y) == sizeof(float) &&
  offsetof(pcl::PointXYZ, z) == 2 * sizeof(float));

double elapsed_ms(Clock::time_point start)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

void check_cuda(cudaError_t status, const char * operation)
{
  if (status != cudaSuccess) {
    throw std::runtime_error(std::string("CUDA NDT: ") + operation + ": " + cudaGetErrorString(status));
  }
}

struct DeviceFree
{
  void operator()(void * ptr) const {(void)cudaFree(ptr);}
};

template<class T>
std::unique_ptr<T, DeviceFree> allocate_device(std::size_t count)
{
  void * ptr = nullptr;
  check_cuda(cudaMalloc(&ptr, count * sizeof(T)), "GPU バッファの確保");
  return std::unique_ptr<T, DeviceFree>(static_cast<T *>(ptr));
}

struct StreamFree
{
  void operator()(cudaStream_t stream) const {(void)cudaStreamDestroy(stream);}
};

auto make_stream()
{
  cudaStream_t stream = nullptr;
  check_cuda(cudaStreamCreateWithFlags(&stream, cudaStreamNonBlocking), "ストリームの作成");
  return std::unique_ptr<std::remove_pointer_t<cudaStream_t>, StreamFree>(stream);
}

struct EventFree
{
  void operator()(cudaEvent_t event) const {(void)cudaEventDestroy(event);}
};

auto make_event()
{
  cudaEvent_t event = nullptr;
  check_cuda(cudaEventCreate(&event), "転送計測イベントの作成");
  return std::unique_ptr<std::remove_pointer_t<cudaEvent_t>, EventFree>(event);
}

struct HostFree
{
  void operator()(Evaluation * ptr) const {(void)cudaFreeHost(ptr);}
};

auto allocate_download()
{
  void * ptr = nullptr;
  check_cuda(cudaMallocHost(&ptr, sizeof(Evaluation)), "結果バッファの確保");
  return std::unique_ptr<Evaluation, HostFree>(static_cast<Evaluation *>(ptr));
}

Pose kernel_pose(const Eigen::Isometry3d & pose)
{
  Pose data{};
  Eigen::Map<Eigen::Matrix<float, 3, 3, Eigen::RowMajor>>(data.rotation) = pose.linear().cast<float>();
  Eigen::Map<Eigen::Vector3f>(data.translation) = pose.translation().cast<float>();
  return data;
}

bool valid_evaluation(const Evaluation & evaluation)
{
  return evaluation.matched >= kMinCorrespondences && std::isfinite(evaluation.cost) &&
         std::all_of(std::begin(evaluation.gradient), std::end(evaluation.gradient),
    [](float value) {return std::isfinite(value);}) &&
         std::all_of(std::begin(evaluation.hessian), std::end(evaluation.hessian),
    [](float value) {return std::isfinite(value);});
}

Matrix6 unpack_hessian(const Evaluation & evaluation)
{
  Matrix6 hessian;
  for (int row = 0, packed = 0; row < 6; ++row) {
    for (int column = 0; column <= row; ++column, ++packed) {
      hessian(row, column) = hessian(column, row) = evaluation.hessian[packed];
    }
  }
  return hessian;
}

class CudaNdtMatcher final : public Matcher
{
public:
  CudaNdtMatcher(const Cloud & map, double resolution, int iterations, std::size_t capacity)
  : resolution_(resolution), iterations_(iterations), capacity_(capacity)
  {
    const auto target = cuda_ndt::build_target(map, resolution_);
    map_mask_ = static_cast<std::uint32_t>(target.size() - 1);
    map_bytes_ = target.size() * sizeof(Voxel);
    map_ = allocate_device<Voxel>(target.size());
    check_cuda(cudaMemcpyAsync(map_.get(), target.data(), map_bytes_, cudaMemcpyHostToDevice,
      stream_.get()), "地図のアップロード");
    check_cuda(cudaStreamSynchronize(stream_.get()), "地図のアップロード完了");
  }

  std::size_t map_upload_bytes() const override {return map_bytes_;}

  Match align(const Cloud::ConstPtr & scan, const Eigen::Matrix4f & guess) override
  {
    if (!scan || scan->empty() || scan->size() > capacity_ || !guess.allFinite()) {
      throw std::invalid_argument("CUDA NDT の点群または初期姿勢が不正です");
    }

    Match result;
    result.convergence_available = true;
    result.upload_bytes = scan->size() * sizeof(pcl::PointXYZ);
    const auto upload_start = Clock::now();
    check_cuda(cudaMemcpyAsync(scan_.get(), scan->points.data(), result.upload_bytes,
      cudaMemcpyHostToDevice, stream_.get()), "スキャンのアップロード");
    check_cuda(cudaStreamSynchronize(stream_.get()), "スキャンのアップロード完了");
    result.upload_ms = elapsed_ms(upload_start);

    const auto solve_start = Clock::now();
    Eigen::Isometry3d pose(guess.cast<double>());
    auto evaluation = evaluate(scan->size(), pose, result);
    if (valid_evaluation(evaluation)) {
      result.converged = optimize(scan->size(), pose, evaluation, result);
      result.pose = pose.matrix().cast<float>();
    } else {
      result.insufficient_support = true;
    }
    result.solve_ms = elapsed_ms(solve_start);
    return result;
  }

private:
  Evaluation evaluate(std::size_t points, const Eigen::Isometry3d & pose, Match & match)
  {
    check_cuda(cuda_ndt::launch_evaluation(scan_.get(), points, map_.get(), map_mask_,
      1. / resolution_, kernel_pose(pose), blocks_.get(), result_.get(), stream_.get()), "評価カーネルの起動");
    check_cuda(cudaEventRecord(download_start_.get(), stream_.get()), "結果転送計測の開始");
    check_cuda(cudaMemcpyAsync(download_.get(), result_.get(), sizeof(Evaluation),
      cudaMemcpyDeviceToHost, stream_.get()), "評価結果のダウンロード");
    check_cuda(cudaEventRecord(download_end_.get(), stream_.get()), "結果転送計測の終了");
    check_cuda(cudaEventSynchronize(download_end_.get()), "評価完了");
    float ms = 0.f;
    check_cuda(cudaEventElapsedTime(&ms, download_start_.get(), download_end_.get()), "結果転送時間の取得");
    match.download_ms += ms;
    match.download_bytes += sizeof(Evaluation);
    return *download_;
  }

  bool optimize(std::size_t points, Eigen::Isometry3d & pose, Evaluation current, Match & match)
  {
    for (int iteration = 0; iteration < iterations_; ++iteration) {
      const Matrix6 hessian = unpack_hessian(current);
      const Vector6 gradient = Eigen::Map<const Eigen::Matrix<float, 6, 1>>(current.gradient).cast<double>();
      if (!(hessian.diagonal().maxCoeff() > 0.)) {return false;}
      const Vector6 diagonal = hessian.diagonal().cwiseMax(1.);
      bool improved = false;
      double damping = kInitialDamping;
      for (int trial = 0; trial < kMaxDampingTrials; ++trial) {
        Matrix6 damped = hessian;
        damped.diagonal() += damping * diagonal;
        const Eigen::LDLT<Matrix6> factor(damped);
        if (factor.info() != Eigen::Success || !factor.isPositive()) {return false;}
        Vector6 delta = factor.solve(-gradient);
        if (!delta.allFinite()) {return false;}
        const auto translation = delta.head<3>().norm();
        const auto rotation = delta.tail<3>().norm();
        const bool small = translation <= kTranslationEpsilon && rotation <= kRotationEpsilon;
        // Increased damping can make any step small. Use the first trial to test convergence.
        if (small && trial == 0) {return true;}
        const auto scale = std::max({1., translation / (.5 * resolution_), rotation / kMaxRotationStep});
        delta /= scale;
        Eigen::Isometry3d candidate = pose;
        candidate.translation() += delta.head<3>();
        if (rotation > 0.) {
          candidate.linear() = Eigen::AngleAxisd(rotation / scale, delta.tail<3>().normalized())
            .toRotationMatrix() * pose.linear();
        }
        const auto next = evaluate(points, candidate, match);
        if (valid_evaluation(next) && next.cost < current.cost) {
          pose = candidate;
          current = next;
          improved = true;
          break;
        }
        damping *= 10.;
      }
      if (!improved) {return false;}
    }
    return false;
  }

  double resolution_;
  int iterations_;
  std::size_t capacity_;
  std::uint32_t map_mask_{};
  std::size_t map_bytes_{};
  decltype(make_stream()) stream_ = make_stream();
  decltype(make_event()) download_start_ = make_event();
  decltype(make_event()) download_end_ = make_event();
  std::unique_ptr<Voxel, DeviceFree> map_;
  std::unique_ptr<float, DeviceFree> scan_ = allocate_device<float>(capacity_ * 4);
  std::unique_ptr<Evaluation, DeviceFree> blocks_ =
    allocate_device<Evaluation>(cuda_ndt::evaluation_blocks(capacity_));
  std::unique_ptr<Evaluation, DeviceFree> result_ = allocate_device<Evaluation>(1);
  decltype(allocate_download()) download_ = allocate_download();
};
}  // namespace

std::unique_ptr<Matcher> make_cuda_matcher(
  const Cloud::ConstPtr & map, double resolution, int max_iterations, std::size_t max_scan_points)
{
  return std::make_unique<CudaNdtMatcher>(*map, resolution, max_iterations, max_scan_points);
}
}  // namespace atd_localization::ndt
