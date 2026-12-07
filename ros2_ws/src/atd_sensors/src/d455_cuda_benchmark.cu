#include <cuda_runtime.h>
#include <librealsense2/rs.hpp>
#include <nlohmann/json.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace
{
using Clock = std::chrono::steady_clock;
using nlohmann::json;
constexpr int width = 640;
constexpr int height = 480;
constexpr int fps = 90;
constexpr int image_bytes = width * height;
constexpr int pair_bytes = 2 * image_bytes;
using Pair = std::array<rs2::video_frame, 2>;

void check(cudaError_t status, const char * operation)
{
  if (status != cudaSuccess) {
    throw std::runtime_error(std::string(operation) + ": " + cudaGetErrorString(status));
  }
}

struct DeviceBuffer
{
  unsigned char * data = nullptr;
  DeviceBuffer() {check(cudaMalloc(&data, pair_bytes), "cudaMalloc");}
  ~DeviceBuffer() {cudaFree(data);}
};

struct Stream
{
  cudaStream_t handle = nullptr;
  Stream() {check(cudaStreamCreateWithFlags(&handle, cudaStreamNonBlocking), "cudaStreamCreate");}
  ~Stream() {cudaStreamDestroy(handle);}
};

struct Event
{
  cudaEvent_t handle = nullptr;
  Event() {check(cudaEventCreate(&handle), "cudaEventCreate");}
  ~Event() {cudaEventDestroy(handle);}
};

__global__ void invert_stereo(
  const unsigned char * left, const unsigned char * right, unsigned char * output)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i < image_bytes) {
    output[i] = 255 - left[i];
    output[image_bytes + i] = 255 - right[i];
  }
}

struct Timing
{
  double complete_ms;
  float kernel_ms;
};

class Benchmark
{
public:
  void drain() noexcept {cudaStreamSynchronize(stream_.handle);}

  Timing copy(const Pair & frames)
  {
    const auto start = Clock::now();
    for (int eye = 0; eye < 2; ++eye) {
      check(cudaMemcpyAsync(upload_.data + eye * image_bytes, frames[eye].get_data(), image_bytes,
        cudaMemcpyHostToDevice, stream_.handle), "upload IR");
    }
    return run(upload_.data, upload_.data + image_bytes, copy_output_.data, start);
  }

  std::optional<Timing> mapped(const Pair & frames, std::array<bool, 2> & available)
  {
    const auto start = Clock::now();
    std::array<const unsigned char *, 2> input{};
    for (int eye = 0; eye < 2; ++eye) {
      rs2_error * error = nullptr;
      input[eye] = static_cast<const unsigned char *>(rs2_get_frame_gpu_data(frames[eye].get(), &error));
      rs2::error::handle(error);
      available[eye] = input[eye] != nullptr;
    }
    if (!available[0] || !available[1]) {
      return std::nullopt;
    }
    return run(input[0], input[1], mapped_output_.data, start);
  }

  void verify_output(const Pair & frames, bool mapped)
  {
    std::vector<unsigned char> result(pair_bytes);
    check(cudaMemcpy(result.data(), mapped ? mapped_output_.data : copy_output_.data,
      pair_bytes, cudaMemcpyDeviceToHost), "read back verification output");
    for (int eye = 0; eye < 2; ++eye) {
      const auto * input = static_cast<const unsigned char *>(frames[eye].get_data());
      for (int i = 0; i < image_bytes; ++i) {
        if (result[eye * image_bytes + i] != 255 - input[i]) {
          throw std::runtime_error("CUDA output does not match the SDK image");
        }
      }
    }
  }

private:
  Timing run(const unsigned char * left, const unsigned char * right, unsigned char * output,
    Clock::time_point start)
  {
    constexpr int threads = 256;
    check(cudaEventRecord(kernel_start_.handle, stream_.handle), "record kernel start");
    invert_stereo<<<(image_bytes + threads - 1) / threads, threads, 0, stream_.handle>>>(
      left, right, output);
    check(cudaPeekAtLastError(), "invert stereo kernel");
    check(cudaEventRecord(done_.handle, stream_.handle), "record kernel end");
    // The SDK frames remain alive until both the upload and the kernel have completed.
    check(cudaEventSynchronize(done_.handle), "wait for stereo result");
    const auto elapsed = std::chrono::duration<double, std::milli>(Clock::now() - start);
    float kernel_ms = 0;
    check(cudaEventElapsedTime(&kernel_ms, kernel_start_.handle, done_.handle), "time kernel");
    return {elapsed.count(), kernel_ms};
  }

  DeviceBuffer upload_, copy_output_, mapped_output_;
  Stream stream_;
  Event kernel_start_, done_;
};

struct Sample
{
  std::array<std::uint64_t, 2> frame_numbers;
  std::optional<Timing> copy;
  std::optional<Timing> mapped;
  std::optional<std::array<bool, 2>> available;
  bool copy_first;
};

json timings(const std::optional<Timing> & timing)
{
  if (!timing) {
    return nullptr;
  }
  return {{"complete_ms", timing->complete_ms}, {"kernel_ms", timing->kernel_ms}};
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    if (argc != 5) {
      throw std::invalid_argument(
        "usage: benchmark SERIAL WARMUP_PAIRS SAMPLE_PAIRS compare|interleaved|copy");
    }
    const std::string mode = argv[4];
    const bool compare = mode == "compare";
    const bool interleaved = mode == "interleaved";
    const int warmup = std::stoi(argv[2]);
    const int count = std::stoi(argv[3]);
    if ((!compare && !interleaved && mode != "copy") || warmup < 1 || warmup > 5400 ||
      count < 2 || count > 54000 || (interleaved && count % 4 != 0))
    {
      throw std::invalid_argument("invalid mode or sample count");
    }
    cudaDeviceProp gpu{};
    check(cudaGetDeviceProperties(&gpu, 0), "read GPU properties");
    if (!gpu.integrated || gpu.major != 8 || gpu.minor != 7) {
      throw std::runtime_error("Jetson Orin sm_87 is required");
    }
    check(cudaSetDevice(0), "select Orin GPU");
    int cuda_driver = 0;
    int cuda_runtime = 0;
    check(cudaDriverGetVersion(&cuda_driver), "read CUDA driver version");
    check(cudaRuntimeGetVersion(&cuda_runtime), "read CUDA runtime version");
    Benchmark bench;
    rs2::pipeline pipeline;
    rs2::config config;
    config.disable_all_streams();
    config.enable_device(argv[1]);
    config.enable_stream(RS2_STREAM_INFRARED, 1, width, height, RS2_FORMAT_Y8, fps);
    config.enable_stream(RS2_STREAM_INFRARED, 2, width, height, RS2_FORMAT_Y8, fps);
    const auto candidate = config.resolve(pipeline).get_device();
    if (std::string(candidate.get_info(RS2_CAMERA_INFO_NAME)).find("D455") == std::string::npos) {
      throw std::runtime_error("selected device is not a D455");
    }
    const auto device = pipeline.start(config).get_device();
    std::vector<Sample> samples;
    samples.reserve(count);
    bool copy_verified = false;
    bool mapped_verified = false;
    int incomplete_sets = 0;
    int consecutive_incomplete = 0;
    Clock::time_point first, last;
    for (int i = -warmup; i < count;) {
      const auto frameset = pipeline.wait_for_frames(3000);
      const auto received = Clock::now();
      const Pair frames{frameset.get_infrared_frame(1), frameset.get_infrared_frame(2)};
      if (!frames[0] || !frames[1]) {
        if (++consecutive_incomplete >= fps) {
          throw std::runtime_error("SDK is not returning complete stereo pairs");
        }
        if (i >= 0) {++incomplete_sets;}
        continue;
      }
      consecutive_incomplete = 0;
      for (const auto & frame : frames) {
        if (frame.get_profile().format() != RS2_FORMAT_Y8 ||
          frame.get_width() != width || frame.get_height() != height ||
          frame.get_stride_in_bytes() != width || frame.get_data_size() != image_bytes)
        {
          throw std::runtime_error("expected a complete, tightly packed stereo Y8 pair");
        }
      }
      Sample sample{};
      sample.frame_numbers = {frames[0].get_frame_number(), frames[1].get_frame_number()};
      sample.copy_first = !compare || i % 2 == 0;
      // In interleaved mode, run one path per pair with a repeating ABBA schedule.
      const bool run_copy = !interleaved || i % 4 == 0 || (i + 1) % 4 == 0;
      if (compare || !run_copy) {
        sample.available.emplace();
      }
      try {
        if (sample.available && !sample.copy_first) {
          sample.mapped = bench.mapped(frames, *sample.available);
        }
        if (run_copy) {
          sample.copy = bench.copy(frames);
        }
        if (sample.available && sample.copy_first) {
          sample.mapped = bench.mapped(frames, *sample.available);
        }
      } catch (...) {
        bench.drain();
        throw;
      }
      if (sample.copy && !copy_verified) {
        bench.verify_output(frames, false);
        copy_verified = true;
      }
      if (sample.mapped && !mapped_verified) {
        bench.verify_output(frames, true);
        mapped_verified = true;
      }
      if (i >= 0) {
        if (i == 0) {first = received;}
        last = received;
        samples.push_back(sample);
      }
      ++i;
    }
    pipeline.stop();
    json rows = json::array();
    for (const auto & sample : samples) {
      rows.push_back({{"frame_numbers", sample.frame_numbers}, {"copy", timings(sample.copy)},
        {"mapped", timings(sample.mapped)},
        {"mapped_available", sample.available ? json(*sample.available) : json(nullptr)},
        {"copy_first", interleaved ? json(nullptr) : json(sample.copy_first)}});
    }
    const auto * sdk_mode = std::getenv("ATD_REALSENSE_CUDA_MODE");
    std::cout << json{
      {"schema_version", 1}, {"path", mode}, {"gpu", gpu.name}, {"serial", argv[1]},
      {"firmware", device.get_info(RS2_CAMERA_INFO_FIRMWARE_VERSION)},
      {"usb_type", device.get_info(RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR)},
      {"sdk_cuda_mode", sdk_mode ? sdk_mode : "unknown"},
      {"cuda_driver_version", cuda_driver}, {"cuda_runtime_version", cuda_runtime},
      {"sdk_api_version", RS2_API_VERSION}, {"warmup_pairs", warmup}, {"requested_pairs", count},
      {"profile", {{"format", "Y8"}, {"width", width}, {"height", height}, {"fps", fps}}},
      {"payload_bytes_per_pair", pair_bytes}, {"copy_verified", copy_verified},
      {"mapped_verified", mapped_verified},
      {"sdk_incomplete_framesets", incomplete_sets},
      {"arrival_span_seconds", std::chrono::duration<double>(last - first).count()},
      {"samples", std::move(rows)}}.dump() << '\n';
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "D455 CUDA benchmark: " << error.what() << '\n';
    return 1;
  }
}
