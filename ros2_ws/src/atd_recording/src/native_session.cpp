#include "atd_recording/native_session.hpp"
#include "atd_monitoring/monitor.hpp"
#include "atd_recording/core.hpp"
#include "atd_recording/file_checks.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <exception>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <optional>
#include <thread>

#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/utilities.hpp"
#include "rosbag2_cpp/writer.hpp"
#include "rosbag2_storage/metadata_io.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "rosbag2_transport/recorder.hpp"

namespace atd_recording
{
namespace
{
constexpr char kInfra1ImageTopic[] = "/camera/camera/infra1/image_rect_raw";
constexpr char kInfra2ImageTopic[] = "/camera/camera/infra2/image_rect_raw";

class Recorder : public rosbag2_transport::Recorder
{
public:
  using rosbag2_transport::Recorder::Recorder;
  std::string active_uri() {return get_storage_options().uri;}
};

class StereoCountingWriter : public rosbag2_cpp::writers::SequentialWriter
{
public:
  explicit StereoCountingWriter(bool trace) : trace_(trace) {}

  void monitor(atd_monitoring::Monitor & monitor)
  {
    left_ = monitor.add("recorder_infra1", "process", kInfra1ImageTopic);
    right_ = monitor.add("recorder_infra2", "process", kInfra2ImageTopic);
  }

  void write(std::shared_ptr<const rosbag2_storage::SerializedBagMessage> message) override
  {
    // The existing recorder subscription reaches this before SequentialWriter queues the message.
    if (message && (message->topic_name == kInfra1ImageTopic || message->topic_name == kInfra2ImageTopic)) {
      const bool left = message->topic_name == kInfra1ImageTopic;
      if (trace_) {(left ? infra1_ : infra2_).push_back(message->recv_timestamp);}
      // Serialized bytes already supplied by rosbag2. Write may only enqueue in cache.
      const auto bytes = message->serialized_data ? message->serialized_data->buffer_length : 0;
      auto scope = (left ? left_ : right_).start({}, false, bytes);
      return SequentialWriter::write(std::move(message));
    }
    SequentialWriter::write(std::move(message));
  }

  // Called after the recorder executor has stopped. Do not write a per-frame log during capture.
  void save(const std::filesystem::path & bag) const
  {
    const auto target = bag / "stereo_recorder_receives.tsv";
    const auto temporary = bag / "stereo_recorder_receives.tsv.partial";
    std::ofstream output;
    output.exceptions(std::ios::badbit | std::ios::failbit);
    output.open(temporary);
    output << "stream\trecv_ns\n";
    for (const auto stamp : infra1_) {output << "infra1\t" << stamp << '\n';}
    for (const auto stamp : infra2_) {output << "infra2\t" << stamp << '\n';}
    output.close();
    std::filesystem::rename(temporary, target);
  }

private:
  bool trace_;
  atd_monitoring::Metric left_, right_;
  std::vector<int64_t> infra1_, infra2_;
};

}  // namespace

class NativeSession::Impl
{
public:
  Impl(const Options & options, std::string path, const std::string & instance,
    rclcpp::Context::SharedPtr context) : path_(std::move(path)), context_(context)
  {
    rosbag2_storage::StorageOptions storage;
    storage.uri = path_;
    storage.storage_id = "mcap";
    storage.max_cache_size = options.cache_bytes;
    rosbag2_transport::RecordOptions record;
    record.topics = options.topics;
    record.all_topics = false;
    record.start_paused = false;
    record.use_sim_time = false;
    record.disable_keyboard_controls = true;
    for (const auto & topic : options.best_effort) {
      const bool stereo_ir = topic == kInfra1ImageTopic || topic == kInfra2ImageTopic;
      const auto depth = stereo_ir ? options.stereo_ir_queue_depth : 10;
      auto qos = rclcpp::QoS(depth).durability_volatile();
      if (stereo_ir && options.stereo_ir_reliable) {
        qos.reliable();
      } else {
        qos.best_effort();
      }
      record.topic_qos_profile_overrides.emplace(topic, qos);
    }
    for (const auto & topic : options.transient_local) {
      record.topic_qos_profile_overrides.insert_or_assign(topic,
        rclcpp::QoS(100).reliable().transient_local());
    }
    StereoCountingWriter * stereo = nullptr;
    const bool measure_stereo = atd_monitoring::Monitor::enabled() &&
      std::find(options.topics.begin(), options.topics.end(), kInfra1ImageTopic) != options.topics.end();
    if (options.trace_stereo_receives || measure_stereo) {
      auto writer = std::make_unique<StereoCountingWriter>(options.trace_stereo_receives);
      stereo = writer.get();  // Owned by writer_.
      if (options.trace_stereo_receives) {stereo_trace_ = stereo;}
      writer_ = std::make_shared<rosbag2_cpp::Writer>(std::move(writer));
    } else {
      writer_ = std::make_shared<rosbag2_cpp::Writer>();
    }
    rclcpp::NodeOptions node_options;
    node_options.context(context).use_global_arguments(false).start_parameter_services(false);
    node_options.arguments({"--ros-args", "-r", "__ns:=/atd_recording_internal/s" + instance});
    // This overload does NOT record in the constructor. Public record() has no bool return.
    recorder_ = std::make_shared<Recorder>(writer_, storage, record, "native_recorder", node_options);
    if (measure_stereo) {stereo->monitor(monitor_.emplace(*recorder_));}
    recorder_->set_on_start_recording_callback([this]() {started_.store(true);});
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    executor_->add_node(recorder_);
  }
  ~Impl() {try {close();} catch (...) {}}
  void start()
  {
    spin_thread_ = std::thread([this]() {
        // Lyrical cancel() before spin() is not persistent. A separate stop flag
        // and bounded spin_once avoid a startup/open-failure -> join deadlock.
        try {
          while (!stop_spin_.load() && rclcpp::ok(context_)) {
            executor_->spin_once(std::chrono::milliseconds(100));
          }
        }
        catch (const std::exception & error) {std::lock_guard lock(error_mutex_); spin_error_ = error.what();}
        catch (...) {std::lock_guard lock(error_mutex_); spin_error_ = "recorder executor failed";}
        spin_exited_.store(true);
      });
    recorder_->record(path_);
    if (!started_.load()) {throw std::runtime_error("Recorder returned without start callback");}
    if (recorder_->active_uri() != path_) {throw std::runtime_error("Recorder changed requested bag path");}
  }
  void close()
  {
    if (closed_) {return;}
    closed_ = true;
    std::exception_ptr failure;
    try {recorder_->stop();} catch (...) {failure = std::current_exception();}
    // record() can throw after writer.open but before in_recording_ becomes true;
    // Recorder.stop() is then a no-op. Keep and close the underlying writer too.
    try {writer_->close();} catch (...) {if (!failure) {failure = std::current_exception();}}
    // If close threw after clearing the writer's open flag, let Recorder clear its state.
    try {recorder_->stop();} catch (...) {if (!failure) {failure = std::current_exception();}}
    stop_spin_.store(true);
    try {executor_->cancel();} catch (...) {if (!failure) {failure = std::current_exception();}}
    if (spin_thread_.joinable()) {spin_thread_.join();}
    try {executor_->remove_node(recorder_);} catch (...) {if (!failure) {failure = std::current_exception();}}
    if (stereo_trace_ && started_.load()) {
      try {stereo_trace_->save(path_);}
      catch (const std::exception & error) {
        RCLCPP_WARN(recorder_->get_logger(), "Cannot save stereo receive trace: %s", error.what());
      }
    }
    if (failure) {std::rethrow_exception(failure);}
  }
  std::string health() const
  {
    std::lock_guard lock(error_mutex_);
    return !spin_error_.empty() ? spin_error_ : spin_exited_.load() ? "recorder executor stopped" : "";
  }
private:
  std::string path_;
  rclcpp::Context::SharedPtr context_;
  std::shared_ptr<rosbag2_cpp::Writer> writer_;
  StereoCountingWriter * stereo_trace_{};
  std::shared_ptr<Recorder> recorder_;
  std::optional<atd_monitoring::Monitor> monitor_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
  std::atomic_bool started_{false}, spin_exited_{false}, stop_spin_{false};
  mutable std::mutex error_mutex_;
  std::string spin_error_;
  bool closed_{};
};

NativeSession::NativeSession(const Options & options, const std::string & path,
  const std::string & instance, rclcpp::Context::SharedPtr context)
: impl_(std::make_unique<Impl>(options, path, instance, std::move(context))) {}
NativeSession::~NativeSession() = default;
void NativeSession::start() {impl_->start();}
void NativeSession::close() {impl_->close();}
std::string NativeSession::health() const {return impl_->health();}

ClosedBag check_closed_bag(const std::string & path, const Options & options)
{
  ClosedBag result;
  rosbag2_storage::MetadataIo reader;
  if (!reader.metadata_file_exists(path)) {result.reason = "metadata_missing"; return result;}
  rosbag2_storage::BagMetadata metadata;
  try {metadata = reader.read_metadata(path);} catch (...) {result.reason = "metadata_invalid"; return result;}
  result.message_count = metadata.message_count;
  result.have_count = true;
  const auto files = check_mcap_files(path, metadata.relative_file_paths);
  if (!files.reason.empty()) {result.reason = files.reason; return result;}
  result.size_bytes = files.size_bytes;
  result.have_size = true;
  Metadata summary{metadata.storage_identifier, metadata.message_count, {}};
  for (const auto & topic : metadata.topics_with_message_count) {
    summary.topics.push_back({topic.topic_metadata.name, topic.topic_metadata.type, topic.message_count});
  }
  result.reason = validate_metadata(summary, options.topics, options.required);
  result.success = result.reason.empty();
  if (result.success) {result.reason = "recording_completed";}
  return result;
}
}  // namespace atd_recording
