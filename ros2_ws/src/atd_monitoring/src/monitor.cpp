#include "atd_monitoring/monitor.hpp"
#include "core.hpp"

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <unistd.h>

#include <nlohmann/json.hpp>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace atd_monitoring
{
using Json = nlohmann::json;
using Message = std_msgs::msg::String;

namespace
{
int64_t steady_ns() noexcept
{
  using namespace std::chrono;
  return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

Json read_limits()
{
  const auto * raw = std::getenv("ATD_MONITORING_LIMITS");
  if (!raw || !*raw) {return nullptr;}
  try {
    auto doc = Json::parse(raw, nullptr, false);
    if (doc.is_object()) {return doc;}
  } catch (const std::exception &) {
    // Limits are optional. Keep publishing measurements even on decode errors.
  }
  return nullptr;
}

Json stats(detail::Series & data, const Json & limits, const char * key)
{
  if (data.values.empty()) {return nullptr;}
  data.sort();
  Json result = {{"count", data.values.size()}, {"last", data.last}, {"mean", data.mean},
    {"stddev", data.stddev()}, {"min", data.values.front()}, {"max", data.values.back()},
    {"p50", data.percentile(50)}, {"p95", data.percentile(95)}, {"p99", data.percentile(99)}};
  if (key && limits.contains(key) && limits.at(key).is_number()) {
    const auto limit = limits.at(key).get<double>();
    if (std::isfinite(limit) && limit > 0) {
      result["limit_ms"] = limit;
      result["exceeded"] = data.exceeded(limit);
    }
  }
  return result;
}
}  // namespace

struct Channel
{
  Channel(const char * name, const char * kind, const char * topic, rclcpp::Clock::SharedPtr clock)
  : name(name), kind(kind), topic(topic), clock(std::move(clock)) {}

  int64_t age(int64_t stamp) const noexcept
  {
    if (stamp <= 0) {return -1;}
    try {
      return detail::age(clock->now().nanoseconds(), stamp);
    } catch (...) {
      return -1;
    }
  }

  Json drain(double seconds, const Json & limits)
  {
    detail::Window window;
    const auto dropped = ring.drain([&](const auto & s) {window.add(s, previous);});
    Json row = {{"name", name}, {"kind", kind}, {"topic", topic}, {"dropped", dropped},
      {"count", window.count}, {"hz", window.count / seconds},
      {"age_ms", stats(window.age, limits, "age_p99_ms")},
      {"duration_ms", stats(window.duration, limits, "duration_p99_ms")},
      {"period_ms", stats(window.period, limits, nullptr)},
      {"delivery_ms", stats(window.delivery, limits, "delivery_p99_ms")},
      {"ipc", nullptr}, {"dds", nullptr}, {"payload_bps", nullptr}};
    if (kind == "receive") {
      row["ipc"] = window.ipc;
      row["dds"] = window.count - window.ipc;
    }
    if (window.bytes) {row["payload_bps"] = window.bytes / seconds;}
    return row;
  }

  std::string name, kind, topic;
  rclcpp::Clock::SharedPtr clock;
  detail::Ring<2048> ring;
  int64_t previous{};
};

Scope::Scope(Channel * channel, int64_t stamp, bool intra, uint64_t bytes, int64_t source) noexcept
: channel_(channel), intra_(intra), bytes_(bytes)
{
  if (source > 0) {
    using namespace std::chrono;
    const auto wall = duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
    delivery_ns_ = detail::delivery(wall, source, intra);
  }
  age_ns_ = channel_->age(stamp);
  start_ns_ = steady_ns();
}

void Scope::finish() noexcept
{
  channel_->ring.push({start_ns_, age_ns_, steady_ns() - start_ns_, bytes_, intra_, delivery_ns_});
}

void Metric::duration_seconds(double seconds) const noexcept
{
  if (channel_ && std::isfinite(seconds) && seconds >= 0 && seconds < 9e9) {
    channel_->ring.push({steady_ns(), -1, static_cast<int64_t>(seconds * 1e9)});
  }
}

void Metric::output(int64_t stamp_ns) const noexcept
{
  if (channel_) {channel_->ring.push({steady_ns(), channel_->age(stamp_ns)});}
}

namespace
{
struct Source
{
  explicit Source(rclcpp::Node & node)
  : name(node.get_fully_qualified_name()), clock(node.get_clock())
  {
    if (const auto * id = std::getenv("ATD_MONITORING_SESSION")) {session = id;}
    rclcpp::PublisherOptions options;
    options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    publisher = node.create_publisher<Message>(
      "/atd/monitoring/metrics", rclcpp::QoS(1).best_effort(), options);
  }

  void publish(const Json & limits)
  {
    const auto now = steady_ns();
    const double seconds = (now - start) * 1e-9;
    if (seconds < .25 || channels.empty()) {return;}
    start = now;
    Json data = Json::array();
    const Json empty;
    for (const auto & channel : channels) {
      const auto it = limits.find(channel->name);
      data.push_back(channel->drain(seconds, it == limits.end() ? empty : *it));
    }
    Message msg;
    msg.data = Json{{"node", name}, {"pid", ::getpid()}, {"session", session},
      {"seq", ++seq}, {"steady_ns", now}, {"window_ms", seconds * 1000.}, {"metrics", std::move(data)}}.dump();
    publisher->publish(msg);
  }

  std::string name, session;
  rclcpp::Clock::SharedPtr clock;
  rclcpp::Publisher<Message>::SharedPtr publisher;
  std::vector<std::unique_ptr<Channel>> channels;
  uint64_t seq{};
  int64_t start{steady_ns()};
};

// One thread per component container, even with isolated executors. Only node
// construction and teardown share this mutex. Producers write directly to rings.
struct Worker
{
  Worker() : thread([this]() {run();}) {}
  ~Worker()
  {
    {
      std::lock_guard<std::mutex> lock(mutex);
      stopping = true;
    }
    condition.notify_one();
    thread.join();
  }

  void run()
  {
    using namespace std::chrono;
    const auto limits = read_limits();
    auto deadline = steady_clock::now() + seconds(1);
    std::unique_lock<std::mutex> lock(mutex);
    while (!condition.wait_until(lock, deadline, [this]() {return stopping;})) {
      for (auto * source : sources) {
        try {
          source->publish(limits);
        } catch (const std::exception & error) {
          RCLCPP_WARN_ONCE(rclcpp::get_logger("atd_monitoring"), "監視情報の配信失敗 %s", error.what());
        }
      }
      // Do not publish a burst of short windows after a delayed wakeup.
      const auto now = steady_clock::now();
      deadline += duration_cast<seconds>(now - deadline) + seconds(1);
    }
  }

  static std::shared_ptr<Worker> get()
  {
    static std::mutex guard;
    static std::weak_ptr<Worker> current;
    std::lock_guard<std::mutex> lock(guard);
    auto worker = current.lock();
    if (!worker) {
      worker = std::make_shared<Worker>();
      current = worker;
    }
    return worker;
  }

  std::mutex mutex;
  std::condition_variable condition;
  bool stopping{false};
  std::vector<Source *> sources;
  std::thread thread;
};
}  // namespace

struct Monitor::Impl
{
  explicit Impl(rclcpp::Node & node) : source(node), worker(Worker::get())
  {
    std::lock_guard<std::mutex> lock(worker->mutex);
    worker->sources.push_back(&source);
  }

  ~Impl()
  {
    std::lock_guard<std::mutex> lock(worker->mutex);
    auto & entries = worker->sources;
    entries.erase(std::find(entries.begin(), entries.end(), &source));
  }

  Source source;
  std::shared_ptr<Worker> worker;
};

bool Monitor::enabled() noexcept
{
  const auto * value = std::getenv("ATD_MONITORING");
  const std::string_view mode = value ? value : "";
  return mode == "light" || mode == "diagnostic" || mode == "trace";
}

Monitor::Monitor(rclcpp::Node & node) noexcept
{
  if (!enabled()) {return;}
  try {
    impl_ = std::make_unique<Impl>(node);
  } catch (const std::exception & error) {
    RCLCPP_WARN(node.get_logger(), "性能監視を開始できません %s", error.what());
  }
}

Monitor::~Monitor() = default;

Metric Monitor::add(const char * name, const char * kind, const char * topic) noexcept
{
  if (!impl_) {return {};}
  try {
    std::lock_guard<std::mutex> lock(impl_->worker->mutex);
    auto & source = impl_->source;
    auto & channel = source.channels.emplace_back(
      std::make_unique<Channel>(name, kind, topic, source.clock));
    return Metric(channel.get());
  } catch (const std::exception & error) {
    RCLCPP_WARN(rclcpp::get_logger("atd_monitoring"), "%s の計測を開始できません %s", name, error.what());
    return {};
  }
}
}  // namespace atd_monitoring
