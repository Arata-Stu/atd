#pragma once

#include <cstdint>
#include <memory>

#include "builtin_interfaces/msg/time.hpp"
#include "rclcpp/message_info.hpp"

namespace rclcpp {class Node;}

namespace atd_monitoring
{
struct Channel;

// Record only timestamps, byte counts and IPC evidence. Never retain the
// message or its buffers. Scope must end inside the originating callback.
class Scope
{
public:
  Scope(const Scope &) = delete;
  Scope & operator=(const Scope &) = delete;
  ~Scope() {if (channel_) {finish();}}

private:
  friend class Metric;
  Scope() noexcept = default;
  Scope(Channel * channel, int64_t stamp, bool intra, uint64_t bytes, int64_t source = 0) noexcept;
  void finish() noexcept;
  Channel * channel_{};
  int64_t start_ns_, age_ns_, delivery_ns_{-1};
  bool intra_;
  uint64_t bytes_;
};

class Metric
{
public:
  Metric() = default;
  Scope receive(
    const builtin_interfaces::msg::Time & stamp, const rclcpp::MessageInfo & info,
    uint64_t bytes = 0, bool valid = true) const noexcept
  {
    if (!channel_) {return Scope();}
    const auto & metadata = info.get_rmw_message_info();
    return Scope(channel_, valid ? ns(stamp) : 0, metadata.from_intra_process,
      bytes, metadata.from_intra_process ? 0 : metadata.source_timestamp);
  }
  Scope start(
    const builtin_interfaces::msg::Time & stamp = builtin_interfaces::msg::Time{}, bool valid = true,
    uint64_t bytes = 0) const noexcept
  {
    if (!channel_) {return Scope();}
    return Scope(channel_, valid ? ns(stamp) : 0, false, bytes);
  }
  // Duration reported by an external processor, sampled at receipt.
  void duration_seconds(double seconds) const noexcept;
  void output(int64_t stamp_ns) const noexcept;

private:
  friend class Monitor;
  explicit Metric(Channel * channel) : channel_(channel) {}
  static int64_t ns(const builtin_interfaces::msg::Time & stamp)
  {
    return stamp.nanosec < 1000000000U ?
      int64_t(stamp.sec) * 1000000000 + stamp.nanosec : 0;
  }
  Channel * channel_{};
};

// Register all metrics at node construction. The disabled path has no
// publisher, worker, clock reads, or per-callback allocation.
class Monitor
{
public:
  static bool enabled() noexcept;
  explicit Monitor(rclcpp::Node & node) noexcept;
  ~Monitor();
  Metric add(const char * name, const char * kind, const char * topic = "") noexcept;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace atd_monitoring
