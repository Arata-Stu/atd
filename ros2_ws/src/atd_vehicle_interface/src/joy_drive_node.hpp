#pragma once

#include "atd_monitoring/monitor.hpp"
#include "atd_vehicle_interface/joy_gate.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

#include "atd_interfaces/msg/drive_command.hpp"
#include "atd_interfaces/msg/joy_drive_status.hpp"
#include "rclcpp/rclcpp.hpp"

namespace atd_vehicle_interface
{
namespace
{
using namespace std::chrono_literals;
using Command = atd_interfaces::msg::DriveCommand;
using Status = atd_interfaces::msg::JoyDriveStatus;
using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
constexpr std::array<std::pair<const char *, const char *>, 4> sources{{
  {"teleop/drive_command", "atd_teleop_node"}, {"joy", "atd_joy_node"},
  {"joy/ready", "atd_joy_node"}, {"joy/status", "atd_joy_node"}}};
}  // namespace

template<typename Board>
class JoyDrive : public rclcpp::Node
{
public:
  explicit JoyDrive(const rclcpp::NodeOptions & options)
  : Node("atd_joy_drive", options)
  {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    port_ = declare_parameter<std::string>("port", "", fixed);
    serial_ = declare_parameter<std::string>("serial", "", fixed);
    receiverless_ = declare_parameter("receiverless", false, fixed);
    if (receiverless_) {expected_[0].first = "teleop/command";}
    gate_ = JoyGate(receiverless_);
    feedback_ = create_publisher<Status>("vehicle/joy_drive/status", rclcpp::QoS(1).best_effort());
    rclcpp::SubscriptionOptions verified_input;
    verified_input.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    command_ = create_subscription<Command>(expected_[0].first, 10,
      [this](Command::ConstSharedPtr cmd, const rclcpp::MessageInfo & info) {
        auto scope = joy_metric_.receive(cmd->header.stamp, info, 0, cmd->valid);
        const auto & gid = info.get_rmw_message_info().publisher_gid;
        if (!sources_ || !std::equal((*sources_)[0].begin(), (*sources_)[0].end(), gid.data)) {
          gate_.invalidate();
          return;
        }
        gate_.receive(*cmd, wall_ns(), steady_ns());
      }, verified_input);
    joy_metric_ = monitor_.add("joy_input", "receive", command_->get_topic_name());
    drive_metric_ = monitor_.add("joy_to_drive", "output");
    timer_ = create_wall_timer(20ms, [this]() {tick();});
  }

private:
  atd_monitoring::Monitor monitor_{*this};
  atd_monitoring::Metric joy_metric_, drive_metric_;

  using Endpoints = std::array<Gid, sources.size()>;

  std::optional<Endpoints> live_sources(int64_t now)
  {
    for (const auto & source : expected_) {
      const auto * topic = source.first;
      if (count_publishers(topic) != 1) {
        next_graph_ = 0;
        return std::nullopt;
      }
    }
    if (now < next_graph_) {return sources_;}
    Endpoints result{};
    for (size_t i = 0; i < expected_.size(); ++i) {
      const auto & [topic, name] = expected_[i];
      const auto endpoints = get_publishers_info_by_topic(topic);
      if (endpoints.size() != 1 || endpoints[0].node_name() != name ||
        endpoints[0].node_namespace() != get_namespace())
      {
        return std::nullopt;
      }
      result[i] = endpoints[0].endpoint_gid();
      if (std::none_of(result[i].begin(), result[i].end(), [](auto byte) {return byte != 0;})) {
        return std::nullopt;
      }
    }
    next_graph_ = now + 100000000;
    return result;
  }

  void close()
  {
    board_.close();
    session_.clear();
    sources_.reset();
    next_graph_ = 0;
    gate_ = JoyGate(receiverless_);
  }

  void report(std::string message)
  {
    if (message_ != message) {
      message_ = std::move(message);
      RCLCPP_INFO(get_logger(), "%s", message_.c_str());
    }
  }

  void update_drive()
  {
    const auto now = steady_ns(), wall = wall_ns();
    if (get_parameter("use_sim_time").as_bool() || wall < last_wall_) {
      close();
      last_wall_ = wall;
      report("実時間の Joy 入力を待機中");
      return;
    }
    last_wall_ = wall;
    try {
      if (!board_.connected()) {
        if (now < next_open_) {return;}
        board_.open(port_, serial_, receiverless_);
        session_ = session_id();
      }
      const auto sample = board_.poll();
      if (sample && sample->host) {
        auto verified = live_sources(now);
        if (verified != sources_) {
          gate_.stop(board_);
          gate_ = JoyGate(receiverless_);
          sources_ = std::move(verified);
        }
        if (!sources_) {
          report("Jetson の Joy・teleop 配信元を待機中");
          return;
        }
      }
      const auto reason = gate_.step(board_, sample, wall_ns(), steady_ns());
      if (gate_.dispatch_stamp) {drive_metric_.output(gate_.dispatch_stamp);}
      report(reason);
    } catch (const std::exception & error) {
      close();
      next_open_ = now + 1000000000;
      report(std::string("Pico CDC0 再接続待ち: ") + error.what());
    }
  }

  void tick()
  {
    update_drive();
    auto status = std::make_unique<Status>();
    status->header.frame_id = "pico";
    status->reason = message_;
    status->serial = board_.serial();
    status->session_id = session_;
    const auto & sample = board_.latest_report();
    if (sample) {
      const auto & data = sample->report;
      if (data.rc_mode > 65535) {
        status->reason = "Pico が報告した 操作権スイッチ 値が範囲外です";
      } else {
        status->header.stamp = rclcpp::Time(sample->stamp, RCL_SYSTEM_TIME);
        status->has_report = true;
        status->sequence_number = data.sequence;
        status->joy_active = gate_.active() && data.path == 2 && sample->host && !data.fault;
        status->rx_mode_us = data.rc_mode;
        status->selector = data.selector;
        status->active_path = data.path;
        status->fault_bits = data.fault;
        status->servo_us = data.servo;
        status->esc_us = data.esc;
      }
    } else if (board_.connected()) {
      status->reason = "Pico CDC0 の状態フレームを待機中";
    }
    const auto now = steady_ns();
    if (last_feedback_ && *last_feedback_ == *status && now < next_heartbeat_) {return;}
    last_feedback_ = *status;
    feedback_->publish(std::move(status));
    next_heartbeat_ = now + 1000000000;
  }

  Board board_;
  JoyGate gate_;
  std::array<std::pair<const char *, const char *>, sources.size()> expected_ = sources;
  bool receiverless_{};
  std::string port_, serial_, session_, message_;
  std::optional<Endpoints> sources_;
  std::optional<Status> last_feedback_;
  int64_t next_graph_{}, next_open_{}, last_wall_{}, next_heartbeat_{};
  rclcpp::Publisher<Status>::SharedPtr feedback_;
  rclcpp::Subscription<Command>::SharedPtr command_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace atd_vehicle_interface
