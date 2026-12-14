#include "atd_monitoring/monitor.hpp"
#include "atd_vehicle_interface/calibration.hpp"
#include "atd_vehicle_interface/serial.hpp"
#include "telemetry_quality.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>

#include <yaml-cpp/yaml.h>

#include "atd_interfaces/msg/pico_telemetry.hpp"
#include "atd_interfaces/srv/pico_settings.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "std_msgs/msg/string.hpp"

namespace atd_vehicle_interface
{
namespace
{
double steady_now()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

// CDC1 だけを所有。走行指令や CDC0 の生データは扱わない。
class PicoNode : public rclcpp::Node
{
  using Settings = atd_interfaces::srv::PicoSettings;
  using Header = std::shared_ptr<rmw_request_id_t>;
public:
  explicit PicoNode(const rclcpp::NodeOptions & options)
  : Node("atd_vehicle_interface", options)
  {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    serial_filter_ = declare_parameter<std::string>("serial", "", fixed);
    path_filter_ = declare_parameter<std::string>("sensor_path", "", fixed);
    sysfs_ = declare_parameter<std::string>("sysfs_dir", "/sys/class/tty", fixed);
    dev_ = declare_parameter<std::string>("device_dir", "/dev", fixed);
    timeout_ = declare_parameter<double>("telemetry_timeout_s", 0.3, fixed);
    const auto telemetry_depth = declare_parameter<int>("telemetry_qos_depth", 50, fixed);
    const int scan_ms = declare_parameter<int>("scan_period_ms", 1000, fixed);
    if (!std::isfinite(timeout_) || timeout_ < 0.05 || timeout_ > 5.0 || scan_ms < 100 || scan_ms > 10000) {
      throw std::invalid_argument("telemetry_timeout_s: .05..5, scan_period_ms: 100..10000");
    }
    if (telemetry_depth < 1 || telemetry_depth > 100) {
      throw std::invalid_argument("telemetry_qos_depth: 1..100");
    }
    boot_id_ = std::to_string(std::chrono::system_clock::now().time_since_epoch().count()) + "-" + std::to_string(::getpid());
    telemetry_pub_ = create_publisher<atd_interfaces::msg::PicoTelemetry>(
      "vehicle/pico/telemetry", rclcpp::QoS(static_cast<std::size_t>(telemetry_depth)).reliable());
    telemetry_metric_ = monitor_.add("pico_telemetry", "publish", telemetry_pub_->get_topic_name());
    status_pub_ = create_publisher<std_msgs::msg::String>("vehicle/pico/status", rclcpp::QoS(1).reliable());
    // 同一の mutually exclusive group 内で受理し、poll から応答する。受信処理は止めない。
    settings_service_ = create_service<Settings>("vehicle/pico/settings",
      [this](Header header, std::shared_ptr<Settings::Request> request) {
        change_settings(header, *request);
      });
    // Poll faster than the 10 ms board interval to limit batching at the host timestamp.
    io_timer_ = create_wall_timer(std::chrono::milliseconds(5), [this]() {poll();});
    scan_timer_ = create_wall_timer(std::chrono::milliseconds(scan_ms), [this]() {scan();});
    status_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {status();});
    scan();
    status();
  }

private:
  atd_monitoring::Monitor monitor_{*this};
  atd_monitoring::Metric telemetry_metric_;

  std::string session() const {return boot_id_ + ":" + std::to_string(epoch_);}
  void respond(const Header & header, const std::string & error)
  {
    if (!header) {return;}
    Settings::Response response;
    response.success = error.empty() && calibration_.has_value();
    response.message = response.success ? "Pico の設定を確認しました" : error;
    if (response.success) {
      response.revision = calibration_->revision;
      response.generation = calibration_->generation;
      response.dirty = calibration_->dirty;
      response.values = calibration_->values;
    }
    try {
      settings_service_->send_response(*header, response);
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "Pico settings service: %s", e.what());
    }
  }

  void write_config(const std::string & frame)
  {
    if (serial_.write(frame.data(), frame.size()) != static_cast<ssize_t>(frame.size())) {
      throw std::runtime_error("Pico 校正要求の送信に失敗しました。結果は未確認です");
    }
  }

  void change_settings(const Header & header, const Settings::Request & req)
  {
    const double now = steady_now();
    if (pending_ || !calibration_ || !serial_.connected() || !stream_confirmed_ ||
      req.board_instance_id != session() || req.serial.empty() || req.serial != device_.serial ||
      req.revision != calibration_->revision || req.action == "get")
    {
      respond(header, "Pico の接続または設定が変わりました。状態を再取得してください");
      return;
    }
    if (polling_gap_expired(last_poll_, now) || !progress_.fresh(now, timeout_) ||
      !can_calibrate(progress_.last()))
    {
      respond(header, "走行用電源を切り、BEC が 1 V 未満になるまで待ってください");
      return;
    }
    try {
      const auto frame = calibration_request(++transaction_, req.action, req.revision, req.values);
      pending_ = header;
      deadline_ = now + 1.;
      write_config(frame);
    } catch (const std::invalid_argument & e) {
      respond(header, e.what());
    } catch (const std::exception & e) {
      last_error_ = e.what();
      disconnect("serial_error");
    }
  }

  void receive_config(std::string_view line)
  {
    const auto reply = parse_calibration_reply(line);
    if (!reply || !deadline_ || reply->id != transaction_) {++rejected_; return;}
    deadline_ = 0.;
    if (!reply->error.empty()) {
      calibration_.reset();
      respond(pending_, "Pico が校正要求を拒否しました (" + reply->error + ")");
      retry_at_ = steady_now() + .25;
      if (pending_) {
        pending_.reset();
        write_config("INFO\r\n");
      }
    } else if (pending_ && !acknowledged_) {
      // 変更を再送しない。別の GET で revision・保存世代・全設定値を再確認する。
      if (!calibration_ || reply->state.revision != calibration_->revision + uint32_t(1)) {
        throw std::runtime_error("Pico 校正の版が一致しません");
      }
      acknowledged_ = reply->state;
      calibration_.reset();
      write_config("INFO\r\n" + calibration_request(++transaction_, "get"));
      deadline_ = steady_now() + .5;
      return;
    } else {
      if (acknowledged_ && *acknowledged_ != reply->state) {
        throw std::runtime_error("Pico 校正の読戻しが一致しません");
      }
      calibration_ = reply->state;
      const auto & v = calibration_->values;
      settings_->receiver_raw = std::array<int, 6>{v[0], v[1], v[2], v[3], v[4], v[5]};
      settings_->servo_neutral_us = v[9];
      settings_->pwm_limits = std::array<int, 4>{v[8], v[10], v[11], v[12]};
      respond(pending_, "");
    }
    pending_.reset();
    acknowledged_.reset();
  }

  void disconnect(const std::string & reason)
  {
    serial_.close();
    respond(pending_, "Pico の応答を確認できません。再接続後に設定を再取得してください");
    pending_.reset();
    calibration_.reset();
    acknowledged_.reset();
    flash_state_.clear();
    deadline_ = retry_at_ = 0.;
    progress_ = Progress{};
    quality_.reset();
    discarded_total_ += lines_.discarded();
    lines_ = Lines{};
    info_seen_ = false;
    settings_.reset();
    stream_confirmed_ = false;
    reason_ = reason;
  }

  void scan()
  {
    if (serial_.connected()) {return;}
    try {
      const auto devices = discover(sysfs_, dev_, serial_filter_, path_filter_);
      if (devices.size() != 1) {
        device_ = {};
        reason_ = devices.empty() ? "waiting_for_device" : "multiple_devices";
        return;
      }
      device_ = devices.front();
      serial_.open(device_.path);
      ++epoch_;
      connected_at_ = steady_now();
      last_poll_ = connected_at_;
      info_seen_ = false;
      stream_confirmed_ = false;
      reason_ = "awaiting_stream";
      serial_.request_stream();
    } catch (const std::exception & error) {
      disconnect("serial_error");
      last_error_ = error.what();
    }
  }

  void poll()
  {
    if (!serial_.connected()) {return;}
    const double now = steady_now();
    // transport timeout未満のexecutor停止でも、RC期限を超えるOS滞留は読み出さない。
    if (polling_gap_expired(last_poll_, now) ||
      (progress_.have() ? !progress_.fresh(now, timeout_) : now - connected_at_ > timeout_))
    {
      disconnect("telemetry_stale");
      return;
    }
    if (deadline_ && now >= deadline_) {
      disconnect("calibration_timeout");
      return;
    }
    last_poll_ = now;
    try {
      serial_.request_stream();
      std::array<char, 512> bytes{};
      for (size_t total = 0; total < 4096;) {
        const size_t count = serial_.read(bytes.data(), bytes.size());
        if (!count) {break;}
        total += count;
        lines_.feed(bytes.data(), count, [this](std::string_view line) {receive(line);});
      }
      if (stream_confirmed_ && settings_ && settings_->pwm_limits && !calibration_ &&
        !deadline_ && now >= retry_at_)
      {
        write_config(calibration_request(++transaction_, "get"));
        deadline_ = now + 1.;
      }
    } catch (const std::exception & error) {
      disconnect("serial_error");
      last_error_ = error.what();
    }
  }

  void receive(std::string_view line)
  {
    if (supported_telemetry_info(line)) {
      settings_ = parse_drive_settings(line);
      info_seen_ = settings_.has_value();
      if (!info_seen_) {throw std::runtime_error("invalid Pico drive settings");}
      constexpr std::string_view key = "; FLASH=";
      const auto at = line.find(key);
      if (at != line.npos) {
        const auto start = at + key.size();
        flash_state_ = line.substr(start, line.find(';', start) - start);
      }
      return;
    }
    if (info_seen_ && supported_telemetry_stream(line)) {
      stream_confirmed_ = true;
      return;
    }
    if (stream_confirmed_ && settings_ && settings_->pwm_limits && line.starts_with("JPC1,")) {
      receive_config(line);
      return;
    }
    const auto sample = parse_telemetry(line);
    if (!sample) {++malformed_; return;}
    // INFO/STREAMの応答より前のフレームは、前セッションの送信残りかもしれない。
    if (!stream_confirmed_) {++rejected_; return;}
    const double now = steady_now();
    const bool first_frame = !progress_.have();
    const auto result = progress_.accept(*sample, now);
    if (result == Progress::Result::rejected) {++rejected_; return;}
    if (first_frame) {++streams_started_;}
    if (result == Progress::Result::reset) {
      ++epoch_;
      ++board_resets_;
      if (settings_->pwm_limits) {throw std::runtime_error("Pico reset: reopen calibration session");}
      quality_.reset();
    }
    quality_.observe(sample->sequence, sample->board_us, now);
    stamp_ = this->now();
    last_error_.clear();
    const bool rc_valid = progress_.rc_valid(now, timeout_);
    reason_ = rc_valid ? "receiving" : "rc_unavailable";
    atd_interfaces::msg::PicoTelemetry message;
    message.header.stamp = stamp_;
    message.header.frame_id = "pico";
    message.instance_id = session();
    message.serial = device_.serial;
    message.sequence_number = sample->sequence;
    message.board_us = sample->board_us;
    message.sbus_age_ms = sample->sbus_age_ms;
    message.sbus_frames = sample->sbus_frames;
    message.sbus_lost_frames = sample->sbus_lost_frames;
    message.sbus_failsafe_frames = sample->sbus_failsafe_frames;
    message.uart_errors = sample->uart_errors;
    message.sbus_flags = sample->sbus_flags;
    message.channels = sample->channels;
    message.rpm_edges = sample->rpm_edges;
    message.rpm_last_us32 = sample->rpm_last_us32;
    message.rpm_period_us32 = sample->rpm_period_us32;
    message.rpm_period_recent = sample->rpm_period_recent;
    message.rpm_seen = sample->rpm_seen;
    message.vbec_mv = sample->vbec_mv;
    message.power_ready = sample->power_ready;
    message.sbus_fresh = sample->sbus_fresh;
    message.active_path = sample->active_path;
    message.fault_bits = sample->fault_bits;
    message.tx0_dropped = sample->tx0_dropped;
    message.tx1_dropped = sample->tx1_dropped;
    message.rx0_rejected = sample->rx0_rejected;
    message.rx1_rejected = sample->rx1_rejected;
    message.rc_valid = rc_valid;
    auto scope = telemetry_metric_.start(message.header.stamp);
    telemetry_pub_->publish(message);
  }

  void status()
  {
    const double now = steady_now();
    YAML::Node state;
    const bool streaming = serial_.connected() && progress_.fresh(now, timeout_);
    state["connected"] = serial_.connected();
    state["streaming"] = streaming;
    state["serial"] = device_.serial;
    state["serial"].SetTag("tag:yaml.org,2002:str");
    state["path"] = device_.path;
    state["instance_id"] = session();
    state["telemetry_timeout_s"] = timeout_;
    if (settings_) {
      state["authority_channel"] = settings_->authority_channel;
      state["servo_neutral_us"] = settings_->servo_neutral_us;
      if (settings_->receiver_raw) {
        for (int point : *settings_->receiver_raw) {state["receiver_raw"].push_back(point);}
      }
    }
    if (!flash_state_.empty()) {state["flash_state"] = flash_state_;}
    if (streaming && calibration_) {
      auto config = state["calibration"];
      config["revision"] = calibration_->revision;
      config["generation"] = calibration_->generation;
      config["dirty"] = calibration_->dirty;
      auto profile = config["profile"];
      profile["schema"] = "atd.receiver.v2";
      const auto & v = calibration_->values;
      for (size_t i = 0; i < 3; ++i) {
        profile["steering"].push_back(v[i]);
        profile["throttle"].push_back(v[i + 3]);
      }
      profile["steering_deadband"] = v[6];
      profile["throttle_deadband"] = v[7];
      profile["servo_min_us"] = v[8];
      profile["servo_neutral_us"] = v[9];
      profile["servo_max_us"] = v[10];
      profile["esc_min_us"] = v[11];
      profile["esc_max_us"] = v[12];
    }
    state["reason"] = serial_.connected() && progress_.have() && !progress_.rc_valid(now, timeout_) ? "rc_unavailable" : reason_;
    state["error"] = last_error_;
    state["malformed_frames"] = malformed_;
    state["rejected_frames"] = rejected_;
    state["discarded_lines"] = discarded_total_ + lines_.discarded();
    state["board_resets"] = board_resets_;
    const auto measured = quality_.summarize(now);
    auto link = state["usb_quality"];
    link["window_s"] = TelemetryQuality::window_s;
    link["reconnections"] = streams_started_ ? streams_started_ - 1 : 0;
    link["missing_total"] = measured.missing_total;
    if (streaming && measured.intervals) {
      link["missing_frames"] = measured.missing;
      link["loss_percent"] = 100.0 * measured.missing / (measured.intervals + measured.missing);
      if (measured.received_hz) {link["received_hz"] = *measured.received_hz;}
      link["board_p95_ms"] = measured.board_ms[0];
      link["board_max_ms"] = measured.board_ms[1];
      link["host_p95_ms"] = measured.host_ms[0];
      link["host_max_ms"] = measured.host_ms[1];
    }
    if (!serial_.connected() || !progress_.have()) {
      state["telemetry"] = YAML::Node(YAML::NodeType::Null);
    } else {
      const auto & sample = progress_.last();
      YAML::Node value;
      value["stamp"] = stamp_.seconds();
      value["age_s"] = std::max(0.0, now - progress_.received_at());
      value["stale"] = !progress_.fresh(now, timeout_);
      value["rc_valid"] = progress_.rc_valid(now, timeout_);
      if (const auto age = progress_.rc_age(now)) {value["rc_age_s"] = *age;}
      else {value["rc_age_s"] = YAML::Node(YAML::NodeType::Null);}
      value["instance_id"] = session();
      value["serial"] = device_.serial;
      value["serial"].SetTag("tag:yaml.org,2002:str");
      value["authority_channel"] = settings_->authority_channel;
      value["servo_neutral_us"] = settings_->servo_neutral_us;
      value["sequence"] = sample.sequence;
      value["board_us"] = sample.board_us;
      value["sbus_age_ms"] = sample.sbus_age_ms;
      value["sbus_frames"] = sample.sbus_frames;
      value["sbus_lost_frames"] = sample.sbus_lost_frames;
      value["sbus_failsafe_frames"] = sample.sbus_failsafe_frames;
      value["uart_errors"] = sample.uart_errors;
      // yaml-cpp は uint8_t を文字として出力する。bridge の raw 判定・電源判定は数値を使う。
      value["sbus_flags"] = static_cast<unsigned>(sample.sbus_flags);
      for (const auto channel : sample.channels) {value["channels"].push_back(channel);}
      value["rpm_edges"] = sample.rpm_edges;
      value["rpm_last_us32"] = sample.rpm_last_us32;
      value["rpm_period_us32"] = sample.rpm_period_us32;
      value["rpm_period_recent"] = sample.rpm_period_recent;
      value["rpm_seen"] = sample.rpm_seen;
      value["vbec_mv"] = sample.vbec_mv;
      value["power_ready"] = sample.power_ready;
      value["sbus_fresh"] = sample.sbus_fresh;
      value["active_path"] = static_cast<unsigned>(sample.active_path);
      value["fault_bits"] = sample.fault_bits;
      value["tx0_dropped"] = sample.tx0_dropped;
      value["tx1_dropped"] = sample.tx1_dropped;
      value["rx0_rejected"] = sample.rx0_rejected;
      value["rx1_rejected"] = sample.rx1_rejected;
      state["telemetry"] = value;
    }
    std_msgs::msg::String message;
    message.data = YAML::Dump(state);
    status_pub_->publish(message);
  }

  std::string serial_filter_, path_filter_, sysfs_, dev_, boot_id_, reason_{"waiting_for_device"}, last_error_;
  uint64_t epoch_{}, malformed_{}, rejected_{}, discarded_total_{}, board_resets_{};
  double timeout_{0.3}, connected_at_{}, last_poll_{};
  bool info_seen_{}, stream_confirmed_{};
  std::optional<DriveSettings> settings_;
  std::optional<Calibration> calibration_, acknowledged_;
  std::string flash_state_;
  uint32_t transaction_{};
  double deadline_{}, retry_at_{};
  Header pending_;
  rclcpp::Service<Settings>::SharedPtr settings_service_;
  Device device_;
  Serial serial_;
  Lines lines_;
  Progress progress_;
  TelemetryQuality quality_;
  uint64_t streams_started_{};
  rclcpp::Time stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<atd_interfaces::msg::PicoTelemetry>::SharedPtr telemetry_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr io_timer_, scan_timer_, status_timer_;
};
}  // namespace atd_vehicle_interface

RCLCPP_COMPONENTS_REGISTER_NODE(atd_vehicle_interface::PicoNode)
