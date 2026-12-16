#pragma once

#include "atd_monitoring/monitor.hpp"
#include "auto_calibration.hpp"
#include "auto_gate.hpp"
#include "joy_modes.hpp"
#include "atd_control/pure_pursuit.hpp"
#include "atd_planning/live_line.hpp"
#include "atd_planning/verify_assets.hpp"

#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <type_traits>
#include <vector>

#include "atd_interfaces/msg/control_status.hpp"
#include "atd_interfaces/msg/joy_drive_mode.hpp"
#include "atd_interfaces/msg/localization_status.hpp"
#include "atd_interfaces/msg/speed_control_status.hpp"
#include "atd_interfaces/msg/tuned_control_status.hpp"
#include "atd_interfaces/msg/tuned_speed_control_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace atd_vehicle_interface
{
namespace detail
{
using namespace std::chrono_literals;
using Loc = atd_interfaces::msg::LocalizationStatus;
using Steer = atd_interfaces::msg::ControlStatus;
using Speed = atd_interfaces::msg::SpeedControlStatus;
using TunedSteer = atd_interfaces::msg::TunedControlStatus;
using TunedSpeed = atd_interfaces::msg::TunedSpeedControlStatus;
using String = std_msgs::msg::String;
using Mode = atd_interfaces::msg::JoyDriveMode;
using Json = nlohmann::json;
using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
using Sources = std::array<Gid, 4>;

struct Tuning
{
  std::string line;
  std::string snapshot;
  double cap{};
  atd_control::Lookahead lookahead;
  std::array<double, 3> gains{40., 8., 1.};
  bool operator==(const Tuning & other) const
  {
    return snapshot == other.snapshot && line == other.line && cap == other.cap && lookahead.minimum == other.lookahead.minimum &&
      lookahead.time == other.lookahead.time && lookahead.maximum == other.lookahead.maximum && gains == other.gains;
  }
};

template<typename Message>
Input input(const Message & message)
{
  Input msg;
  msg.frame = message.header.frame_id;
  const auto & stamp = message.header.stamp;
  msg.stamp = static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
  msg.stamp_valid = stamp.nanosec < 1000000000U;
  msg.map = message.map_id;
  msg.map_sha = message.map_sha256;
  msg.hdmap_sha = message.hdmap_sha256;
  msg.session = message.session_id;
  msg.epoch = message.epoch;
  msg.reason = message.reason;
  if constexpr(std::is_same_v<Message, Loc>) {
    msg.estimated = message.speed_mps;
    msg.state = message.state;
  } else {
    msg.line = message.line;
    msg.valid = message.valid;
    msg.validity = message.validity_s;
    if constexpr(std::is_same_v<Message, Steer>) {
      msg.has_steering = message.has_steering;
      msg.controller = message.controller;
      msg.angle = message.steering_rad;
    } else {
      msg.has_speeds = message.has_speeds;
      msg.estimated = message.estimated_speed_mps;
      msg.target = message.target_speed_mps;
      msg.normalized = message.normalized;
      msg.ff = msg.normalized ? message.feedforward_throttle : message.feedforward_raw;
      msg.output = msg.normalized ? message.calculated_throttle : message.calculated_raw;
      msg.run = message.calibration_run_id;
      msg.proposal = message.proposal_sha256;
    }
  }
  return msg;
}

inline Json optional_int(const std::optional<int> & value)
{
  return value ? Json(*value) : Json(nullptr);
}

template<typename Board>
Json telemetry(const AutoGate<AutoCalibration> & gate, const std::optional<Board> & board,
  const std::string & session, const std::string & reason, int64_t wall, int64_t steady,
  bool manual_active)
{
  Json pico, command, speed, stopped;
  if (board && board->latest_report()) {
    const auto & sample = *board->latest_report();
    const auto & report = sample.report;
    pico = {{"sequence", report.sequence}, {"selector", report.selector},
      {"active_path", report.path}, {"rx_mode_us", report.rc_mode}, {"servo_us", report.servo},
      {"esc_us", report.esc}, {"fault_bits", report.fault}, {"stamp_ns", sample.stamp}, {"serial", board->serial()}};
  }
  const auto braking = board && board->braking();
  const char * state = braking ? "braking" : manual_active ? "joy_manual" :
    gate.active ? "driving" : !gate.fault.empty() ? "latched_stop" :
    gate.requested ? "arming" : !pico.is_null() && pico.at("active_path") == 1 ? "propo" :
    !pico.is_null() ? "standby" : "disconnected";
  if (auto sample = board ? board->latest_command(wall, steady) : std::optional<BoardCommand>(); sample) {
    command = {{"stamp_ns", sample->stamp}, {"sequence", sample->sequence}, {"kind", sample->kind},
      {"steering", sample->steering}, {"throttle", sample->throttle},
      {"servo_us", optional_int(sample->servo)}, {"esc_us", optional_int(sample->esc)}};
  }
  if (const auto pair = gate.speeds.latest(wall, steady)) {
    speed = {{"stamp_ns", pair->stamp}, {"target_mps", pair->target}, {"estimated_mps", pair->estimated},
      {"validity_s", pair->ttl * 1e-9}, {"tracking_session_id", pair->session}, {"epoch", pair->epoch}};
    if (pair->limit) {
      const auto & limit = *pair->limit;
      speed["limit"] = {{"planned_mps", limit.planned}, {"cap_mps", limit.cap},
        {"target_limited", limit.planned > limit.cap}, {"forward_output_limited", limit.forward_output_limited}};
    }
  }
  if (gate.last_stop) {
    stopped = {{"stamp_ns", gate.last_stop->stamp}, {"reason", gate.last_stop->reason}};
    if (gate.last_stop->overspeed) {
      stopped["overspeed"] = {{"estimated_mps", *gate.last_stop->overspeed}, {"cap_mps", gate.speed_ceiling}};
    }
  }
  return {{"state", state}, {"reason", reason}, {"active", gate.active}, {"braking", braking}, {"pico", pico},
    {"map_id", gate.map_id}, {"line", gate.line}, {"max_speed_mps", gate.max_speed}, {"session_id", session},
    {"launch_speed_cap_mps", gate.speed_ceiling}, {"stamp_ns", wall},
    {"command", command}, {"speed", speed}, {"last_stop", stopped}};
}
}  // namespace detail

template<typename Board>
class AutoDrive : public rclcpp::Node
{
  using Tuning = detail::Tuning;
  using String = detail::String;
  using Gid = detail::Gid;
  using Json = detail::Json;

public:
  explicit AutoDrive(const rclcpp::NodeOptions & options)
  : Node("atd_auto_drive", options)
  {
    using namespace detail;
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    port_ = declare_parameter<std::string>("port", "", fixed);
    serial_ = declare_parameter<std::string>("serial", "", fixed);
    const auto path = declare_parameter<std::string>(
      "auto_calibration_path", "/data/results/runs/vehicle/auto_drive.yaml", fixed);
    const auto feedforward = declare_parameter<std::string>(
      "feedforward_path", "/data/results/runs/vehicle/throttle_feedforward.json", fixed);
    calibration_ = AutoCalibration::load(path, feedforward);
    tuning_enabled_ = declare_parameter("drive_tuning", false, fixed);
    map_id_ = declare_parameter<std::string>("map_id", "", fixed);
    rcl_interfaces::msg::ParameterDescriptor tune;
    tune.read_only = !tuning_enabled_;
    initial_line_ = declare_parameter<std::string>("line", "raceline", tune);
    if (tuning_enabled_) {
      const auto & overrides = get_node_parameters_interface()->get_parameter_overrides();
      const auto cap = overrides.find("max_speed_mps");
      rcl_interfaces::msg::FloatingPointRange limits;
      limits.from_value = calibration_->table.speeds.front();
      limits.to_value = cap == overrides.end() ? atd_control::kMapDriveDefaultSpeedMps : cap->second.get<double>();
      if (limits.from_value <= limits.to_value) {tune.floating_point_range.push_back(limits);}
    }
    ceiling_ = declare_parameter("max_speed_mps", atd_control::kMapDriveDefaultSpeedMps, tune);
    session_ = session_id();
    gate_.emplace(map_id_, initial_line_, ceiling_, *calibration_);
    if (tuning_enabled_) {
      configure_tuning(declare_parameter<std::string>("results_root", "/data/results", fixed));
    }
    publisher_ = create_publisher<String>("/vehicle/auto_drive/status", 10);
    loc_ = subscribe<Loc>(localization, "/localization/status");
    if (tuning_enabled_) {
      tuned_steer_ = subscribe<TunedSteer>(steering, "/control/tuned_steering");
      tuned_speed_ = subscribe<TunedSpeed>(speed, "/control/tuned_speed");
    } else {
      steer_ = subscribe<Steer>(steering, "/control/status");
      speed_ = subscribe<Speed>(speed, "/control/speed_status");
    }
    if (declare_parameter("joy_modes", false, fixed)) {
      modes_.emplace();
      rclcpp::SubscriptionOptions verified_input;
      verified_input.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      mode_sub_ = create_subscription<Mode>("/teleop/drive_mode", 10,
        [this](Mode::ConstSharedPtr message, const rclcpp::MessageInfo & info) {
          const auto & gid = info.get_rmw_message_info().publisher_gid;
          if (!mode_sources_ || !std::equal((*mode_sources_)[0].begin(), (*mode_sources_)[0].end(), gid.data)) {
            modes_->invalidate();
            return;
          }
          modes_->receive(*message, wall_ns(), steady_ns());
        }, verified_input);
    }
    drive_metric_ = monitor_.add("pose_to_drive", "output");
    timer_ = create_wall_timer(20ms, [this]() {tick();});
  }

private:
  atd_monitoring::Monitor monitor_{*this};
  atd_monitoring::Metric drive_metric_;

  template<typename Message>
  typename rclcpp::Subscription<Message>::SharedPtr subscribe(Kind kind, const char * topic)
  {
    rclcpp::SubscriptionOptions verified_input;
    verified_input.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    return create_subscription<Message>(topic, 10,
      [this, kind](typename Message::ConstSharedPtr message, const rclcpp::MessageInfo & info) {
        receive(kind, *message, info);
      }, verified_input);
  }

  void configure_tuning(const std::string & root)
  {
    tuning_.line = initial_line_;
    tuning_.cap = ceiling_;
    tuning_.lookahead.minimum = declare_parameter("min_lookahead_m", .35);
    tuning_.lookahead.time = declare_parameter("lookahead_time_s", .4);
    tuning_.lookahead.maximum = declare_parameter("max_lookahead_m", 1.5);
    tuning_.gains = {declare_parameter("speed_kp", 40.), declare_parameter("speed_ki", 8.),
      declare_parameter("speed_kd", 1.)};
    horizon_ = std::max(atd_planning::kDefaultHorizonM, tuning_.lookahead.maximum);
    auto assets = atd_planning::verify_assets(root, map_id_);
    identity_[0] = assets.at("identity").at("map_id").get<std::string>();
    identity_[1] = assets.at("identity").at("map_sha256").get<std::string>();
    identity_[2] = assets.at("identity").at("hdmap_sha256").get<std::string>();
    base_document_ = assets.at("doc");
    if (!declare_parameter<std::string>("live_line", "").empty()) {
      throw std::invalid_argument("ライブ編集は起動時に指定できません");
    }
    for (const auto line : atd_planning::lines) {
      try {
        const auto ref = atd_planning::reference_line(assets.at("doc"), std::string(line));
        if (ref.minimum_speed() >= calibration_->table.speeds.front()) {available_.emplace_back(line);}
      } catch (const std::exception &) {
        // Alternate lines may be absent.
      }
    }
    validate_tuning(tuning_);
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    declare_parameter("drive_session", session_, fixed, true);
    declare_parameter("available_lines", available_, fixed, true);
    declare_parameter("launch_speed_cap_mps", ceiling_, fixed, true);
    tuning_pub_ = create_publisher<String>("/vehicle/drive_tuning", rclcpp::QoS(1).reliable().transient_local());
    publish_tuning(tuning_);
    validation_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & args) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        try {
          validate_tuning(candidate(args));
        } catch (const std::exception & error) {
          result.successful = false;
          result.reason = error.what();
        }
        return result;
      });
    apply_ = add_post_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & args) {
        auto values = candidate(args);
        if (!(values == tuning_)) {publish_tuning(values);}
      });
  }

  const Json & document(const Tuning & cfg, const Json & edit) const
  {
    return edit.contains("document") && edit.at("kind") == cfg.line ? edit.at("document") : base_document_;
  }

  void validate_edit(const Tuning & cfg, const Json & edit, bool changing) const
  {
    const auto revision = edit.at("revision").get<std::string>();
    if (changing && (revision.size() != 32 || revision == revision_ || edit.at("expected") != revision_ ||
      edit.at("session") != session_ || edit.at("previous_line") != tuning_.line ||
      edit.at("map_id") != identity_[0] || edit.at("map_sha256") != identity_[1] ||
      edit.at("hdmap_sha256") != identity_[2]))
    {
      throw std::invalid_argument("地図・走行セッション・ライン版が変わりました。再取得してください");
    }
    if (edit.contains("document")) {
      const auto & doc = edit.at("document");
      const auto kind = edit.at("kind").get<std::string>();
      if (doc.at("closed") != base_document_.at("closed") ||
        doc.at("lines").at(kind).at("points").size() > 2000 ||
        atd_planning::reference_line(doc, kind).minimum_speed() < calibration_->table.speeds.front())
      {
        throw std::invalid_argument("ラインの開閉・点数・前進 FF 表の最低速度を確認してください");
      }
    }
    if (!pose_ || !fresh(wall_ns(), pose_stamp_, kMaxAgeNs)) {
      throw std::invalid_argument("新しい自己位置を取得してから反映してください");
    }
    const auto & q = pose_->pose.orientation;
    const auto & p = pose_->pose.position;
    if (!(std::abs(std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w)) - 1.) <= .001)) {
      throw std::invalid_argument("車体姿勢を確認できません");
    }
    const auto yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    atd_planning::check_join(
      atd_planning::reference_line(document(tuning_, active_edit_), tuning_.line),
      atd_planning::reference_line(document(cfg, edit), cfg.line),
      p.x, p.y, yaw, pose_->speed_mps, cfg.lookahead.maximum);
  }

  void validate_tuning(const Tuning & cfg) const
  {
    cfg.lookahead.validate();
    if (cfg.snapshot.size() > 524288) {throw std::invalid_argument("ライブ編集の容量上限を超えました");}
    const auto changing = cfg.snapshot != tuning_.snapshot;
    const auto parsed = changing ? Json::parse(cfg.snapshot) : Json{};
    const auto & edit = changing ? parsed : active_edit_;
    if (changing || (cfg.line != tuning_.line && edit.contains("document"))) {
      validate_edit(cfg, edit, changing);
    }
    if (&document(cfg, edit) == &base_document_ &&
      std::find(available_.begin(), available_.end(), cfg.line) == available_.end()) {
      throw std::invalid_argument("選択した地図に前進校正域で走行できるラインがありません");
    }
    if (!(0. < cfg.cap && cfg.cap <= ceiling_)) {
      throw std::invalid_argument("起動時の実車速度上限を超えています");
    }
    if (!calibration_->table.interpolate(cfg.cap)) {
      throw std::invalid_argument("速度上限を前進 FF 表の校正速度域に設定してください");
    }
    if (cfg.lookahead.maximum > horizon_) {
      throw std::invalid_argument("最大先読み距離が前方軌道長を超えています");
    }
    if (!std::all_of(cfg.gains.begin(), cfg.gains.end(), [](double gain) {
        return std::isfinite(gain) && gain >= 0.;
      }))
    {
      throw std::invalid_argument("速度 PID ゲインには 0 以上の有限値が必要です");
    }
  }

  Tuning candidate(const std::vector<rclcpp::Parameter> & parameters) const
  {
    auto values = tuning_;
    for (const auto & arg : parameters) {
      const auto & name = arg.get_name();
      if (name == "line") {values.line = arg.as_string();}
      else if (name == "live_line") {values.snapshot = arg.as_string();}
      else if (name == "max_speed_mps") {values.cap = arg.as_double();}
      else if (name == "min_lookahead_m") {values.lookahead.minimum = arg.as_double();}
      else if (name == "lookahead_time_s") {values.lookahead.time = arg.as_double();}
      else if (name == "max_lookahead_m") {values.lookahead.maximum = arg.as_double();}
      else if (name == "speed_kp") {values.gains[0] = arg.as_double();}
      else if (name == "speed_ki") {values.gains[1] = arg.as_double();}
      else if (name == "speed_kd") {values.gains[2] = arg.as_double();}
    }
    return values;
  }

  void publish_tuning(const Tuning & value)
  {
    tuning_stamp_ = std::max(tuning_stamp_ + 1, wall_ns());
    gate_->retune(value.line, value.cap, tuning_stamp_);
    if (value.snapshot != tuning_.snapshot) {
      active_edit_ = Json::parse(value.snapshot);
      revision_ = active_edit_.at("revision").get<std::string>();
    }
    tuning_ = value;
    Json doc = {{"map_id", identity_[0]}, {"map_sha256", identity_[1]}, {"hdmap_sha256", identity_[2]},
      {"stamp_ns", tuning_stamp_}, {"line", value.line}, {"max_speed_mps", value.cap},
      {"min_lookahead_m", value.lookahead.minimum}, {"lookahead_time_s", value.lookahead.time},
      {"max_lookahead_m", value.lookahead.maximum}, {"speed_kp", value.gains[0]},
      {"speed_ki", value.gains[1]}, {"speed_kd", value.gains[2]}};
    auto msg = std::make_unique<String>();
    doc["line_revision"] = revision_;
    RCLCPP_INFO(get_logger(), "走行設定を適用 %s", doc.dump().c_str());
    if (&document(value, active_edit_) != &base_document_) {doc["live_document"] = active_edit_.at("document");}
    msg->data = doc.dump();
    tuning_pub_->publish(std::move(msg));
  }

  std::optional<detail::Sources> graph(int64_t steady)
  {
    const std::array<std::pair<const char *, const char *>, 4> expected{{
      {"/localization/status", "atd_localization_monitor"},
      {tuning_enabled_ ? "/control/tuned_steering" : "/control/status", "atd_control"},
      {tuning_enabled_ ? "/control/tuned_speed" : "/control/speed_status", "atd_speed_control"},
      {"/planning/status", "atd_planning"}}};
    return verified_graph(expected, sources_, next_graph_, steady);
  }

  std::optional<detail::Sources> joy_graph(int64_t steady)
  {
    const std::array<std::pair<const char *, const char *>, 4> expected{{
      {"/teleop/drive_mode", "atd_teleop_node"}, {"/joy", "atd_joy_node"},
      {"/joy/ready", "atd_joy_node"}, {"/joy/status", "atd_joy_node"}}};
    return verified_graph(expected, mode_sources_, next_mode_graph_, steady);
  }

  std::optional<detail::Sources> verified_graph(
    const std::array<std::pair<const char *, const char *>, 4> & expected,
    const std::optional<detail::Sources> & previous, int64_t & next, int64_t steady)
  {
    for (const auto & [topic, node] : expected) {
      if (count_publishers(topic) != 1) {
        next = 0;
        return std::nullopt;
      }
    }
    if (steady < next) {return previous;}
    detail::Sources result{};
    for (size_t i = 0; i < expected.size(); ++i) {
      const auto & [topic, name] = expected[i];
      const auto writers = get_publishers_info_by_topic(topic);
      if (writers.size() != 1 || writers[0].node_name() != name || writers[0].node_namespace() != "/") {
        return std::nullopt;
      }
      result[i] = writers[0].endpoint_gid();
      if (std::none_of(result[i].begin(), result[i].end(), [](auto byte) {return byte != 0;})) {
        return std::nullopt;
      }
    }
    next = steady + 100000000;
    return result;
  }

  template<typename Message>
  void receive(Kind kind, const Message & message, const rclcpp::MessageInfo & info)
  {
    using namespace detail;
    if constexpr(std::is_same_v<Message, Loc>) {pose_.reset();}
    const auto & gid = info.get_rmw_message_info().publisher_gid;
    if (!sources_ || !std::equal((*sources_)[kind].begin(), (*sources_)[kind].end(), gid.data)) {
      gate_->invalidate("制御または自己位置の配信元を確認できません");
      gate_->speeds.clear(wall_ns());
      return;
    }
    Input value;
    if constexpr(std::is_same_v<Message, TunedSteer> || std::is_same_v<Message, TunedSpeed>) {
      if (message.tuning_stamp_ns != tuning_stamp_) {return;}
      value = input(message.status);
      if constexpr(std::is_same_v<Message, TunedSpeed>) {
        if (value.valid && message.speed_cap_mps == gate_->max_speed && std::isfinite(message.planned_speed_mps) &&
          value.target == std::min(message.planned_speed_mps, message.speed_cap_mps))
        {
          value.limit = SpeedLimit{message.planned_speed_mps, message.speed_cap_mps, message.forward_output_limited};
        }
      }
    } else {
      value = input(message);
    }
    if (tuning_enabled_ && (value.map != identity_[0] || value.map_sha != identity_[1] ||
        value.hdmap_sha != identity_[2]))
    {
      gate_->invalidate("ROS 観測の地図と起動時の地図が一致しません");
      return;
    }
    if constexpr(std::is_same_v<Message, Loc>) {
      if (message.state == "tracking" && value.stamp_valid && value.frame == "map") {
        pose_ = message;
        pose_stamp_ = value.stamp;
      }
    }
    if (gate_->receive(kind, std::move(value), wall_ns(), steady_ns()) && gate_->host_since) {
      tick();
      timer_->reset();
    }
  }

  void close()
  {
    if (board_) {board_->close(); board_.reset();}
    auto last_stop = gate_->last_stop;
    gate_.emplace(map_id_, initial_line_, ceiling_, *calibration_);
    if (tuning_enabled_) {gate_->retune(tuning_.line, tuning_.cap, tuning_stamp_);}
    gate_->last_stop = std::move(last_stop);
    sources_.reset();
    next_graph_ = 0;
    if (modes_) {modes_.emplace();}
    mode_sources_.reset();
    next_mode_graph_ = 0;
  }

  std::string update(int64_t wall, int64_t steady)
  {
    if (get_parameter("use_sim_time").as_bool() || wall < last_wall_) {
      close();
      return "シミュレーション時刻または時刻逆行のため停止しました";
    }
    if (!board_) {
      if (steady < next_open_) {return std::get<0>(reported_);}
      board_.emplace(calibration_->brake_level, calibration_->brake_hold_s);
      board_->open(port_, serial_);
    }
    const auto sample = board_->poll();
    auto verified = graph(steady);
    if (verified != sources_ || !verified) {
      gate_->invalidate("Jetson の自己位置・planner・controller の配信元を確認できません");
      gate_->speeds.clear(wall);
      sources_ = std::move(verified);
    }
    if (!modes_) {return gate_->step(*board_, sample, wall_ns(), steady_ns());}
    auto joy_sources = joy_graph(steady);
    if (joy_sources != mode_sources_ || !joy_sources) {modes_->invalidate();}
    mode_sources_ = std::move(joy_sources);
    return modes_->step(*gate_, *board_, sample, wall_ns(), steady_ns());
  }

  void tick()
  {
    const auto wall = wall_ns(), steady = steady_ns();
    std::string reason;
    try {
      gate_->dispatch_stamp = 0;
      reason = update(wall, steady);
      if (gate_->dispatch_stamp) {drive_metric_.output(gate_->dispatch_stamp);}
    } catch (const std::exception & error) {
      close();
      next_open_ = steady + 1000000000;
      reason = std::string("Pico CDC0 再接続待ち（") + error.what() + "）";
    }
    last_wall_ = wall;
    auto payload = detail::telemetry(*gate_, board_, session_, reason, wall_ns(), steady_ns(),
      modes_ && modes_->manual_active());
    auto current = std::make_tuple(reason, gate_->active, board_ && board_->braking());
    auto fields = Json::array({payload.at("pico"), payload.at("command"), payload.at("speed"), payload.at("last_stop")});
    if (current != reported_) {
      RCLCPP_INFO(get_logger(), "%s", reason.c_str());
    } else if (fields == last_telemetry_ && steady < next_heartbeat_) {
      return;
    }
    reported_ = std::move(current);
    last_telemetry_ = std::move(fields);
    next_heartbeat_ = steady + 250000000;
    auto status = std::make_unique<String>();
    status->data = payload.dump();
    publisher_->publish(std::move(status));
  }

  std::optional<AutoCalibration> calibration_;
  std::optional<AutoGate<AutoCalibration>> gate_;
  std::optional<Board> board_;
  std::optional<detail::Sources> sources_;
  std::optional<detail::Sources> mode_sources_;
  std::optional<JoyModes<Board>> modes_;
  std::string port_, serial_, session_, map_id_, initial_line_;
  double ceiling_{}, horizon_{};
  bool tuning_enabled_{};
  Tuning tuning_;
  Json base_document_, active_edit_;
  std::string revision_;
  std::optional<detail::Loc> pose_;
  int64_t pose_stamp_{};
  std::array<std::string, 3> identity_;
  std::vector<std::string> available_;
  int64_t tuning_stamp_{}, next_graph_{}, next_open_{}, last_wall_{}, next_heartbeat_{};
  int64_t next_mode_graph_{};
  std::tuple<std::string, bool, bool> reported_;
  Json last_telemetry_;
  rclcpp::Publisher<String>::SharedPtr publisher_, tuning_pub_;
  rclcpp::Subscription<detail::Loc>::SharedPtr loc_;
  rclcpp::Subscription<detail::Steer>::SharedPtr steer_;
  rclcpp::Subscription<detail::Speed>::SharedPtr speed_;
  rclcpp::Subscription<detail::TunedSteer>::SharedPtr tuned_steer_;
  rclcpp::Subscription<detail::TunedSpeed>::SharedPtr tuned_speed_;
  rclcpp::Subscription<detail::Mode>::SharedPtr mode_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr validation_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr apply_;
};
}  // namespace atd_vehicle_interface
