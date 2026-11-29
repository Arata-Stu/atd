#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <map>
#include <optional>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <type_traits>
#include <vector>

#include "atd_control/pure_pursuit.hpp"
#include "atd_control/speed_controller.hpp"
#include "atd_interfaces/msg/control_status.hpp"
#include "atd_interfaces/msg/localization_status.hpp"
#include "atd_interfaces/msg/planning_status.hpp"
#include "nlohmann/json.hpp"
#include "rcl_interfaces/msg/floating_point_range.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/create_timer.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
using Json = nlohmann::json;
using Pose = atd_interfaces::msg::LocalizationStatus;
using Plan = atd_interfaces::msg::PlanningStatus;
using Preview = atd_interfaces::msg::ControlStatus;
using Actuators = sensor_msgs::msg::JointState;
using String = std_msgs::msg::String;
using Stamp = std::int64_t;
using Route = std::array<std::string, 3>;
using Tracking = std::tuple<Route, std::string, std::uint32_t>;
constexpr Stamp kTtl = 250'000'000;
constexpr double kWheelbase = .257;
constexpr double kSteeringLimit = .4886921905584123;
constexpr double kNeutral = 992.;
constexpr double kForwardSpan = 800.;

template<typename Message>
Route route(const Message & msg)
{
  return {msg.map_id, msg.map_sha256, msg.hdmap_sha256};
}

template<typename Message>
Tracking identity(const Message & msg)
{
  return {route(msg), msg.session_id, msg.epoch};
}

Stamp stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  return Stamp{stamp.sec} * 1'000'000'000 + stamp.nanosec;
}

struct Settings
{
  std::string line;
  double speed{};
  atd_control::Lookahead lateral;
  std::array<double, 3> pid{40., 8., 1.};
  bool paused{};
};

atd_control::SpeedTable simulation_table(const std::string & path, double full_speed)
{
  if (!(std::isfinite(full_speed) && full_speed > 0.)) {
    throw std::invalid_argument("模擬車両の全開時速度が不正です");
  }
  if (path.empty()) {
    const double low = std::min(.2, full_speed / 4.);
    return {"simulation", "", {low, full_speed / 2., full_speed},
      {kNeutral + kForwardSpan * low / full_speed, kNeutral + kForwardSpan / 2., kNeutral + kForwardSpan}, 1};
  }
  std::ifstream input(path);
  auto table = atd_control::SpeedTable::from_json(Json::parse(input));
  if (table.direction != 1 || table.raw.front() < kNeutral || table.raw.back() > kNeutral + kForwardSpan) {
    throw std::invalid_argument("選んだ FF 表は Gazebo の前進 CH2 範囲 992〜1792 に対応していません");
  }
  return table;
}

struct Decision
{
  Stamp stamp;
  double angle, throttle;
  Preview preview;
  Json observation;
};

class GazeboControl : public rclcpp::Node
{
public:
  GazeboControl()
  : Node("atd_gazebo_control")
  {
    if (!get_parameter("use_sim_time").as_bool()) {
      throw std::invalid_argument("Gazebo の /clock が必要です");
    }
    route_ = {
      declare_parameter("map_id", std::string{}), declare_parameter("map_sha256", std::string{}),
      declare_parameter("hdmap_sha256", std::string{})};
    settings_.line = declare_parameter("line", std::string("raceline"));
    rcl_interfaces::msg::ParameterDescriptor read_only;
    read_only.read_only = true;
    available_ = declare_parameter("available_lines", std::vector<std::string>{settings_.line}, read_only);
    const auto cap = get_node_parameters_interface()->get_parameter_overrides();
    const auto configured_cap = cap.find("max_speed_mps");
    cap_ = configured_cap == cap.end() ? 1.5 : configured_cap->second.get<double>();
    full_speed_ = declare_parameter("full_throttle_speed_mps", std::max(3.2, cap_));
    table_ = simulation_table(declare_parameter("feedforward_path", std::string{}), full_speed_);
    rcl_interfaces::msg::ParameterDescriptor speed_range;
    speed_range.description = "目標速度の上限 [m/s]";
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = std::max(.2, table_.speeds.front());
    range.to_value = cap_;
    speed_range.floating_point_range = {range};
    settings_.speed = declare_parameter("max_speed_mps", 1.5, speed_range);
    declare_parameter("launch_speed_cap_mps", cap_, read_only, true);
    settings_.lateral.minimum = declare_parameter("min_lookahead_m", settings_.line == "raceline" ? .65 : .35);
    settings_.lateral.maximum = declare_parameter("max_lookahead_m", 1.5);
    settings_.lateral.time = declare_parameter("lookahead_time_s", .4);
    settings_.pid = {declare_parameter("speed_kp", 40.), declare_parameter("speed_ki", 8.),
      declare_parameter("speed_kd", 1.)};
    settings_.paused = declare_parameter("operator_paused", false);
    horizon_ = std::max(2., settings_.lateral.maximum);
    validate(settings_);
    if (settings_.paused) {
      state_ = "paused";
      reason_ = "調整のため模擬車両に位置保持を要求しました";
    }
    auto latched = rclcpp::QoS(1).transient_local();
    actuators_ = create_publisher<Actuators>("/atd/gazebo/actuators", 1);
    status_ = create_publisher<String>("/atd/gazebo/control_state", latched);
    selection_ = create_publisher<String>("/atd/gazebo/reference_line", latched);
    pursuit_ = create_publisher<Preview>("/atd/gazebo/pursuit_status", 1);
    selection_stamp_ = now().nanoseconds();
    publish_selection();
    poses_ = create_subscription<Pose>("/localization/status", 10, [this](Pose::ConstSharedPtr value) {
        const auto current = now().nanoseconds();
        report(current, sources() ? observe(value, current) : std::nullopt);
      });
    plans_ = create_subscription<Plan>("/planning/status", 10, [this](Plan::ConstSharedPtr value) {
        const auto current = now().nanoseconds();
        report(current, sources() ? observe(value, current) : std::nullopt);
      });
    timer_ = rclcpp::create_timer(this, get_clock(), std::chrono::milliseconds(50), [this]() {
        const auto current = now().nanoseconds();
        report(current, sources() ? ready(current) : std::nullopt);
      });
    validation_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & values) {
        rcl_interfaces::msg::SetParametersResult result;
        try {
          validate(updated(values));
          result.successful = true;
        } catch (const std::exception & error) {
          result.reason = error.what();
        }
        return result;
      });
    apply_ = add_post_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & values) {
        apply(updated(values));
      });
  }

private:
  Settings updated(const std::vector<rclcpp::Parameter> & values) const
  {
    auto result = settings_;
    for (const auto & value : values) {
      const auto & name = value.get_name();
      if (name == "line") {result.line = value.as_string();}
      else if (name == "max_speed_mps") {result.speed = value.as_double();}
      else if (name == "min_lookahead_m") {result.lateral.minimum = value.as_double();}
      else if (name == "max_lookahead_m") {result.lateral.maximum = value.as_double();}
      else if (name == "lookahead_time_s") {result.lateral.time = value.as_double();}
      else if (name == "speed_kp") {result.pid[0] = value.as_double();}
      else if (name == "speed_ki") {result.pid[1] = value.as_double();}
      else if (name == "speed_kd") {result.pid[2] = value.as_double();}
      else if (name == "operator_paused") {result.paused = value.as_bool();}
      else {throw std::invalid_argument("Gazebo の走行中に変更できない設定です");}
    }
    return result;
  }

  void validate(const Settings & candidate) const
  {
    if (std::find(available_.begin(), available_.end(), candidate.line) == available_.end() ||
      !std::all_of(available_.begin(), available_.end(), atd_control::known_line))
    {
      throw std::invalid_argument("地図と速度 FF 表に適合するラインを選んでください");
    }
    if (!std::isfinite(candidate.speed) || candidate.speed < std::max(.2, table_.speeds.front()) ||
      candidate.speed > std::min({cap_, full_speed_, table_.speeds.back()}))
    {
      throw std::invalid_argument("速度上限が起動時の制限または前進 FF 表の範囲外です");
    }
    candidate.lateral.validate();
    if (candidate.lateral.maximum > horizon_) {
      throw std::invalid_argument("最大先読みは計画の前方軌道長以内にしてください");
    }
    if (!std::all_of(candidate.pid.begin(), candidate.pid.end(), [](double v) {return std::isfinite(v) && v >= 0.;})) {
      throw std::invalid_argument("速度 PID ゲインには 0 以上の有限値が必要です");
    }
    if (candidate.paused != settings_.paused && state_ == "stopped") {
      throw std::invalid_argument("異常停止した試行の一時停止状態は変更できません");
    }
  }

  void apply(const Settings & candidate)
  {
    const auto current = now().nanoseconds();
    const auto change_line = candidate.line != settings_.line;
    const auto change_pause = candidate.paused != settings_.paused;
    if (change_line || candidate.speed != settings_.speed || candidate.pid != settings_.pid) {pid_.previous.reset();}
    settings_ = candidate;
    if (change_line) {
      selection_stamp_ = std::max(current, selection_stamp_ + 1);
      switching_ = selection_stamp_;
      switch_pending_ = true;
      pose_buffer_.clear();
      plan_buffer_.clear();
      wait("参照ライン切替後の自己位置と計画を待っています");
      publish_selection();
    }
    if (change_pause) {
      clear();
      if (settings_.paused) {
        state_ = "paused";
        reason_ = "調整のため模擬車両に位置保持を要求しました";
      } else {
        resume_ = std::max(current, selection_stamp_ + 1);
        state_ = "waiting_observation";
        reason_ = "再開後の新しい停止観測と走行ラインの計画を待っています";
      }
    }
    if (change_line || change_pause) {
      last_state_.clear();
      report(current, std::nullopt);
    }
  }

  void clear()
  {
    pose_buffer_.clear();
    plan_buffer_.clear();
    pid_.previous.reset();
  }
  void inhibit(const std::string & reason)
  {
    if (state_ != "stopped") {
      reason_ = reason;
      if (stamp_) {state_ = "stopped";}
    }
    clear();
  }
  void wait(const std::string & reason)
  {
    if (state_ == "driving" || state_ == "waiting_observation") {
      state_ = "waiting_observation";
      reason_ = reason;
      pid_.previous.reset();
    }
  }
  void tick(Stamp current)
  {
    if (current < clock_) {inhibit("シミュレーション時計が逆行しました");}
    clock_ = current;
    if (state_ == "driving" && current >= expires_) {
      wait("前の指令が失効しました。同じ観測時刻の新しい自己位置と計画を待っています");
    }
  }
  bool sources()
  {
    const auto pose_count = poses_->get_publisher_count(), plan_count = plans_->get_publisher_count();
    if (pose_count == 1 && plan_count == 1) {return true;}
    inhibit("自己位置・計画の配信元は各1つ必要です（" + std::to_string(pose_count) +
      "、" + std::to_string(plan_count) + "）");
    return false;
  }

  template<typename Ptr>
  std::optional<Decision> observe(Ptr msg, Stamp current)
  {
    using Message = std::remove_const_t<typename Ptr::element_type>;
    tick(current);
    if (state_ == "stopped") {return std::nullopt;}
    const auto stamp = stamp_ns(msg->header.stamp);
    const auto key = identity(*msg);
    if constexpr (std::is_same_v<Message, Plan>) {
      if (switching_ && msg->header.frame_id == "map" && route(*msg) == route_ &&
        std::find(available_.begin(), available_.end(), msg->line) != available_.end() &&
        ((stamp > 0 && stamp <= *switching_) || (switch_pending_ && msg->line != settings_.line)))
      {
        return std::nullopt;
      }
      if (msg->line != settings_.line) {
        inhibit("自己位置・計画の地図、走行ラインまたは座標系が不一致です");
        return std::nullopt;
      }
    }
    if (msg->header.frame_id != "map" || route(*msg) != route_ || msg->session_id.empty()) {
      inhibit("自己位置・計画の地図、走行ラインまたは座標系が不一致です");
      return std::nullopt;
    }
    if constexpr (std::is_same_v<Message, Pose>) {
      if (msg->state == "stale" && (!session_ || *session_ == key)) {
        wait(msg->reason.empty() ? "新しい自己位置を待っています" : msg->reason);
        pose_buffer_.clear();
        plan_buffer_.clear();
        return std::nullopt;
      }
      if (msg->state != "tracking") {
        inhibit(msg->reason.empty() ? "自己位置を追跡できません" : msg->reason);
        return std::nullopt;
      }
    } else if (!msg->valid) {
      inhibit(msg->reason.empty() ? "計画が無効です" : msg->reason);
      return std::nullopt;
    }
    if (session_ && *session_ != key) {
      inhibit("自己位置の追跡セッションが変化しました");
      if (state_ == "stopped") {return std::nullopt;}
    }
    session_ = key;
    if (stamp <= 0 || stamp > current + 50'000'000) {
      inhibit("元観測のシミュレーション時刻が有効期間外です");
      return std::nullopt;
    }
    if ((switching_ && stamp <= *switching_) || (resume_ && stamp <= *resume_) ||
      stamp <= stamp_ || current - stamp >= kTtl)
    {
      return std::nullopt;
    }
    if constexpr (std::is_same_v<Message, Pose>) {
      pose_buffer_[stamp] = msg;
      if (pose_buffer_.size() > 32) {pose_buffer_.erase(pose_buffer_.begin());}
    } else {
      plan_buffer_[stamp] = msg;
      if (plan_buffer_.size() > 32) {plan_buffer_.erase(plan_buffer_.begin());}
    }
    return ready(current);
  }

  std::optional<Decision> ready(Stamp current)
  {
    tick(current);
    if (state_ == "stopped") {return std::nullopt;}
    auto found = pose_buffer_.upper_bound(current);
    while (found != pose_buffer_.begin()) {
      --found;
      const auto stamp = found->first;
      if (stamp <= stamp_) {break;}
      const auto plan = plan_buffer_.find(stamp);
      if (plan != plan_buffer_.end()) {
        return evaluate(current, stamp, *found->second, *plan->second);
      }
    }
    return std::nullopt;
  }

  std::optional<Decision> evaluate(Stamp current, Stamp stamp, const Pose & pose, const Plan & plan)
  {
    try {
      if (!(std::isfinite(plan.validity_s) && plan.validity_s > 0.)) {
        throw std::invalid_argument("計画の有効期限が不正です");
      }
      const auto expiry = stamp + static_cast<Stamp>(std::min<double>(kTtl, plan.validity_s * 1e9));
      if (current >= expiry) {
        pose_buffer_.erase(stamp);
        plan_buffer_.erase(stamp);
        return std::nullopt;
      }
      if (identity(pose) != identity(plan) || !std::isfinite(pose.speed_mps) ||
        pose.speed_mps != plan.estimated_speed_mps)
      {
        throw std::invalid_argument("自己位置と計画の観測・速度が一致しません");
      }
      if (state_ == "waiting" && std::abs(pose.speed_mps) > .05) {
        throw std::invalid_argument("自動発進前の停止を確認できません");
      }
      if (!(std::isfinite(plan.target_speed_mps) && plan.target_speed_mps > 0. &&
        std::isfinite(plan.lateral_error_m) && std::isfinite(pose.pose.position.z)))
      {
        throw std::invalid_argument("目標速度・車体姿勢または横ずれが不正です");
      }
      const auto & q = pose.pose.orientation;
      const auto & p = pose.pose.position;
      const auto yaw = atd_control::yaw_from_quaternion(q.x, q.y, q.z, q.w);
      if (settings_.paused || (resume_ && std::abs(pose.speed_mps) > .05)) {
        pose_buffer_.erase(stamp);
        plan_buffer_.erase(stamp);
        return std::nullopt;
      }
      const auto steer = atd_control::pure_pursuit(
        plan.trajectory, p.x, p.y, yaw, pose.speed_mps, kWheelbase, settings_.lateral, true);
      if (!steer.steering) {
        std::ostringstream reason;
        reason << steer.reason;
        if (state_ == "waiting") {reason << "（発進時の最小先読み " << settings_.lateral.minimum << " m）";}
        throw std::invalid_argument(reason.str());
      }
      const auto target = std::min(settings_.speed, plan.target_speed_mps);
      const auto measured = std::abs(pose.speed_mps) <= .05 ? 0. : pose.speed_mps;
      pid_.gains = settings_.pid;
      const auto speed = pid_.update(table_, stamp, target, measured);
      const double ff = speed.feedforward, raw = speed.output;
      Decision decision{stamp, std::clamp(*steer.steering, -kSteeringLimit, kSteeringLimit),
        (raw - kNeutral) / kForwardSpan, {}, {
          {"image_stamp_ns", stamp}, {"x_m", p.x}, {"y_m", p.y}, {"yaw_rad", yaw},
          {"estimated_speed_mps", pose.speed_mps}, {"profile_target_mps", plan.target_speed_mps},
          {"target_speed_mps", target}, {"lateral_error_m", plan.lateral_error_m},
          {"feedforward_ch2_raw", ff}, {"calculated_ch2_raw", raw}}};
      auto & preview = decision.preview;
      preview.header = plan.header;
      preview.map_id = plan.map_id;
      preview.map_sha256 = plan.map_sha256;
      preview.hdmap_sha256 = plan.hdmap_sha256;
      preview.session_id = plan.session_id;
      preview.epoch = plan.epoch;
      preview.line = plan.line;
      preview.validity_s = (expiry - stamp) * 1e-9;
      preview.pose = pose.pose;
      preview.valid = preview.has_steering = true;
      preview.target.x = steer.target_x;
      preview.target.y = steer.target_y;
      preview.requested_lookahead_m = steer.requested;
      preview.actual_lookahead_m = steer.actual;
      preview.curvature_per_m = steer.curvature;
      preview.preview_limited = steer.preview_limited;
      preview.steering_rad = *steer.steering;
      preview.wheelbase_m = kWheelbase;
      stamp_ = stamp;
      expires_ = expiry;
      resume_.reset();
      switch_pending_ = false;
      pose_buffer_.erase(pose_buffer_.begin(), pose_buffer_.upper_bound(stamp));
      plan_buffer_.erase(plan_buffer_.begin(), plan_buffer_.upper_bound(stamp));
      state_ = "driving";
      reason_.clear();
      return decision;
    } catch (const std::exception & error) {
      inhibit(error.what());
      return std::nullopt;
    }
  }

  void publish_selection()
  {
    String result;
    result.data = Json({
      {"map_id", route_[0]}, {"map_sha256", route_[1]}, {"hdmap_sha256", route_[2]},
      {"line", settings_.line}, {"stamp_ns", selection_stamp_}}).dump();
    selection_->publish(result);
  }

  void report(Stamp current, const std::optional<Decision> & decision)
  {
    const auto interval = state_ == "paused" || resume_ ? 100'000'000 : 1'000'000'000;
    const bool due = state_ != last_state_ || reason_ != last_reason_ || decision ||
      (state_ != "driving" && current - last_report_ >= interval);
    if ((state_ == "paused" && due) || state_ == "stopped" || state_ == "waiting" || decision) {
      Actuators cmd;
      cmd.header.frame_id = "base_link";
      cmd.header.stamp = rclcpp::Time(decision ? decision->stamp : current);
      cmd.name = {"steering", "throttle", "enable"};
      cmd.position = decision ? std::vector<double>{decision->angle, decision->throttle, 1.} :
        std::vector<double>{0., 0., state_ == "paused" ? 2. : 0.};
      actuators_->publish(cmd);
    }
    if (!due) {return;}
    last_report_ = current;
    if (state_ != last_state_ || reason_ != last_reason_) {
      RCLCPP_INFO(get_logger(), "%s %s", state_.c_str(), reason_.c_str());
      last_state_ = state_;
      last_reason_ = reason_;
    }
    Json payload = {{"state", state_}, {"reason", reason_}, {"stamp_ns", current},
      {"map_id", route_[0]}, {"line", settings_.line}};
    if (decision) {
      payload.update(decision->observation);
      payload["steering_rad"] = decision->angle;
      payload["throttle"] = decision->throttle;
    }
    String status;
    status.data = payload.dump();
    status_->publish(status);
    if (pursuit_->get_subscription_count()) {
      auto preview = decision ? decision->preview : Preview{};
      preview.controller = "pure_pursuit";
      preview.min_lookahead_m = settings_.lateral.minimum;
      preview.max_lookahead_m = settings_.lateral.maximum;
      preview.lookahead_time_s = settings_.lateral.time;
      if (!decision) {
        preview.header.frame_id = "map";
        preview.reason = reason_;
      }
      pursuit_->publish(preview);
    }
  }

  Route route_;
  Settings settings_;
  atd_control::SpeedTable table_;
  std::vector<std::string> available_;
  double full_speed_{}, cap_{}, horizon_{};
  atd_control::SpeedPID pid_;
  std::optional<Tracking> session_;
  std::optional<Stamp> switching_, resume_;
  std::map<Stamp, Pose::ConstSharedPtr> pose_buffer_;
  std::map<Stamp, Plan::ConstSharedPtr> plan_buffer_;
  bool switch_pending_{};
  Stamp clock_{}, stamp_{}, expires_{}, selection_stamp_{}, last_report_{};
  std::string state_{"waiting"}, reason_{"保存地図での自己位置推定と走行指令を待っています"};
  std::string last_state_, last_reason_;
  rclcpp::Publisher<Actuators>::SharedPtr actuators_;
  rclcpp::Publisher<String>::SharedPtr status_, selection_;
  rclcpp::Publisher<Preview>::SharedPtr pursuit_;
  rclcpp::Subscription<Pose>::SharedPtr poses_;
  rclcpp::Subscription<Plan>::SharedPtr plans_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr validation_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr apply_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<GazeboControl>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("atd_gazebo_control"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
