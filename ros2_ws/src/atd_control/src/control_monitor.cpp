#include "atd_monitoring/monitor.hpp"
#include "atd_control/pure_pursuit.hpp"
#include "atd_control/speed_controller.hpp"
#include "atd_vehicle_description/profile.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>

#include <nlohmann/json.hpp>

#include "atd_interfaces/msg/control_status.hpp"
#include "atd_interfaces/msg/planning_status.hpp"
#include "atd_interfaces/msg/tuned_control_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "std_msgs/msg/string.hpp"

namespace atd_control
{
namespace
{
using namespace std::chrono_literals;
using Plan = atd_interfaces::msg::PlanningStatus;
using Status = atd_interfaces::msg::ControlStatus;
using TunedStatus = atd_interfaces::msg::TunedControlStatus;
using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;

template<typename Message>
int64_t stamp_ns(const Message & msg)
{
  return static_cast<int64_t>(msg.header.stamp.sec) * 1000000000 + msg.header.stamp.nanosec;
}

template<typename Message>
auto route(const Message & msg)
{
  return std::tuple(msg.map_id, msg.map_sha256, msg.hdmap_sha256, msg.line);
}

bool sha256(const std::string & text)
{
  return text.size() == 64 && std::all_of(text.begin(), text.end(), [](unsigned char c) {
      return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
    });
}

double number(const nlohmann::json & doc, const char * key)
{
  const auto & value = doc.at(key);
  if (!value.is_number()) {throw std::invalid_argument(std::string("数値が必要です: ") + key);}
  const auto result = value.get<double>();
  if (!std::isfinite(result)) {throw std::invalid_argument(std::string("有限値が必要です: ") + key);}
  return result;
}
}  // namespace

class ControlMonitor : public rclcpp::Node
{
public:
  explicit ControlMonitor(const rclcpp::NodeOptions & options)
  : Node("atd_control", options)
  {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    lookahead_.minimum = declare_parameter("min_lookahead_m", .35, fixed);
    lookahead_.time = declare_parameter("lookahead_time_s", .4, fixed);
    lookahead_.maximum = declare_parameter("max_lookahead_m", 1.5, fixed);
    lookahead_.validate();
    const auto limit = declare_parameter("max_target_speed_mps", 0., fixed);
    if (!std::isfinite(limit) || limit < 0. || limit > kMapDriveMaxSpeedMps) {
      throw std::invalid_argument("地図走行の速度上限は 0 超〜10.0 m/s、監視の制限なしは 0 を指定してください");
    }
    low_speed_ = limit > 0.;
    const auto path = declare_parameter<std::string>("profile", "/data/results/runs/vehicle/layout.yaml", fixed);
    try {
      if (std::filesystem::exists(path)) {
        const auto layout = atd_vehicle_description::load_profile(path);
        if (layout.size[0].source == "manual") {wheelbase_ = layout.size[0].value;}
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "車両配置を読み込めません: %s", error.what());
    }
    if (!wheelbase_) {
      RCLCPP_WARN(get_logger(), "実測ホイールベースが未設定です。目標と曲率のみ計算します");
    }
    status_ = create_publisher<Status>("/control/status", 10);
    if (declare_parameter("drive_tuning", false, fixed)) {
      if (!low_speed_) {throw std::invalid_argument("走行設定の反映には正の低速走行上限が必要です");}
      tuned_ = create_publisher<TunedStatus>("/control/tuned_steering", 10);
      rclcpp::SubscriptionOptions verified_input;
      verified_input.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      tuning_sub_ = create_subscription<std_msgs::msg::String>("/vehicle/drive_tuning",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::String::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
          Gid gid{};
          std::copy_n(info.get_rmw_message_info().publisher_gid.data, gid.size(), gid.begin());
          if (std::any_of(gid.begin(), gid.end(), [](auto byte) {return byte != 0;})) {
            pending_ = std::pair(gid, msg->data);
            resolve_tuning();
          }
        }, verified_input);
    }
    plan_sub_ = create_subscription<Plan>("/planning/status", 10,
      [this](Plan::ConstSharedPtr source, const rclcpp::MessageInfo & info) {
        auto scope = input_metric_.receive(source->header.stamp, info, 0, source->valid);
        observe(std::move(source));
      });
    input_metric_ = monitor_.add("steering_input", "receive", plan_sub_->get_topic_name());
    output_metric_ = monitor_.add("steering", "publish", status_->get_topic_name());
    timer_ = create_wall_timer(100ms, [this]() {
        resolve_tuning();
        const auto problem = issue();
        if (!problem.empty()) {publish(problem);}
      });
  }

private:
  atd_monitoring::Monitor monitor_{*this};
  atd_monitoring::Metric input_metric_, output_metric_;

  bool tuning_matches(const auto & msg) const
  {
    return route_ && stamp_ns(msg) > tuning_stamp_ && *route_ == route(msg);
  }

  void resolve_tuning()
  {
    if (!pending_) {return;}
    auto endpoints = get_publishers_info_by_topic("/vehicle/drive_tuning");
    if (endpoints.size() != 1 || endpoints.front().endpoint_gid() != pending_->first ||
      endpoints.front().node_name() == "_NODE_NAME_UNKNOWN_")
    {
      return;
    }
    auto pending = std::exchange(pending_, std::nullopt);
    if (endpoints.front().node_namespace() != "/" || endpoints.front().node_name() != "atd_auto_drive") {return;}
    try {
      const auto data = nlohmann::json::parse(pending->second);
      const auto line = data.at("line").get<std::string>();
      const auto limit = number(data, "max_speed_mps");
      const Lookahead cfg{
        number(data, "min_lookahead_m"), number(data, "lookahead_time_s"), number(data, "max_lookahead_m")};
      cfg.validate();
      if (!known_line(line) || limit <= 0. || limit > kMapDriveMaxSpeedMps ||
        number(data, "speed_kp") < 0. || number(data, "speed_ki") < 0. || number(data, "speed_kd") < 0.)
      {
        throw std::invalid_argument("走行設定が不正です");
      }
      const auto & stamp = data.at("stamp_ns");
      if (!stamp.is_number_integer() ||
        (stamp.is_number_unsigned() && stamp.get<uint64_t>() > static_cast<uint64_t>(std::numeric_limits<int64_t>::max())) ||
        stamp.get<int64_t>() <= 0)
      {
        throw std::invalid_argument("走行設定の時刻が不正です");
      }
      auto map_id = data.at("map_id").get<std::string>();
      auto map_sha = data.at("map_sha256").get<std::string>();
      auto hdmap_sha = data.at("hdmap_sha256").get<std::string>();
      if (map_id.empty() || !sha256(map_sha) || !sha256(hdmap_sha)) {
        throw std::invalid_argument("走行設定の地図 ID または版が不正です");
      }
      if (stamp.get<int64_t>() <= tuning_stamp_) {return;}
      line_revision_ = data.value("line_revision", std::string{});
      route_.emplace(std::move(map_id), std::move(map_sha), std::move(hdmap_sha), line);
      tuning_stamp_ = stamp.get<int64_t>();
      lookahead_ = cfg;
      last_stamp_.reset();
      source_.reset();
    } catch (const std::exception & error) {
      RCLCPP_WARN(get_logger(), "%s", error.what());
    }
  }

  std::string issue()
  {
    if (count_publishers("/planning/status") > 1) {return "planner の配信元が複数あります";}
    if (!source_) {return "planner の入力待ちです";}
    const auto & plan = *source_;
    if (!plan.valid) {return plan.reason.empty() ? "planner の参照軌道が無効です" : plan.reason;}
    if (plan.header.frame_id != "map" || !known_line(plan.line) || plan.map_id.empty() ||
      plan.map_sha256.empty() || plan.hdmap_sha256.empty() || plan.session_id.empty())
    {
      return "planner の地図・ライン・追跡セッションまたは座標系が不明です";
    }
    if (!std::isfinite(plan.validity_s) || plan.validity_s <= 0.) {return "planner の有効期限が不正です";}
    const auto stamp = stamp_ns(plan);
    const auto age = (now().nanoseconds() - stamp) * 1e-9;
    const auto validity = std::min(plan.validity_s, kMaxAgeS);
    if (stamp <= 0 || age < -.05 || age > validity) {return "planner の元観測時刻が有効期間外です";}
    if (last_stamp_ && stamp < *last_stamp_) {return "planner の元観測時刻が逆行しました";}
    if (last_stamp_ && stamp == *last_stamp_ &&
      std::chrono::steady_clock::now() - changed_at_ > std::chrono::duration<double>(validity))
    {
      return "planner の新しい元観測が届いていません";
    }
    return {};
  }

  void observe(Plan::ConstSharedPtr source)
  {
    if (tuned_ && (source->line_revision != line_revision_ || !tuning_matches(*source))) {return;}
    if (!source_ || route(*source_) != route(*source) || source_->session_id != source->session_id ||
      source_->epoch != source->epoch)
    {
      last_stamp_.reset();
    }
    source_ = std::move(source);
    const auto problem = issue();
    if (!problem.empty()) {publish(problem); return;}
    const auto stamp = stamp_ns(*source_);
    if (last_stamp_ && stamp == *last_stamp_) {return;}
    last_stamp_ = stamp;
    changed_at_ = std::chrono::steady_clock::now();
    const auto & position = source_->pose.position;
    const auto & q = source_->pose.orientation;
    if (!std::isfinite(position.z)) {publish("後輪軸の高さが不正です"); return;}
    try {
      const auto solution = pure_pursuit(source_->trajectory, position.x, position.y,
        yaw_from_quaternion(q.x, q.y, q.z, q.w), source_->estimated_speed_mps, wheelbase_, lookahead_, low_speed_);
      publish(solution.reason, solution);
    } catch (const std::invalid_argument & error) {
      publish(error.what());
    }
  }

  void publish(std::string_view reason, const Pursuit & solution = {})
  {
    auto message = std::make_unique<Status>();
    message->controller = "pure_pursuit";
    message->valid = reason.empty();
    message->reason = reason;
    message->min_lookahead_m = lookahead_.minimum;
    message->lookahead_time_s = lookahead_.time;
    message->max_lookahead_m = lookahead_.maximum;
    message->header.frame_id = "map";
    if (source_) {
      message->header = source_->header;
      message->map_id = source_->map_id;
      message->map_sha256 = source_->map_sha256;
      message->hdmap_sha256 = source_->hdmap_sha256;
      message->session_id = source_->session_id;
      message->epoch = source_->epoch;
      message->line = source_->line;
      if (std::isfinite(source_->validity_s) && source_->validity_s > 0.) {
        message->validity_s = std::min(kMaxAgeS, source_->validity_s);
      }
    }
    if (message->valid) {
      message->pose = source_->pose;
      message->target.x = solution.target_x;
      message->target.y = solution.target_y;
      message->curvature_per_m = solution.curvature;
      message->requested_lookahead_m = solution.requested;
      message->actual_lookahead_m = solution.actual;
      message->preview_limited = solution.preview_limited;
      if (solution.steering) {
        message->has_steering = true;
        message->steering_rad = *solution.steering;
        message->wheelbase_m = *wheelbase_;
      }
    }
    if (tuned_ && tuning_matches(*message)) {
      auto data = std::make_unique<TunedStatus>();
      data->tuning_stamp_ns = tuning_stamp_;
      data->status = *message;
      tuned_->publish(std::move(data));
    }
    {
      auto scope = output_metric_.start(message->header.stamp, message->valid);
      status_->publish(std::move(message));
    }
  }

  Lookahead lookahead_;
  std::optional<double> wheelbase_;
  bool low_speed_{};
  Plan::ConstSharedPtr source_;
  std::optional<int64_t> last_stamp_;
  std::chrono::steady_clock::time_point changed_at_;
  std::optional<decltype(route(Plan{}))> route_;
  std::optional<std::pair<Gid, std::string>> pending_;
  std::string line_revision_;
  int64_t tuning_stamp_{};
  rclcpp::Publisher<Status>::SharedPtr status_;
  rclcpp::Publisher<TunedStatus>::SharedPtr tuned_;
  rclcpp::Subscription<Plan>::SharedPtr plan_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tuning_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace atd_control

RCLCPP_COMPONENTS_REGISTER_NODE(atd_control::ControlMonitor)
