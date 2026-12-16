#include "atd_monitoring/monitor.hpp"
#include "atd_planning/reference.hpp"
#include "atd_planning/verify_assets.hpp"
#include "atd_planning/reference_document.hpp"

#include <array>
#include <chrono>
#include <limits>
#include <map>
#include <memory>
#include <string_view>

#include "atd_interfaces/msg/localization_status.hpp"
#include "atd_interfaces/msg/planning_status.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "std_msgs/msg/string.hpp"

namespace atd_planning
{
namespace
{
using namespace std::chrono_literals;
using Localization = atd_interfaces::msg::LocalizationStatus;
using Status = atd_interfaces::msg::PlanningStatus;
using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
using Route = std::array<std::string, 3>;
using Observation = std::tuple<std::string, uint32_t, std::string, int64_t>;
using Json = nlohmann::json;
int64_t stamp_ns(const Localization & msg)
{
  return static_cast<int64_t>(msg.header.stamp.sec) * 1000000000 + msg.header.stamp.nanosec;
}

double yaw(const auto & q)
{
  const auto norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (!(std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w))) {
    throw std::invalid_argument("車体姿勢に非有限値があります");
  }
  if (std::abs(norm - 1.) > .01) {
    throw std::invalid_argument("車体姿勢のクォータニオンが正規化されていません");
  }
  const auto x = q.x / norm, y = q.y / norm, z = q.z / norm, w = q.w / norm;
  return std::atan2(2. * (w * z + x * y), 1. - 2. * (y * y + z * z));
}
}  // namespace

class PlanningMonitor : public rclcpp::Node
{
public:
  explicit PlanningMonitor(const rclcpp::NodeOptions & options)
  : Node("atd_planning", options)
  {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    const auto root = declare_parameter<std::string>("results_root", "/data/results", fixed);
    identity_[0] = declare_parameter<std::string>("map_id", "", fixed);
    line_ = declare_parameter<std::string>("line", "raceline", fixed);
    const auto horizon = declare_parameter("horizon_m", kDefaultHorizonM, fixed);
    const auto max_offset = declare_parameter("max_offset_m", .75, fixed);
    sim_freshness_ = declare_parameter("simulation_freshness", false, fixed);
    selection_topic_ = declare_parameter<std::string>("reference_line_topic", "", fixed);
    sparse_ = declare_parameter("allow_sparse_tf", false, fixed);
    if (sim_freshness_ && !get_parameter("use_sim_time").as_bool()) {
      throw std::invalid_argument("模擬時間での鮮度検査には use_sim_time が必要です");
    }
    if (sparse_ && !sim_freshness_) {throw std::invalid_argument("低頻度 TF を待つには simulation_freshness が必要です");}
    try {
      auto assets = verify_assets(root, identity_[0]);
      const auto & meta = assets.at("identity");
      identity_ = {meta.at("map_id").get<std::string>(),
        meta.at("map_sha256").get<std::string>(), meta.at("hdmap_sha256").get<std::string>()};
      horizon_ = horizon;
      offset_ = max_offset;
      const auto & doc = assets.at("doc");
      planner_ = &planners_.try_emplace(line_, reference_line(doc, line_), horizon, max_offset).first->second;
      if (!selection_topic_.empty()) {
        for (const auto name : lines) {
          if (name != line_) {
            try {
              planners_.try_emplace(std::string(name), reference_line(doc, std::string(name)), horizon, max_offset);
            } catch (const std::exception &) {
              // Keep the verified startup line when an alternate line was not saved.
            }
          }
        }
      }
    } catch (const std::exception & error) {
      asset_issue_ = error.what();
      RCLCPP_ERROR(get_logger(), "%s", asset_issue_.c_str());
    }
    status_ = create_publisher<Status>("/planning/status", 10);
    input_ = create_subscription<Localization>("/localization/status", 10,
      [this](Localization::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        auto scope = input_metric_.receive(msg->header.stamp, info, 0, msg->state == "tracking");
        observe(std::move(msg));
      });
    input_metric_ = monitor_.add("planning_input", "receive", input_->get_topic_name());
    output_metric_ = monitor_.add("plan", "publish", status_->get_topic_name());
    if (!selection_topic_.empty()) {
      if (selection_topic_ == "/atd/gazebo/reference_line") {selection_source_ = "atd_gazebo_control";}
      else if (selection_topic_ == "/vehicle/drive_tuning") {selection_source_ = "atd_auto_drive";}
      else {throw std::invalid_argument("参照ラインには Gazebo または車載の制御ノードのトピックを指定してください");}
      rclcpp::SubscriptionOptions verified_input;
      verified_input.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      selection_ = create_subscription<std_msgs::msg::String>(selection_topic_,
        rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::String::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
          select_line(*msg, info);
        }, verified_input);
    }
    if (sim_freshness_) {
      timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration(100ms), [this]() {watch();});
    } else {
      timer_ = create_wall_timer(100ms, [this]() {watch();});
    }
  }

private:
  atd_monitoring::Monitor monitor_{*this};
  atd_monitoring::Metric input_metric_, output_metric_;

  struct Selection {
    Gid gid;
    std::string line;
    int64_t stamp;
    std::string revision;
    std::optional<Reference> replacement;
  };

  void select_line(const std_msgs::msg::String & msg, const rclcpp::MessageInfo & info)
  {
    Gid gid{};
    std::copy_n(info.get_rmw_message_info().publisher_gid.data, gid.size(), gid.begin());
    if (std::none_of(gid.begin(), gid.end(), [](auto byte) {return byte != 0;})) {return;}
    try {
      const auto data = Json::parse(msg.data);
      const auto & stamp = data.at("stamp_ns");
      if (identity_[0].empty() || identity_[1].empty() || identity_[2].empty() ||
        data.at("map_id").get_ref<const std::string &>() != identity_[0] ||
        data.at("map_sha256").get_ref<const std::string &>() != identity_[1] ||
        data.at("hdmap_sha256").get_ref<const std::string &>() != identity_[2] || !stamp.is_number_integer() ||
        (stamp.is_number_unsigned() && stamp.get<uint64_t>() > static_cast<uint64_t>(std::numeric_limits<int64_t>::max())) ||
        stamp.get<int64_t>() < 0)
      {
        throw std::invalid_argument("参照ラインの地図 ID・版または選択時刻が一致しません");
      }
      auto name = data.at("line").get<std::string>();
      const auto revision = data.value("line_revision", std::string{});
      std::optional<Reference> replacement;
      if (selection_source_ == "atd_auto_drive" && data.contains("live_document")) {
        if (revision.empty()) {throw std::invalid_argument("ライン版がありません");}
        replacement = reference_line(data.at("live_document"), name);
      } else if (!planners_.contains(name)) {
        throw std::invalid_argument("選択した参照ラインはこの走行地図で使用できません");
      }
      pending_ = Selection{gid, std::move(name), stamp.get<int64_t>(), revision, std::move(replacement)};
      apply_selection();
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
    }
  }

  void apply_selection()
  {
    if (!pending_) {return;}
    const auto writers = get_publishers_info_by_topic(selection_topic_);
    if (writers.size() != 1 || writers.front().endpoint_gid() != pending_->gid ||
      writers.front().node_name() == "_NODE_NAME_UNKNOWN_" ||
      writers.front().node_namespace() == "_NODE_NAMESPACE_UNKNOWN_")
    {
      return;
    }
    auto selection = std::exchange(pending_, std::nullopt);
    if (writers.front().node_name() != selection_source_ || writers.front().node_namespace() != "/" ||
      selection->stamp <= switch_stamp_)
    {
      return;
    }
    switch_stamp_ = selection->stamp;
    if (line_ != selection->line || revision_ != selection->revision) {
      line_ = selection->line;
      revision_ = selection->revision;
      if (selection->replacement) {
        replacement_.emplace(std::move(*selection->replacement), horizon_, offset_);
        planner_ = &*replacement_;
      } else {
        planner_ = &planners_.at(line_);
        replacement_.reset();
      }
      planner_->reset();
    }
  }

  void publish(std::string_view reason, const Projection & data = {})
  {
    auto msg = std::make_unique<Status>();
    msg->header.frame_id = "map";
    msg->header.stamp = now();
    msg->validity_s = kMaxAgeS;
    msg->line = line_;
    msg->line_revision = revision_;
    msg->valid = reason.empty();
    msg->reason = reason;
    msg->map_id = identity_[0];
    msg->map_sha256 = identity_[1];
    msg->hdmap_sha256 = identity_[2];
    if (source_) {
      msg->session_id = source_->session_id;
      msg->epoch = source_->epoch;
    }
    if (msg->valid) {
      msg->header.stamp = source_->header.stamp;
      msg->pose = source_->pose;
      msg->progress_m = data.station;
      msg->lateral_error_m = data.lateral;
      msg->target_speed_mps = data.target_speed;
      msg->estimated_speed_mps = source_->speed_mps;
      msg->trajectory.reserve(data.trajectory.size());
      msg->trajectory_speeds_mps.reserve(data.trajectory.size());
      for (const auto & [point, speed] : data.trajectory) {
        auto & output = msg->trajectory.emplace_back();
        output.x = point.x;
        output.y = point.y;
        msg->trajectory_speeds_mps.push_back(speed);
      }
    }
    {
      auto scope = output_metric_.start(msg->header.stamp, msg->valid);
      status_->publish(std::move(msg));
    }
  }

  void invalidate(std::string_view reason)
  {
    if (planner_) {planner_->reset();}
    publish(reason);
  }

  int64_t arrival_time() const
  {
    return sim_freshness_ ? now().nanoseconds() : std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  bool fresh_stamp(int64_t stamp) const
  {
    const auto age = now().nanoseconds() - stamp;
    return stamp > 0 && age >= -50000000 && age <= kMaxAgeS * 1e9;
  }

  void watch()
  {
    apply_selection();
    if (!asset_issue_.empty()) {invalidate(asset_issue_);}
    else if (count_publishers("/localization/status") > 1) {invalidate("自己位置の配信元が複数あります");}
    else if (!last_) {invalidate("自己位置の入力待ちです");}
    else if (!sparse_) {
      if (arrival_time() - changed_at_ > kMaxAgeS * 1e9) {
        invalidate("自己位置の新しい観測が届いていません");
      } else if (source_->state == "tracking" && !fresh_stamp(std::get<3>(*last_))) {
        invalidate("自己位置の観測時刻が現在時刻と整合しません");
      }
    }
  }

  void observe(Localization::ConstSharedPtr source)
  {
    source_ = std::move(source);
    if (!asset_issue_.empty()) {invalidate(asset_issue_); return;}
    const auto & obs = *source_;
    const auto stamp = stamp_ns(obs);
    const Observation key{obs.session_id, obs.epoch, obs.state, stamp};
    const auto repeated = last_ && *last_ == key;
    if (!repeated) {
      last_ = key;
      changed_at_ = arrival_time();
    }
    if (count_publishers("/localization/status") > 1) {invalidate("自己位置の配信元が複数あります"); return;}
    if (obs.header.frame_id != "map" || Route{obs.map_id, obs.map_sha256, obs.hdmap_sha256} != identity_) {
      invalidate("自己位置と計画ラインの地図 ID・地図版・座標系が一致しません");
      return;
    }
    if (sparse_ && obs.state == "stale") {return;}
    if (obs.state != "tracking") {invalidate(obs.state + ": " + obs.reason); return;}
    if (stamp <= switch_stamp_) {return;}
    if (!fresh_stamp(stamp) || arrival_time() - changed_at_ > kMaxAgeS * 1e9) {
      if (sparse_ && 0 < stamp && stamp <= now().nanoseconds()) {return;}
      invalidate("自己位置の元観測が古いか、時刻が不正です");
      return;
    }
    if (repeated) {return;}
    const auto & position = obs.pose.position;
    try {
      const auto heading = yaw(obs.pose.orientation);
      if (!std::isfinite(position.z)) {throw std::invalid_argument("車体高さに非有限値があります");}
      const auto data = planner_->update(stamp, position.x, position.y, heading, obs.speed_mps, obs.session_id, obs.epoch);
      publish(data.reason, data);
    } catch (const std::invalid_argument & error) {
      invalidate(error.what());
    }
  }

  std::string line_, asset_issue_, selection_topic_, selection_source_;
  Route identity_;
  std::map<std::string, Planner> planners_;
  double horizon_{}, offset_{};
  std::string revision_;
  std::optional<Planner> replacement_;
  Planner * planner_{};
  std::optional<Selection> pending_;
  std::optional<Observation> last_;
  Localization::ConstSharedPtr source_;
  int64_t switch_stamp_{-1}, changed_at_{};
  bool sparse_{}, sim_freshness_{};
  rclcpp::Publisher<Status>::SharedPtr status_;
  rclcpp::Subscription<Localization>::SharedPtr input_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr selection_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace atd_planning

RCLCPP_COMPONENTS_REGISTER_NODE(atd_planning::PlanningMonitor)
