#include "atd_monitoring/monitor.hpp"
#include "auto_calibration.hpp"
#include "ftg_handover.hpp"
#include "ftg_speed.hpp"
#include "atd_vehicle_interface/auto_board.hpp"

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/string.hpp"
#include <nlohmann/json.hpp>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace atd_vehicle_interface
{
namespace
{
using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
constexpr int64_t kDataAgeNs = 150000000;
constexpr double kStopped = .05;

struct Observation
{
  int64_t stamp{}, receipt{};
  double linear{}, angular{};
  Gid gid{};

  bool fresh(const std::optional<Gid> & expected, int64_t wall, int64_t steady) const
  {
    return expected && gid == *expected && stamp > 0 && stamp <= wall && wall - stamp < kDataAgeNs &&
           receipt <= steady && steady - receipt < kDataAgeNs;
  }
};
}  // namespace

class FtgDriveNode : public rclcpp::Node
{
  using Target = geometry_msgs::msg::TwistStamped;
  using Odometry = nav_msgs::msg::Odometry;

public:
  explicit FtgDriveNode(const rclcpp::NodeOptions & options)
  : Node("atd_ftg_drive", options)
  {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    port_ = declare_parameter<std::string>("port", "", fixed);
    serial_ = declare_parameter<std::string>("serial", "", fixed);
    wheelbase_ = declare_parameter("wheelbase", 0., fixed);
    if (serial_.empty()) {throw std::invalid_argument("RPM 校正と一致する Pico ID が必要です");}
    if (!std::isfinite(wheelbase_) || wheelbase_ <= 0.) {
      throw std::invalid_argument("FTG と同じ実測ホイールベースが必要です");
    }
    const auto config = load_drive_yaml(declare_parameter<std::string>("auto_calibration_path",
      "/data/results/runs/vehicle/auto_drive.yaml", fixed));
    steering_ = steering_calibration(config);
    const auto [level, hold] = brake_calibration(config);
    board_.emplace(level, hold);
    const auto minimum = throttle_minimum(config);
    speed_.emplace(declare_parameter("target_speed_mps", 0., fixed),
      declare_parameter("throttle_max", 0., fixed), minimum);
    RCLCPP_INFO(get_logger(), "FTG 前進下限 発進 %.3f、維持 %.3f（%s）", minimum.start, minimum.sustain,
      config["throttle"].IsDefined() ? "車両校正 YAML" : "既定値");

    // The DDS publisher identity is checked for both actuation inputs.
    rclcpp::SubscriptionOptions verified;
    verified.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    target_sub_ = create_subscription<Target>("/depth_ftg/target_twist", rclcpp::QoS(1),
      [this](Target::ConstSharedPtr message, const rclcpp::MessageInfo & info) {
        auto scope = plan_metric_.receive(message->header.stamp, info, 0, message->twist.linear.x > 0.);
        plan_ = observation(message->header.stamp, message->header.frame_id, message->twist, info);
      }, verified);
    odom_sub_ = create_subscription<Odometry>("/localization/rpm_imu/odom",
      rclcpp::SensorDataQoS().keep_last(1),
      [this](Odometry::ConstSharedPtr message, const rclcpp::MessageInfo & info) {
        auto scope = velocity_metric_.receive(message->header.stamp, info);
        velocity_ = observation(message->header.stamp, message->child_frame_id, message->twist.twist, info);
      }, verified);
    drive_metric_ = monitor_.add("ftg_to_drive", "output");
    plan_metric_ = monitor_.add("ftg_drive_target", "receive", target_sub_->get_topic_name());
    velocity_metric_ = monitor_.add("ftg_drive_speed", "receive", odom_sub_->get_topic_name());
    status_ = create_publisher<std_msgs::msg::String>("~/status", rclcpp::SensorDataQoS().keep_last(1));
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {tick();});
  }

private:
  atd_monitoring::Monitor monitor_{*this};
  atd_monitoring::Metric drive_metric_, plan_metric_, velocity_metric_;

  static Observation observation(const builtin_interfaces::msg::Time & stamp, const std::string & frame,
    const geometry_msgs::msg::Twist & twist, const rclcpp::MessageInfo & info)
  {
    if (frame != "base_link" || stamp.nanosec >= 1000000000U ||
      !std::isfinite(twist.linear.x) || !std::isfinite(twist.angular.z)) {return {};}
    Observation value{int64_t(stamp.sec) * 1000000000 + stamp.nanosec, steady_ns(),
      twist.linear.x, twist.angular.z};
    const auto & gid = info.get_rmw_message_info().publisher_gid;
    std::copy_n(gid.data, value.gid.size(), value.gid.begin());
    return value;
  }

  std::optional<Gid> writer(const char * topic, const char * name)
  {
    const auto endpoints = get_publishers_info_by_topic(topic);
    if (endpoints.size() != 1 || endpoints[0].node_name() != name ||
      endpoints[0].node_namespace() != "/") {return std::nullopt;}
    const auto gid = endpoints[0].endpoint_gid();
    if (std::none_of(gid.begin(), gid.end(), [](auto id) {return id != 0;})) {return std::nullopt;}
    return gid;
  }

  const char * stop(const char * reason, bool moving, int64_t zero_plan = 0)
  {
    if (moving) {board_->stop_forward();} else {board_->disarm();}
    handover_.reset();
    armed_ = false;
    speed_->reset();
    last_stop_ = reason;
    stop_ns_ = wall_ns();
    zero_plan_ns_ = zero_plan;
    RCLCPP_WARN(get_logger(), "FTG 出力停止要求 %s (plan_ns=%lld)", reason,
      static_cast<long long>(plan_.stamp));
    return last_stop_.c_str();
  }

  const char * step(int64_t wall, int64_t steady)
  {
    if (get_parameter("use_sim_time").as_bool() || wall < previous_wall_) {
      board_->close();
      handover_.reset();
      armed_ = false;
      host_since_ = 0;
      speed_->reset();
      plan_ = velocity_ = {};
      return "実時刻を確認できないため FTG 出力を停止しました";
    }
    if (!board_->connected()) {
      if (steady < next_open_) {return nullptr;}
      board_->open(port_, serial_);
    }
    const auto sample = board_->poll();
    if (!handover_.update(sample, steady)) {
      host_since_ = 0;
      armed_ = false;
      speed_->reset();
      if (handover_.at_center()) {return "操作権スイッチ中央。プロポ側を確認済み、FTG 出力は待機中";}
      if (handover_.confirming()) {return "Pico が操作権の切替を確認中";}
      if (sample && sample->report.fault && !FtgHandover::middle_path(sample->report)) {
        return "Pico が異常を報告しています。電源と受信状態を確認してください";
      }
      if (sample && (sample->host || sample->report.rc_mode > 1300)) {
        return "再開するには操作権スイッチをプロポ側へ戻してください";
      }
      return "プロポ手動側で停車し、操作権を HOST に切り替えてください";
    }
    if (!host_since_) {host_since_ = wall;}

    const auto plan_gid = writer("/depth_ftg/target_twist", "depth_ftg");
    const auto rpm_gid = writer("/localization/rpm_imu/odom", "rpm_imu_ekf");
    const bool rpm_fresh = velocity_.fresh(rpm_gid, wall, steady);
    const bool moving = rpm_fresh && velocity_.linear > kStopped;
    if (armed_ && (plan_gid != armed_plan_ || rpm_gid != armed_rpm_)) {
      return stop("FTG または車速の配信元が変化したため停止を要求しました", moving && rpm_gid == armed_rpm_);
    }
    if (rpm_fresh && (speed_->overspeed(velocity_.linear) || velocity_.linear < -.01)) {
      return stop("車速が FTG の許可範囲外のため停止を要求しました", moving);
    }
    const char * missing = nullptr;
    int64_t zero_plan = 0;
    if (!rpm_gid) {missing = "RPM＋IMU 車速の配信元を確認できません";}
    else if (!velocity_.stamp) {missing = "RPM＋IMU 車速が未受信または無効です。初回 RPM パルスとジャイロを確認してください";}
    else if (!rpm_fresh || velocity_.stamp <= host_since_) {missing = "切替後の新しい RPM＋IMU 車速を確認できません";}
    else if (!plan_gid) {missing = "FTG 目標の配信元を確認できません";}
    else if (!plan_.fresh(plan_gid, wall, steady) || plan_.stamp <= host_since_) {
      missing = "切替後の新しい FTG 目標を確認できません";
    } else if (plan_.linear <= 0.) {
      missing = "FTG 目標速度が 0 以下です";
      zero_plan = plan_.stamp;
    }
    if (missing) {
      if (!armed_ && wall - host_since_ < 500000000) {return "切替後の進路と車速を待機中";}
      return stop(missing, moving, zero_plan);
    }
    const auto angle = std::atan(wheelbase_ * plan_.angular / plan_.linear);
    if (!(steering_.x.front() <= angle && angle <= steering_.x.back())) {
      return stop("FTG 舵角が実車校正範囲外のため停止を要求しました", moving);
    }
    double steer;
    try {
      steer = steering_command(steering_, angle, *board_);
    } catch (const std::invalid_argument & error) {
      return stop(error.what(), moving);
    }
    if (!armed_) {
      if (moving || !board_->arm()) {return stop("開始時の停車・Pico 中立を確認できません", moving);}
      armed_ = true;
      armed_plan_ = plan_gid;
      armed_rpm_ = rpm_gid;
      return "Pico の HOST 中立出力を確認中";
    }
    if (sample->report.path != 2) {return "Pico の HOST 中立出力を確認中";}
    const auto throttle = speed_->step(plan_.linear, velocity_.linear, std::min(.05, (steady - previous_steady_) * 1e-9));
    const auto send_wall = wall_ns(), send_steady = steady_ns();
    if (!plan_.fresh(plan_gid, send_wall, send_steady) || !velocity_.fresh(rpm_gid, send_wall, send_steady)) {
      return stop("進路または車速の期限が切れたため停止を要求しました", moving);
    }
    if (!board_->drive(steer, throttle)) {return stop("Pico の操作権が解除されました", moving);}
    drive_metric_.output(plan_.stamp);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
      "FTG 目標 %.3f m/s、車速 %.3f m/s、スロットル指令 %.3f、直近の Pico 報告 ESC %u us",
      plan_.linear, velocity_.linear, throttle, sample->report.esc);
    return throttle > 0. ? "FTG 低速走行中" : "FTG 前進要求が下限未満のため中立指令中";
  }

  void publish_status(int64_t steady)
  {
    if (steady - last_status_ < 200000000 || !status_->get_subscription_count()) {return;}
    last_status_ = steady;
    std_msgs::msg::String message;
    message.data = nlohmann::json{{"stamp_ns", wall_ns()}, {"message", reported_},
      {"stop_ns", stop_ns_}, {"stop_reason", last_stop_}, {"zero_plan_ns", zero_plan_ns_}}.dump();
    status_->publish(message);
  }

  void tick()
  {
    const auto wall = wall_ns(), steady = steady_ns();
    try {
      if (const auto message = step(wall, steady); message && reported_ != message) {
        reported_ = message;
        if (reported_ != last_stop_) {RCLCPP_INFO(get_logger(), "%s", message);}
      }
    } catch (const std::exception & error) {
      board_->close();
      handover_.reset();
      armed_ = false;
      host_since_ = 0;
      speed_->reset();
      next_open_ = steady + 1000000000;
      reported_ = last_stop_ = std::string("FTG 出力解除 ") + error.what();
      stop_ns_ = wall;
      zero_plan_ns_ = 0;
      RCLCPP_ERROR(get_logger(), "FTG 出力を解除しました: %s", error.what());
    }
    previous_wall_ = wall;
    previous_steady_ = steady;
    try {
      publish_status(steady);
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "FTG 状態送信失敗 %s", error.what());
    }
  }

  std::optional<AutoBoard> board_;
  std::optional<FtgSpeed> speed_;
  Curve steering_;
  Observation plan_, velocity_;
  std::optional<Gid> armed_plan_, armed_rpm_;
  std::string port_, serial_, reported_;
  std::string last_stop_;
  int64_t stop_ns_{}, zero_plan_ns_{}, last_status_{};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  double wheelbase_{};
  FtgHandover handover_;
  bool armed_{};
  int64_t host_since_{}, previous_wall_{}, previous_steady_{}, next_open_{};
  rclcpp::Subscription<Target>::SharedPtr target_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace atd_vehicle_interface

RCLCPP_COMPONENTS_REGISTER_NODE(atd_vehicle_interface::FtgDriveNode)
