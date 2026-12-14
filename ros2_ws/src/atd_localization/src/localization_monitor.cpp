#include "atd_monitoring/monitor.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iterator>
#include <limits>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>

#include "atd_interfaces/msg/localization_status.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

#include "tracking_state.hpp"

namespace atd_localization
{
namespace
{
using namespace std::chrono_literals;
using Status = atd_interfaces::msg::LocalizationStatus;
using Camera = sensor_msgs::msg::CameraInfo;
using Hint = geometry_msgs::msg::PoseWithCovarianceStamped;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
using Odometry = nav_msgs::msg::Odometry;
using Transforms = tf2_msgs::msg::TFMessage;

int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
}

template<typename Position>
std::optional<RigidPose> rigid(
  const Position & position, const geometry_msgs::msg::Quaternion & rotation)
{
  return RigidPose::checked(
    {position.x, position.y, position.z}, {rotation.x, rotation.y, rotation.z, rotation.w});
}

bool sha256(const std::string & value)
{
  return value.size() == 64 && std::all_of(value.begin(), value.end(), [](char c) {
    return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
  });
}

std::string new_session()
{
  std::random_device random;
  std::array<uint8_t, 16> bytes;
  for (auto & byte : bytes) {byte = static_cast<uint8_t>(random());}
  bytes[6] = (bytes[6] & 0x0f) | 0x40;
  bytes[8] = (bytes[8] & 0x3f) | 0x80;
  std::ostringstream session;
  session << std::hex << std::setfill('0');
  for (std::size_t i = 0; i < bytes.size(); ++i) {
    if (i == 4 || i == 6 || i == 8 || i == 10) {session << '-';}
    session << std::setw(2) << static_cast<int>(bytes[i]);
  }
  return session.str();
}
}  // namespace

class LocalizationMonitor : public rclcpp::Node
{
public:
  explicit LocalizationMonitor(const rclcpp::NodeOptions & options)
  : Node("atd_localization_monitor", options),
    map_id_(fixed<std::string>("map_id", "")),
    map_sha_(fixed<std::string>("map_sha256", "")),
    hdmap_sha_(fixed<std::string>("hdmap_sha256", "")),
    map_frame_(fixed<std::string>("map_frame", "map")),
    odom_frame_(fixed<std::string>("odom_frame", "odom")),
    base_frame_(fixed<std::string>("base_frame", "base_link")),
    camera_topics_{fixed<std::string>("left_info", ""), fixed<std::string>("right_info", "")},
    camera_frames_{fixed<std::string>("left_frame", ""), fixed<std::string>("right_frame", "")},
    width_(fixed<int64_t>("image_width", 0)),
    height_(fixed<int64_t>("image_height", 0)),
    simulation_freshness_(fixed<bool>("simulation_freshness", false)),
    sparse_(fixed<bool>("allow_sparse_tf", false)),
    state_(fixed<double>("max_age_s", 1.), sparse_, fixed<std::string>("map_correction_source", "cuvslam")),
    session_(new_session())
  {
    if (map_id_.empty() || !sha256(map_sha_) || !sha256(hdmap_sha_)) {
      throw std::invalid_argument("地図 ID、cuVSLAM と HDMap の SHA256 が必要です");
    }
    if (camera_topics_[0].empty() || camera_topics_[1].empty() ||
      camera_frames_[0].empty() || camera_frames_[1].empty() ||
      camera_topics_[0] == camera_topics_[1] || camera_frames_[0] == camera_frames_[1] ||
      width_ <= 0 || height_ <= 0)
    {
      throw std::invalid_argument("左右それぞれの CameraInfo・光学フレームと解像度が必要です");
    }
    if (simulation_freshness_ && !get_parameter("use_sim_time").as_bool()) {
      throw std::invalid_argument("模擬時間での鮮度検査には use_sim_time が必要です");
    }
    if (sparse_ && !simulation_freshness_) {
      throw std::invalid_argument("低頻度 TF の補正には simulation_freshness が必要です");
    }

    output_ = create_publisher<Status>("/localization/status", 10);
    hint_ = create_subscription<Hint>("/localization/pose_hint", 10,
      [this](const Hint & msg, const rclcpp::MessageInfo & info) {on_hint(msg, info);});
    diagnostics_ = create_subscription<Diagnostics>("/diagnostics", rclcpp::SensorDataQoS(),
      [this](const Diagnostics & msg, const rclcpp::MessageInfo & info) {on_diagnostic(msg, info);});
    odometry_ = create_subscription<Odometry>("/visual_slam/tracking/odometry", rclcpp::SensorDataQoS(),
      [this](const Odometry & msg, const rclcpp::MessageInfo & info) {on_odometry(msg, info);});
    vo_metric_ = monitor_.add("vo_odom", "receive", odometry_->get_topic_name());
    status_metric_ = monitor_.add("localization_status", "publish", output_->get_topic_name());
    transforms_ = create_subscription<Transforms>("/tf", rclcpp::SensorDataQoS(),
      [this](const Transforms & msg, const rclcpp::MessageInfo & info) {on_transform(msg, info);});
    for (std::size_t side = 0; side < cameras_.size(); ++side) {
      cameras_[side] = create_subscription<Camera>(camera_topics_[side], rclcpp::SensorDataQoS(),
        [this, side](const Camera & msg, const rclcpp::MessageInfo & info) {
          if (!source(side == 0 ? "left" : "right", info)) {return;}
          const bool matches = camera_info_frame_matches(
            side, camera_topics_, camera_frames_, msg.header.frame_id, msg.p[3]) &&
            msg.width == width_ && msg.height == height_;
          state_.camera(side, stamp_ns(msg.header.stamp), arrival_time(), matches);
          publish();
        });
    }
    const auto heartbeat = [this]() {
      state_.clock(get_clock()->now().nanoseconds());
      publish(true);
    };
    timer_ = simulation_freshness_ ?
      rclcpp::create_timer(this, get_clock(), 100ms, heartbeat) :
      create_wall_timer(100ms, heartbeat);
  }

private:
  atd_monitoring::Monitor monitor_{*this};
  atd_monitoring::Metric vo_metric_, status_metric_;

  template<typename T>
  T fixed(const std::string & key, const T & fallback)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(key, fallback, descriptor);
  }

  double arrival_time() const
  {
    if (simulation_freshness_) {return get_clock()->now().seconds();}
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  bool source(const std::string & stream, const rclcpp::MessageInfo & info)
  {
    state_.clock(get_clock()->now().nanoseconds());
    std::array<uint8_t, RMW_GID_STORAGE_SIZE> gid;
    const auto & raw = info.get_rmw_message_info().publisher_gid.data;
    std::copy(std::begin(raw), std::end(raw), gid.begin());
    const bool valid = state_.source(stream, gid);
    if (!valid) {publish();}
    return valid;
  }

  void on_hint(const Hint & msg, const rclcpp::MessageInfo & info)
  {
    if (msg.header.frame_id != map_frame_ || !source("VGL", info) ||
      !rigid(msg.pose.pose.position, msg.pose.pose.orientation))
    {
      return;
    }
    state_.hint(stamp_ns(msg.header.stamp));
    publish();
  }

  void on_diagnostic(const Diagnostics & msg, const rclcpp::MessageInfo & info)
  {
    for (const auto & status : msg.status) {
      if (status.hardware_id != "visual_slam" || !source("cuVSLAM diagnostics", info)) {continue;}
      std::string localized;
      bool vo_ok = false;
      for (const auto & value : status.values) {
        if (value.key == "localized_in_exist_map") {localized = value.value;}
        if (value.key == "vo_status") {vo_ok = value.value == "OK";}
      }
      const bool was_registered = state_.registered();
      state_.diagnostic(stamp_ns(msg.header.stamp), arrival_time(), localized, vo_ok);
      if (state_.registered() && !was_registered) {
        RCLCPP_INFO_STREAM(get_logger(),
          "保存地図の照合成功を診断で確認 map=" << map_id_ << " session=" << session_ <<
          " epoch=" << state_.epoch() << " hint_stamp_ns=" << state_.hint_stamp() <<
          " diagnostic_stamp_ns=" << state_.registration_stamp() << " localized_in_exist_map=Yes vo_status=OK");
      }
      publish();
    }
  }

  void on_transform(const Transforms & msg, const rclcpp::MessageInfo & info)
  {
    for (const auto & tf : msg.transforms) {
      if (tf.header.frame_id != map_frame_ || tf.child_frame_id != odom_frame_ ||
        !source("map→odom", info))
      {
        continue;
      }
      const auto pose = rigid(tf.transform.translation, tf.transform.rotation);
      if (!pose) {continue;}
      state_.transform(stamp_ns(tf.header.stamp), arrival_time(), *pose);
      publish();
    }
  }

  void on_odometry(const Odometry & msg, const rclcpp::MessageInfo & info)
  {
    auto scope = vo_metric_.receive(msg.header.stamp, info);
    if (msg.header.frame_id != odom_frame_ || msg.child_frame_id != base_frame_ ||
      !source("VO", info))
    {
      return;
    }
    const auto pose = rigid(msg.pose.pose.position, msg.pose.pose.orientation);
    if (!pose) {return;}
    state_.odometry(stamp_ns(msg.header.stamp), arrival_time(), *pose,
      msg.twist.twist.linear.x, msg.twist.twist.angular.z);
    publish();
  }

  void publish(bool heartbeat = false)
  {
    const bool was_registered = state_.registered();
    const auto result = state_.next_status(arrival_time(), heartbeat);
    if (state_.uses_vgl() && state_.registered() && !was_registered) {
      RCLCPP_INFO_STREAM(get_logger(), "VGL の地図補正と VO を確認 map=" << map_id_ <<
        " session=" << session_ << " epoch=" << state_.epoch() <<
        " correction_stamp_ns=" << state_.registration_stamp());
    }
    if (!result) {return;}
    Status msg;
    msg.header.frame_id = map_frame_;
    msg.map_id = map_id_;
    msg.map_sha256 = map_sha_;
    msg.hdmap_sha256 = hdmap_sha_;
    msg.session_id = session_;
    msg.epoch = state_.epoch();
    msg.state = result->state;
    msg.reason = result->reason;
    auto & p = msg.pose.position;
    auto & q = msg.pose.orientation;
    if (result->observation) {
      const auto & sample = *result->observation;
      msg.header.stamp = rclcpp::Time(sample.stamp);
      std::tie(p.x, p.y, p.z) =
        std::tie(sample.pose.xyz[0], sample.pose.xyz[1], sample.pose.xyz[2]);
      std::tie(q.x, q.y, q.z, q.w) =
        std::tie(sample.pose.xyzw[0], sample.pose.xyzw[1], sample.pose.xyzw[2], sample.pose.xyzw[3]);
      msg.speed_mps = sample.speed;
      msg.yaw_rate_rps = sample.yaw_rate;
    } else {
      msg.header.stamp = get_clock()->now();
      const double nan = std::numeric_limits<double>::quiet_NaN();
      p.x = p.y = p.z = q.x = q.y = q.z = q.w = msg.speed_mps = msg.yaw_rate_rps = nan;
    }
    auto scope = status_metric_.start(msg.header.stamp, msg.state == "tracking");
    output_->publish(msg);
  }

  std::string map_id_, map_sha_, hdmap_sha_, map_frame_, odom_frame_, base_frame_;
  std::array<std::string, 2> camera_topics_, camera_frames_;
  int64_t width_, height_;
  bool simulation_freshness_, sparse_;
  TrackingState state_;
  std::string session_;
  rclcpp::Publisher<Status>::SharedPtr output_;
  rclcpp::Subscription<Hint>::SharedPtr hint_;
  rclcpp::Subscription<Diagnostics>::SharedPtr diagnostics_;
  rclcpp::Subscription<Odometry>::SharedPtr odometry_;
  rclcpp::Subscription<Transforms>::SharedPtr transforms_;
  std::array<rclcpp::Subscription<Camera>::SharedPtr, 2> cameras_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace atd_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<atd_localization::LocalizationMonitor>(rclcpp::NodeOptions{}));
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("atd_localization_monitor"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
