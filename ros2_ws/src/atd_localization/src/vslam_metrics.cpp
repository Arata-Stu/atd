#include "atd_monitoring/monitor.hpp"
#include "isaac_ros_visual_slam_interfaces/msg/visual_slam_status.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace atd_localization
{
class VslamMetrics : public rclcpp::Node
{
  using Odometry = nav_msgs::msg::Odometry;
  using Status = isaac_ros_visual_slam_interfaces::msg::VisualSlamStatus;
  static constexpr auto odom_topic = "/visual_slam/tracking/odometry";
  static constexpr auto status_topic = "/visual_slam/status";

public:
  explicit VslamMetrics(const rclcpp::NodeOptions & options)
  : Node("vslam_metrics", options)
  {
    odometry_ = create_subscription<Odometry>(odom_topic, rclcpp::SensorDataQoS(),
      [this](Odometry::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        auto scope = odom_.receive(msg->header.stamp, info);
      });
    status_ = create_subscription<Status>(status_topic, rclcpp::SensorDataQoS(),
      [this](Status::ConstSharedPtr msg) {
        callback_.duration_seconds(msg->node_callback_execution_time);
        track_.duration_seconds(msg->track_execution_time);
      });
  }

private:
  atd_monitoring::Monitor monitor_{*this};
  atd_monitoring::Metric odom_{monitor_.add("vo_odom", "receive", odom_topic)};
  atd_monitoring::Metric callback_{monitor_.add("vo_callback", "process", status_topic)};
  atd_monitoring::Metric track_{monitor_.add("vo_track", "process", status_topic)};
  rclcpp::Subscription<Odometry>::SharedPtr odometry_;
  rclcpp::Subscription<Status>::SharedPtr status_;
};
}  // namespace atd_localization

RCLCPP_COMPONENTS_REGISTER_NODE(atd_localization::VslamMetrics)
