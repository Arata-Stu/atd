#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "gazebo_log_rows.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
using namespace atd_bringup::gazebo_log;
using Odometry = nav_msgs::msg::Odometry;
using JointState = sensor_msgs::msg::JointState;
using String = std_msgs::msg::String;

class JsonLines
{
public:
  explicit JsonLines(const std::filesystem::path & path)
  : file_(std::fopen(path.c_str(), "wx"), &std::fclose)
  {
    if (!file_) {
      throw std::runtime_error("試行のログを新規作成できません: " + path.string());
    }
  }

  void write(const Json & row)
  {
    const auto data = row.dump() + '\n';
    if (std::fwrite(data.data(), 1, data.size(), file_.get()) != data.size() ||
      std::fflush(file_.get()) != 0)
    {
      throw std::runtime_error("試行ログを書き込めません");
    }
  }

private:
  std::unique_ptr<std::FILE, decltype(&std::fclose)> file_;
};

Json read_reference(const std::filesystem::path & folder)
{
  std::ifstream input(folder / "closed_loop.reference.json");
  if (!input) {
    throw std::runtime_error("closed_loop.reference.json を読み込めません");
  }
  return Json::parse(input);
}

class ClosedLoopLog : public rclcpp::Node
{
public:
  explicit ClosedLoopLog(const std::filesystem::path & folder)
  : Node("atd_gazebo_closed_loop_log"), reference_(read_reference(folder)),
    lines_(folder / "closed_loop.lines.jsonl"), loc_(folder / "closed_loop.localization.jsonl"),
    ekf_(folder / "closed_loop.ekf.jsonl"), vo_(folder / "closed_loop.vo.jsonl"),
    commands_(folder / "closed_loop.commands.jsonl"), timing_(folder / "closed_loop.vslam.jsonl")
  {
    ekf_sub_ = create_subscription<Odometry>(
      "/localization/rpm_imu/odom", 100, [this](Odometry::ConstSharedPtr msg) {record_odom(*msg, ekf_);});
    vo_sub_ = create_subscription<Odometry>(
      "/visual_slam/tracking/odometry", rclcpp::SensorDataQoS(),
      [this](Odometry::ConstSharedPtr msg) {record_odom(*msg, vo_);});
    command_sub_ = create_subscription<JointState>(
      "/atd/gazebo/actuators", 100, [this](JointState::ConstSharedPtr msg) {
        if (msg->header.frame_id == "base_link" &&
          msg->name == std::vector<std::string>{"steering", "throttle", "enable"} &&
          msg->position.size() == 3 && msg->position[2] == 1. && std::isfinite(msg->position[0]))
        {
          commands_.write({{"stamp_ns", stamp_ns(msg->header.stamp)}, {"steering_rad", msg->position[0]}});
        }
      });
    line_sub_ = create_subscription<String>(
      "/atd/gazebo/reference_line", rclcpp::QoS(10).transient_local(),
      [this](String::ConstSharedPtr msg) {record_line(*msg);});
    loc_sub_ = create_subscription<Localization>(
      "/localization/status", 100, [this](Localization::ConstSharedPtr msg) {loc_.write(localization_row(*msg, now().nanoseconds(), reference_));});
    timing_sub_ = create_subscription<Slam>(
      "/visual_slam/status", 100, [this](Slam::ConstSharedPtr msg) {
        timing_.write(vslam_row(*msg));
      });
  }

private:
  void record_line(const String & msg)
  {
    Json event;
    try {
      event = Json::parse(msg.data);
      const auto & stamp = event.at("stamp_ns");
      if (!stamp.is_number_integer() ||
        (stamp.is_number_unsigned() ?
        stamp.get<uint64_t>() > static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) :
        stamp.get<int64_t>() < 0))
      {
        throw std::invalid_argument("参照ライン選択時刻が不正です");
      }
      for (auto key : {"map_id", "map_sha256", "hdmap_sha256"}) {
        if (reference_.value(key, std::string{}).empty() || reference_.at(key) != event.at(key)) {
          throw std::invalid_argument("参照ラインの地図 ID・版が一致しません");
        }
      }
      const auto line = event.at("line").get<std::string>();
      if (line != "raceline" && line != "centerline" && line != "custom") {
        throw std::invalid_argument("選択した参照ラインはこの走行地図で使用できません");
      }
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
      return;
    }
    lines_.write({{"stamp_ns", event.at("stamp_ns")}, {"line", event.at("line")}});
  }

  static void record_odom(const Odometry & msg, JsonLines & output)
  {
    const auto & p = msg.pose.pose.position;
    const auto & q = msg.pose.pose.orientation;
    if (msg.child_frame_id == "base_link" && !msg.header.frame_id.empty() &&
      finite(p) && std::abs(norm(q) - 1.) <= .01)
    {
      output.write({
        {"stamp_ns", stamp_ns(msg.header.stamp)}, {"frame", msg.header.frame_id},
        {"xyz", {p.x, p.y, p.z}}, {"xyzw", {q.x, q.y, q.z, q.w}}});
    }
  }

  Json reference_;
  JsonLines lines_, loc_, ekf_, vo_, commands_, timing_;
  rclcpp::Subscription<Odometry>::SharedPtr ekf_sub_, vo_sub_;
  rclcpp::Subscription<JointState>::SharedPtr command_sub_;
  rclcpp::Subscription<String>::SharedPtr line_sub_;
  rclcpp::Subscription<Localization>::SharedPtr loc_sub_;
  rclcpp::Subscription<Slam>::SharedPtr timing_sub_;
};
}  // namespace

int main(int argc, char ** argv)
{
  const auto arguments = rclcpp::init_and_remove_ros_arguments(argc, argv);
  constexpr const char * usage = "使い方: gazebo_closed_loop_log RUN_DIR [--ros-args ...]";
  if (arguments.size() == 2 && (arguments[1] == "--help" || arguments[1] == "-h")) {
    std::puts(usage);
    rclcpp::shutdown();
    return 0;
  }
  int code = 0;
  try {
    if (arguments.size() != 2) {
      throw std::invalid_argument(usage);
    }
    rclcpp::spin(std::make_shared<ClosedLoopLog>(arguments[1]));
  } catch (const std::exception & error) {
    std::fprintf(stderr, "%s\n", error.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
