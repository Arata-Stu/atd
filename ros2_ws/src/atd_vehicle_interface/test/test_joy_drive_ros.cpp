#include "../src/joy_drive_node.hpp"

#include <cassert>
#include <chrono>
#include <functional>
#include <thread>
#include <unistd.h>

#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
using namespace std::chrono_literals;
using atd_vehicle_interface::BoardSample;
using atd_vehicle_interface::wall_ns;
using Command = atd_interfaces::msg::DriveCommand;
using Status = atd_interfaces::msg::JoyDriveStatus;

struct MockBoard
{
  static inline int arm_requests{}, disables{}, drives{};
  static inline double steering{}, throttle{};
  bool is_open{};
  std::optional<BoardSample> sample;
  const std::string id{"1234567890abcdef"};
  uint32_t path{}, sequence{};

  bool connected() const {return is_open;}
  const std::string & serial() const {return id;}
  void open(const std::string &, const std::string &, bool) {is_open = true;}
  void close() {is_open = false; sample.reset();}
  std::optional<BoardSample> poll()
  {
    sample = BoardSample{{++sequence, 1500, 1500, 1900, 1500, 1500, 6000, 1, path, 0}, wall_ns(), true};
    return sample;
  }
  const std::optional<BoardSample> & latest_report() const {return sample;}
  bool arm() {++arm_requests; path = 2; return true;}
  void disarm() {++disables; path = 0;}
  bool drive(double s, double t) {++drives; steering = s; throttle = t; return true;}
};
}

int main(int argc, char ** argv)
{
  const auto domain = std::to_string(70 + getpid() % 25);
  setenv("ROS_DOMAIN_ID", domain.c_str(), 1);
  rclcpp::init(argc, argv);
  auto driver = std::make_shared<atd_vehicle_interface::JoyDrive<MockBoard>>(rclcpp::NodeOptions());
  auto joy = std::make_shared<rclcpp::Node>("atd_joy_node");
  auto teleop = std::make_shared<rclcpp::Node>("atd_teleop_node");
  auto bag = std::make_shared<rclcpp::Node>("rosbag2_player");
  const auto joy_pub = joy->create_publisher<sensor_msgs::msg::Joy>("joy", 1);
  const auto ready = joy->create_publisher<std_msgs::msg::Bool>("joy/ready", 1);
  const auto joy_state = joy->create_publisher<std_msgs::msg::String>("joy/status", 1);
  const auto drive = teleop->create_publisher<Command>("teleop/drive_command", 10);
  std::optional<Status> latest;
  const auto feedback = joy->create_subscription<Status>("vehicle/joy_drive/status", rclcpp::QoS(1).best_effort(),
    [&](Status::ConstSharedPtr message) {latest = *message;});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(driver);
  executor.add_node(joy);
  executor.add_node(teleop);
  executor.add_node(bag);
  Command cmd;
  cmd.source = "joy";
  cmd.valid = true;
  cmd.header.frame_id = "atd_gamepad";

  const auto wait = [&](const auto & condition, bool emit = false) {
    const auto until = std::chrono::steady_clock::now() + 5s;
    while (!condition() && std::chrono::steady_clock::now() < until) {
      if (emit) {
        cmd.header.stamp = joy->now();
        drive->publish(cmd);
      }
      executor.spin_some();
      std::this_thread::sleep_for(2ms);
    }
    if (!condition()) {throw std::runtime_error("Joy drive graph test timed out");}
  };
  wait([&]() {return drive->get_subscription_count() == 1;});
  wait([&]() {return MockBoard::drives > 0 && latest && latest->joy_active;}, true);
  if (MockBoard::arm_requests != 1 || latest->serial != "1234567890abcdef" ||
    latest->session_id.empty() || !latest->has_report || latest->active_path != 2)
  {
    throw std::runtime_error("Joy drive did not enter HOST with verified neutral");
  }
  cmd.steering = -.5;
  cmd.throttle = .25;
  wait([&]() {return MockBoard::steering == -.5 && MockBoard::throttle == .25;}, true);
  auto conflicting = bag->create_publisher<sensor_msgs::msg::Joy>("joy", 1);
  wait([&]() {return MockBoard::disables == 1 && latest && !latest->joy_active;}, true);
  rclcpp::shutdown();
}
