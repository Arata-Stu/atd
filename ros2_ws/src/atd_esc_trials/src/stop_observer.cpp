#include <chrono>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>

#include "atd_esc_trials/stop_evidence.hpp"
#include "atd_interfaces/msg/localization_status.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("atd_esc_trial_stop_observer");
  atd_esc_trials::StopEvidence check;
  std::string confirmation;
  auto subscription = node->create_subscription<atd_interfaces::msg::LocalizationStatus>(
    "/localization/status", 1,
    [&](atd_interfaces::msg::LocalizationStatus::ConstSharedPtr msg) {
      const auto received = std::chrono::steady_clock::now().time_since_epoch();
      if (!check.observe(
          rclcpp::Time(msg->header.stamp).nanoseconds(), node->now().nanoseconds(),
          std::chrono::duration_cast<std::chrono::nanoseconds>(received).count(),
          msg->state, msg->session_id, msg->epoch, msg->map_id, msg->speed_mps, msg->yaw_rate_rps))
      {
        confirmation.clear();
        return;
      }
      std::ostringstream text;
      text << std::fixed << std::setprecision(3)
           << "localization で停止を推定 (vx=" << msg->speed_mps
           << " m/s, wz=" << msg->yaw_rate_rps << " rad/s, epoch=" << msg->epoch << ")";
      confirmation = text.str();
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::cout << "ready" << std::endl;
  for (std::string line; rclcpp::ok() && std::getline(std::cin, line); ) {
    if (line == "begin") {
      check.begin(node->now().nanoseconds());
      confirmation.clear();
    } else if (line == "poll") {
      // Match the original observer's one callback per trial iteration.
      executor.spin_once(std::chrono::nanoseconds(0));
    } else {
      rclcpp::shutdown();
      return 2;
    }
    std::cout << confirmation << std::endl;
  }
  rclcpp::shutdown();
}
