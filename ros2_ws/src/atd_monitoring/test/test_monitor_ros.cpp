#include "atd_monitoring/monitor.hpp"

#include <cassert>
#include <chrono>
#include <cstdlib>
#include <string>
#include <thread>
#include <unistd.h>

#include <nlohmann/json.hpp>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

int main(int argc, char ** argv)
{
  using namespace std::chrono_literals;
  using Message = std_msgs::msg::String;
  rclcpp::init(argc, argv);
  {
    const auto id = std::to_string(::getpid());
    const auto topic = "/atd/monitor_test_" + id;
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true);
    options.arguments({"--ros-args", "-r", "/atd/monitoring/metrics:=" + topic});
    const auto node = std::make_shared<rclcpp::Node>("test_monitor_" + id, options);
    ::setenv("ATD_MONITORING", "off", 1);
    atd_monitoring::Monitor off(*node);
    assert(node->count_publishers(topic) == 0);
    ::setenv("ATD_MONITORING_SESSION", id.c_str(), 1);
    ::setenv("ATD_MONITORING", "light", 1);
    ::setenv("ATD_MONITORING_LIMITS", R"({"sample":{"age_p99_ms":40,"duration_p99_ms":10,"min_hz":50}})", 1);
    atd_monitoring::Monitor on(*node);
    const auto metric = on.add("sample", "receive", "~/sample");
    const auto track = on.add("track", "process");
    bool matched = false;
    rclcpp::SubscriptionOptions transport;
    transport.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    const auto reports = node->create_subscription<Message>(topic, rclcpp::QoS(2).best_effort(),
      [&](Message::ConstSharedPtr msg) {
        const auto doc = nlohmann::json::parse(msg->data);
        assert(doc.at("session") == id && doc.at("seq") > 0);
        const auto & row = doc.at("metrics").at(0);
        if (row.at("count") == 0) {return;}
        assert(row.at("ipc") == row.at("count") && row.at("dds") == 0);
        assert(row.at("age_ms").at("count") == row.at("count"));
        assert(row.at("age_ms").at("limit_ms") == 40);
        assert(row.at("age_ms").at("exceeded") == row.at("count"));
        assert(row.at("duration_ms").at("limit_ms") == 10);
        assert(!row.at("period_ms").contains("exceeded"));
        assert(row.at("delivery_ms").is_null() && row.at("duration_ms").at("min") >= 0.);
        const auto & durations = doc.at("metrics").at(1).at("duration_ms");
        if (durations.at("count") == 0) {return;}
        assert(durations.at("min") == 2.5 && durations.at("max") == 2.5);
        matched = true;
      }, transport);
    const auto sub = node->create_subscription<Message>("~/sample", 5,
      [&](Message::ConstSharedPtr, const rclcpp::MessageInfo & info) {
        track.duration_seconds(-1.);
        track.duration_seconds(0.0025);
        auto scope = metric.receive(node->now() - rclcpp::Duration(1s), info);
      });
    const auto pub = node->create_publisher<Message>("~/sample", 5);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const auto deadline = std::chrono::steady_clock::now() + 8s;
    while (!matched && std::chrono::steady_clock::now() < deadline) {
      pub->publish(std::make_unique<Message>());
      executor.spin_some();
      std::this_thread::sleep_for(10ms);
    }
    assert(matched);
  }
  rclcpp::shutdown();
}
