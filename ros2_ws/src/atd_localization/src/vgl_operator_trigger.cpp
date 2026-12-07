#include <chrono>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <string>

#include "atd_interfaces/msg/operator_event.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace atd_localization
{
class VglOperatorTrigger : public rclcpp::Node
{
public:
  VglOperatorTrigger()
  : Node("atd_vgl_operator_trigger")
  {
    client_ = create_client<Trigger>("/localization/request_hint");
    const auto qos = rclcpp::QoS(10).reliable().durability_volatile();
    joy_ = create_subscription<Event>("/teleop/events", qos,
      [this](Event::ConstSharedPtr event) {request(*event, "joy");});
    propo_ = create_subscription<Event>("/rc/events", qos,
      [this](Event::ConstSharedPtr event) {request(*event, "propo");});
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
      if (pending_ && std::chrono::steady_clock::now() >= deadline_) {
        client_->remove_pending_request(*pending_);
        pending_.reset();
        RCLCPP_WARN(get_logger(), "cuVGL trigger service did not acknowledge the request");
      }
    });
  }

private:
  using Event = atd_interfaces::msg::OperatorEvent;
  using Trigger = std_srvs::srv::Trigger;

  void request(const Event & event, const char * source)
  {
    if (event.action != Event::VGL_TRIGGER || event.source != source || pending_) {return;}
    const auto & stamp = event.header.stamp;
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) {return;}
    const auto stamp_ns = static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
    const auto age_ns = now().nanoseconds() - stamp_ns;
    if (age_ns < 0 || age_ns > 1000000000LL) {return;}
    if (!client_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "cuVGL trigger service unavailable (%s)", source);
      return;
    }

    try {
      const auto sent = client_->async_send_request(std::make_shared<Trigger::Request>(),
        [this, source = event.source](rclcpp::Client<Trigger>::SharedFuture future) {
          pending_.reset();
          const auto response = future.get();
          if (response->success) {
            RCLCPP_INFO(get_logger(), "cuVGL accepted a new localization request (%s)", source.c_str());
          } else {
            RCLCPP_WARN(get_logger(), "cuVGL rejected the localization request (%s): %s",
              source.c_str(), response->message.c_str());
          }
        });
      pending_ = sent.request_id;
      deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    } catch (const std::exception & error) {
      RCLCPP_WARN(get_logger(), "Failed to send the cuVGL trigger request: %s", error.what());
    }
  }

  rclcpp::Client<Trigger>::SharedPtr client_;
  rclcpp::Subscription<Event>::SharedPtr joy_, propo_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::optional<int64_t> pending_;
  std::chrono::steady_clock::time_point deadline_;
};
}  // namespace atd_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<atd_localization::VglOperatorTrigger>());
  rclcpp::shutdown();
  return 0;
}
