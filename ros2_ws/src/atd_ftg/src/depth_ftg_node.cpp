#include "atd_monitoring/monitor.hpp"
#include "atd_ftg/planner.hpp"
#include "atd_ftg/preview.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace atd_ftg
{
namespace
{
using Image = sensor_msgs::msg::Image;
using Imu = sensor_msgs::msg::Imu;
using CameraInfo = sensor_msgs::msg::CameraInfo;
using Odometry = nav_msgs::msg::Odometry;
using Twist = geometry_msgs::msg::TwistStamped;
using Status = std_msgs::msg::String;
using Stamp = builtin_interfaces::msg::Time;

int64_t stamp_ns(const Stamp & stamp)
{
  return stamp.sec * 1'000'000'000LL + stamp.nanosec;
}

bool fresh(const Stamp & stamp, int64_t now_ns)
{
  const auto timestamp = stamp_ns(stamp);
  return timestamp > 0 && timestamp <= now_ns && now_ns - timestamp <= COMMAND_AGE_NS;
}

DepthEncoding depth_encoding(const std::string & encoding)
{
  if (encoding == "32FC1") {
    return DepthEncoding::Float32Metres;
  }
  if (encoding == "16UC1") {
    return DepthEncoding::UInt16Millimetres;
  }
  throw std::invalid_argument("Depth encoding は 32FC1 または 16UC1 が必要です");
}
}  // namespace

class DepthFTGNode : public rclcpp::Node
{
public:
  explicit DepthFTGNode(const rclcpp::NodeOptions & options)
  : Node("depth_ftg", options), transforms_(get_clock()),
    listener_(transforms_, tf2_ros::TransformListener::RequiredInterfaces(
        get_node_base_interface(), get_node_logging_interface(),
        get_node_parameters_interface(), get_node_topics_interface()), false)
  {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    base_ = declare_parameter("base_frame", std::string("base_link"), fixed);
    allow_far_clip_ = declare_parameter("allow_far_clip", false, fixed);
    depth_preview_ = declare_parameter("depth_preview", false, fixed);
    eye_level_ = declare_parameter("eye_level", false, fixed);
    vertical_scan_ = declare_parameter("vertical_scan", false, fixed) || eye_level_;
    depth_filter_ = declare_parameter("depth_filter", false, fixed) || vertical_scan_;
    show_obstacles_ = declare_parameter("publish_obstacles", false, fixed);
    const auto frequency = declare_parameter("planning_hz", 20., fixed);
    if (!(std::isfinite(frequency) && frequency > 0. && frequency <= 1e9)) {
      throw std::invalid_argument("planning_hz は有限の正数が必要です");
    }
    Settings settings;
    settings.wheelbase = declare_parameter("wheelbase", settings.wheelbase, fixed);
    settings.steering_limit = declare_parameter("steering_limit", settings.steering_limit, fixed);
    settings.speed_limit = declare_parameter("speed_limit", settings.speed_limit, fixed);
    settings.speed_tau = declare_parameter("speed_tau", settings.speed_tau, fixed);
    settings.deceleration = declare_parameter("deceleration", settings.deceleration, fixed);
    settings.vehicle_length = declare_parameter("vehicle_length", settings.vehicle_length, fixed);
    settings.vehicle_width = declare_parameter("vehicle_width", settings.vehicle_width, fixed);
    settings.rear_axle_to_rear =
      declare_parameter("rear_axle_to_rear", settings.rear_axle_to_rear, fixed);
    settings.body_height = declare_parameter("body_height", settings.body_height, fixed);
    rear_axle_height_ = declare_parameter("rear_axle_height", .0325, fixed);
    if (base_.empty() || !std::isfinite(rear_axle_height_) ||
      rear_axle_height_ <= 0. || rear_axle_height_ >= settings.body_height)
    {
      throw std::invalid_argument("FTG の車体寸法・操舵・速度設定が不正です");
    }
    settings.tuning = Tuning::parse(declare_parameter("ftg_tuning", settings.tuning.values()));
    declare_parameter("ftg_compare", std::vector<int64_t>{});
    planner_.emplace(settings);
    validation_ = add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        try {
          for (const auto & param : params) {
            if (param.get_name() == "ftg_tuning") {
              Tuning::parse(param.as_integer_array());
            } else if (param.get_name() == "ftg_compare") {
              const auto & values = param.as_integer_array();
              if (!values.empty()) {
                if (values.size() != 6) {throw std::invalid_argument("FTG 比較要求が不正です");}
                Tuning::parse(std::span<const int64_t>(values).first(5));
              }
            }
          }
        } catch (const std::exception & e) {
          result.successful = false;
          result.reason = e.what();
        }
        return result;
      });
    // A launch override must never activate a comparison on its own.
    last_compare_ = get_parameter("ftg_compare").as_integer_array();

    const auto sensor = rclcpp::SensorDataQoS().keep_last(1);
    if (declare_parameter("floor_imu", false, fixed) && depth_preview_) {
      floor_imu_.emplace();
      const auto imu_qos = rclcpp::SensorDataQoS().keep_last(128);
      accel_sub_ = create_subscription<Imu>("~/accel", imu_qos, [this](Imu::ConstSharedPtr m) {
          const auto & a = m->linear_acceleration;
          floor_imu_->push(true, m->header.frame_id, stamp_ns(m->header.stamp),
            {a.x, a.y, a.z}, m->linear_acceleration_covariance[0] >= 0.);
        });
      gyro_sub_ = create_subscription<Imu>("~/gyro", imu_qos, [this](Imu::ConstSharedPtr m) {
          const auto & w = m->angular_velocity;
          floor_imu_->push(false, m->header.frame_id, stamp_ns(m->header.stamp),
            {w.x, w.y, w.z}, m->angular_velocity_covariance[0] >= 0.);
        });
    }
    depth_sub_ = create_subscription<Image>(
      "~/depth", sensor, [this](Image::ConstSharedPtr message, const rclcpp::MessageInfo & info) {
        auto scope = depth_metric_.receive(message->header.stamp, info, message->data.size());
        depth_ = std::move(message);
      });
    info_sub_ = create_subscription<CameraInfo>(
      "~/camera_info", sensor,
      [this](CameraInfo::ConstSharedPtr message) {calibration_ = std::move(message);});
    odometry_sub_ = create_subscription<Odometry>(
      "~/odometry", sensor, [this](Odometry::ConstSharedPtr message, const rclcpp::MessageInfo & info) {
        auto scope = odom_metric_.receive(message->header.stamp, info);
        odometry_ = std::move(message);
      });
    target_ = create_publisher<Twist>("~/target_twist", 1);
    status_ = create_publisher<Status>("~/status", 1);
    preview_ = create_publisher<Status>("~/preview", sensor);
    depth_metric_ = monitor_.add("ftg_depth", "receive", depth_sub_->get_topic_name());
    odom_metric_ = monitor_.add("ftg_odom", "receive", odometry_sub_->get_topic_name());
    update_metric_ = monitor_.add("ftg_update", "process");
    target_metric_ = monitor_.add("ftg_target", "publish", target_->get_topic_name());
    timer_ = rclcpp::create_timer(
      get_clock(), std::chrono::duration<double>(1. / frequency),
      [this]() {update();}, nullptr, get_node_base_interface().get(),
      get_node_timers_interface().get());
  }

private:
  atd_monitoring::Monitor monitor_{*this};
  atd_monitoring::Metric depth_metric_, odom_metric_, update_metric_, target_metric_;

  CameraModel camera_model()
  {
    const auto time = rclcpp::Time(depth_->header.stamp, get_clock()->get_clock_type());
    const auto pose = transforms_.lookupTransform(base_, depth_->header.frame_id, time).transform;
    const auto & rotation = pose.rotation;
    const auto & translation = pose.translation;
    const auto & p = calibration_->p;
    return CameraModel{depth_->width, depth_->height, p[0], p[5], p[2], p[6],
      {translation.x, translation.y, translation.z + rear_axle_height_},
      optical_axes({rotation.x, rotation.y, rotation.z, rotation.w})};
  }

  std::optional<FloorImu> floor_observation()
  {
    if (!floor_imu_) {return std::nullopt;}
    const auto & frame = floor_imu_->accel_frame();
    if (frame.empty()) {return FloorImu{"accel"};}
    const auto t = stamp_ns(depth_->header.stamp);
    if (odometry_ && odometry_->child_frame_id == base_ &&
      std::abs(stamp_ns(odometry_->header.stamp) - t) <= COMMAND_AGE_NS &&
      std::abs(odometry_->twist.twist.linear.x) > .02)
    {
      return FloorImu{"motion"};
    }
    try {
      const auto q = transforms_.lookupTransform(base_, frame,
        rclcpp::Time(depth_->header.stamp, get_clock()->get_clock_type())).transform.rotation;
      return floor_imu_->measure(t, optical_axes({q.x, q.y, q.z, q.w}));
    } catch (const tf2::TransformException &) {
      return FloorImu{"tf"};
    } catch (const std::invalid_argument &) {
      return FloorImu{"tf"};
    }
  }

  std::string sample_depth(const Plan & plan)
  {
    if (!depth_preview_) {return {};}
    if (!depth_ || !calibration_ || depth_->header.frame_id.empty() ||
      depth_->header.frame_id != calibration_->header.frame_id ||
      depth_->width != calibration_->width || depth_->height != calibration_->height ||
      !fresh(depth_->header.stamp, get_clock()->now().nanoseconds())) {return "null";}
    try {
      // While waiting for the first RPM pulse, inspect the camera without supplying
      // a synthetic odometry sample or reusing the previous transform.
      const auto model = plan.state == "waiting_input" ? camera_model() : camera_model_.value();
      const DepthView image(depth_->width, depth_->height, depth_->step,
        depth_encoding(depth_->encoding), depth_->is_bigendian, depth_->data);
      return depth_json(image, model, stamp_ns(depth_->header.stamp),
        rear_axle_height_, planner_->settings().body_height, floor_observation());
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Depth 表示待ち %s", error.what());
      return "null";
    }
  }

  void refresh_tuning()
  {
    // Read both post-commit values together, before processing a frame.
    const auto params = get_parameters({"ftg_tuning", "ftg_compare"});
    const auto active = Tuning::parse(params[0].as_integer_array());
    if (active != planner_->settings().tuning) {
      auto settings = planner_->settings();
      settings.tuning = active;
      planner_.emplace(settings);
      corridor_width_ = {};
      trial_.reset();
    }
    const auto & request = params[1].as_integer_array();
    if (request != last_compare_) {
      last_compare_ = request;
      trial_.reset();
      if (request.size() == 6) {
        auto settings = planner_->settings();
        settings.tuning = Tuning::parse(std::span<const int64_t>(request).first(5));
        trial_.emplace(settings);
        compare_until_ = std::chrono::steady_clock::now() + std::chrono::seconds(20);
      }
    }
    if (trial_ && std::chrono::steady_clock::now() >= compare_until_) {trial_.reset();}
  }

  void publish_preview(
    const Stamp & stamp, const Plan & plan, const std::vector<XYZ> & obstacles, double speed)
  {
    using namespace std::chrono_literals;
    const auto now = std::chrono::steady_clock::now();
    if (now - last_preview_ < 200ms ||
      preview_->get_subscription_count() + preview_->get_intra_process_subscription_count() == 0)
    {
      return;
    }
    last_preview_ = now;
    Status message;
    // Target already published. Compare on the same image and input state,
    // without touching the control path, cached corridor or live diagnostics.
    std::optional<Plan> alternative;
    if (trial_ && plan.state != "waiting_input" && depth_ && camera_) {
      const DepthView image(depth_->width, depth_->height, depth_->step,
        depth_encoding(depth_->encoding), depth_->is_bigendian, depth_->data);
      auto stats = plan.depth_filter;
      auto * filter = stats ? &*stats : nullptr;
      const auto & origin = camera_->origin();
      alternative = trial_->plan(obstacles,
        [&](double x, double y, double z) {return camera_->visible(image, x, y, z, filter);},
        speed, input_steering_, input_width_, XY{origin[0], origin[1]},
        filter && filter->scan ? &*filter->scan : nullptr);
    }
    message.data = preview_json(base_, stamp_ns(stamp), *planner_, plan, obstacles, speed,
      sample_depth(plan), trial_ ? &*trial_ : nullptr, alternative ? &*alternative : nullptr);
    preview_->publish(message);
  }

  void publish(
    const Stamp & stamp, const Plan & plan = {}, const std::vector<XYZ> & obstacles = {},
    double speed = 0.)
  {
    Twist message;
    message.header.frame_id = base_;
    message.header.stamp = stamp;
    message.twist.linear.x = plan.speed;
    message.twist.angular.z = plan.speed * std::tan(plan.steering) / planner_->settings().wheelbase;
    {
      auto scope = target_metric_.start(stamp, plan.state != "waiting_input");
      target_->publish(message);
    }
    // Record the decision before the preview is downsampled. Do not log every cycle.
    if (plan.speed <= 0.) {
      const auto now = std::chrono::steady_clock::now();
      if (positive_plans_ || now - last_warning_ >= std::chrono::seconds(1)) {
        last_warning_ = now;
        RCLCPP_WARN(get_logger(), "FTG 目標ゼロ [%s] %s 直前に目標速度が正だった回数 %u 回（連続） (plan_ns=%lld)",
          plan.state.c_str(), decision_summary(plan).c_str(), positive_plans_,
          static_cast<long long>(stamp_ns(stamp)));
      }
    }
    positive_plans_ = plan.speed > 0. ? positive_plans_ + 1 : 0;
    publish_preview(stamp, plan, obstacles, speed);
    if (status_->get_subscription_count() + status_->get_intra_process_subscription_count() == 0) {
      return;
    }

    std::ostringstream report;
    report.imbue(std::locale::classic());
    report << std::setprecision(std::numeric_limits<double>::max_digits10) <<
      "{\"state\":\"" << plan.state << "\",\"stamp_ns\":" << stamp_ns(stamp) <<
      ",\"steering_rad\":" << plan.steering << ",\"target_speed_mps\":" << plan.speed <<
      ",\"obstacle_voxels\":" << obstacles.size() << ",\"diagnostics\":" << diagnostics_json(plan);
    if (plan.state != "waiting_input") {
      report << ",\"clearance_m\":" << plan.clearance << ",\"gaps\":[";
      const char * separator = "";
      for (const auto & [low, high] : plan.gaps) {
        report << separator << '[' << low << ',' << high << ']';
        separator = ",";
      }
      report << ']';
    }
    if (plan.state == "tracking_gap") {
      report << ",\"center_mode\":\"" << plan.center_mode << "\"";
    }
    if (plan.boundary_foreground_rejected) {
      report << ",\"boundary_foreground_rejected\":" << *plan.boundary_foreground_rejected;
    }
    if (plan.corridor_width) {
      report << ",\"observed_corridor_width_m\":" << *plan.corridor_width;
    }
    if (plan.center_target) {
      report << ",\"center_target_m\":[" << (*plan.center_target)[0] << ',' <<
        (*plan.center_target)[1] << "],\"center_error_m\":" << *plan.center_error;
    }
    if (plan.wall_margin_deficit) {
      report << ",\"wall_margin_deficit_m\":" << *plan.wall_margin_deficit;
    }
    if (show_obstacles_) {
      report << ",\"obstacles\":[";
      const char * separator = "";
      for (const auto & [x, y, z] : obstacles) {
        report << separator << '[' << x << ',' << y << ',' << z << ']';
        separator = ",";
      }
      report << "],\"trajectory_m\":[";
      separator = "";
      if (plan.speed > 0.) {
        for (const auto & pose : planner_->arc(plan.steering)) {
          if (pose.distance > plan.clearance) {
            break;
          }
          report << separator << '[' << pose.x << ',' << pose.y << ']';
          separator = ",";
        }
      }
      report << ']';
    }
    report << '}';
    Status status;
    status.data = std::move(report).str();
    status_->publish(status);
  }

  void update()
  {
    auto scope = update_metric_.start();
    refresh_tuning();
    const auto now = get_clock()->now();
    auto wait = [&](const char * issue) {
        last_planned_.reset();
        Plan plan;
        plan.input_issue = issue;
        publish(now, plan);
      };
    const char * issue = nullptr;
    if (!depth_) {issue = "Depth 未受信";}
    else if (!calibration_) {issue = "CameraInfo 未受信";}
    else if (!odometry_) {issue = "車速未受信（RPM＋IMU 使用時は初回パルスとジャイロを確認）";}
    else if (depth_->header.frame_id.empty() || depth_->header.frame_id != calibration_->header.frame_id ||
      depth_->width != calibration_->width || depth_->height != calibration_->height)
    {
      issue = "Depth と CameraInfo のフレームまたは解像度が不一致";
    } else if (odometry_->child_frame_id != base_) {
      issue = "車速の車体フレームが不一致";
    } else if (!fresh(depth_->header.stamp, now.nanoseconds())) {
      issue = "Depth の時刻が無効または 150 ms 超過";
    } else if (!fresh(odometry_->header.stamp, now.nanoseconds())) {
      issue = "車速の時刻が無効または 150 ms 超過";
    }
    if (issue) {
      steering_ = 0.;
      return wait(issue);
    }
    const auto speed = odometry_->twist.twist.linear.x;
    const auto yaw_rate = odometry_->twist.twist.angular.z;
    if (!std::isfinite(speed) || !std::isfinite(yaw_rate) || speed < -.01) {
      return wait("車速・ヨーレートが無効または後退を検出");
    }
    if (depth_ == last_planned_) {
      return;
    }

    try {
      const DepthView image(depth_->width, depth_->height, depth_->step,
        depth_encoding(depth_->encoding), depth_->is_bigendian, depth_->data);
      const auto model = camera_model();
      if (!camera_model_ || model != *camera_model_) {
        camera_ = DepthProjection(model, planner_->settings().body_height, allow_far_clip_);
        camera_model_ = model;
      }
      // The scan mode uses only this frame and the current twist, even at rest.
      if (vertical_scan_) {steering_ = 0.;}
      if (speed > .05) {
        const auto & settings = planner_->settings();
        steering_ = std::clamp(std::atan(settings.wheelbase * yaw_rate / speed),
          -settings.steering_limit, settings.steering_limit);
      }
      DepthFilter statistics;
      auto * filter = depth_filter_ ? &statistics : nullptr;
      if (filter) {filter->floor = camera_->estimate_floor(image);}
      if (vertical_scan_) {statistics.scan.emplace();}
      const auto obstacles = camera_->obstacles(image, filter, eye_level_);
      const auto & origin = camera_->origin();
      const auto depth_ns = stamp_ns(depth_->header.stamp);
      input_steering_ = steering_;
      input_width_ = vertical_scan_ ? std::nullopt : corridor_width_.get(depth_ns);
      auto plan = planner_->plan(
        obstacles, [&](double x, double y, double z) {return camera_->visible(image, x, y, z, filter);},
        std::max(speed, 0.), input_steering_, input_width_,
        XY{origin[0], origin[1]}, statistics.scan ? &*statistics.scan : nullptr);
      if (filter) {plan.depth_filter = statistics;}
      steering_ = plan.steering;
      if (!vertical_scan_ && plan.corridor_width) {
        corridor_width_.observe(depth_ns, *plan.corridor_width);
      }
      last_planned_ = depth_;
      publish(depth_->header.stamp, plan, obstacles, std::max(speed, 0.));
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
      wait("カメラから車体への TF を取得できません");
    } catch (const std::invalid_argument & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
      wait("Depth データ形式またはカメラ設定が無効");
    }
  }

  tf2_ros::Buffer transforms_;
  tf2_ros::TransformListener listener_;
  std::string base_;
  double rear_axle_height_;
  bool allow_far_clip_, show_obstacles_, depth_preview_, depth_filter_, vertical_scan_, eye_level_;
  unsigned positive_plans_{};
  double steering_ = 0.;
  std::optional<GapPlanner> planner_, trial_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr validation_;
  std::vector<int64_t> last_compare_;
  std::chrono::steady_clock::time_point compare_until_{};
  double input_steering_{};
  std::optional<double> input_width_;
  RecentCorridorWidth corridor_width_;
  std::optional<CameraModel> camera_model_;
  std::optional<DepthProjection> camera_;
  Image::ConstSharedPtr depth_, last_planned_;
  CameraInfo::ConstSharedPtr calibration_;
  Odometry::ConstSharedPtr odometry_;
  std::optional<FloorImuWindow> floor_imu_;
  rclcpp::Subscription<Imu>::SharedPtr accel_sub_, gyro_sub_;
  rclcpp::Subscription<Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr odometry_sub_;
  rclcpp::Publisher<Twist>::SharedPtr target_;
  rclcpp::Publisher<Status>::SharedPtr status_;
  rclcpp::Publisher<Status>::SharedPtr preview_;
  std::chrono::steady_clock::time_point last_preview_{}, last_warning_{};
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace atd_ftg

RCLCPP_COMPONENTS_REGISTER_NODE(atd_ftg::DepthFTGNode)
