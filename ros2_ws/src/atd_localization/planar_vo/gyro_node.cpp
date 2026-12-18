// ROS 2 tracking for D455. The bag mapper and the component share the same
// camera model, internal PnP prior, ground projection and SLAM coordinate change.
#include "stereo_rig.hpp"
#include "stereo_vo.hpp"
#include "ground_constraint.hpp"
#include "gyro_stream.hpp"

#include <atomic>
#include <chrono>
#include <deque>
#include <iomanip>
#include <map>
#include <sstream>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <isaac_ros_visual_slam_interfaces/msg/visual_slam_status.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace atd_vo
{
namespace
{
using Imu = sensor_msgs::msg::Imu;
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Hint = geometry_msgs::msg::PoseWithCovarianceStamped;
using Status = isaac_ros_visual_slam_interfaces::msg::VisualSlamStatus;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
using Odom = nav_msgs::msg::Odometry;
using TF = tf2_msgs::msg::TFMessage;
using Cloud = sensor_msgs::msg::PointCloud2;
using Slam = cuvslam::Slam;
using Pose = Eigen::Isometry3d;
using Clock = std::chrono::steady_clock;

std::optional<Slam::CorrectionThreshold> correction_threshold(const std::string & profile)
{
  if (profile == "legacy") {return std::nullopt;}
  constexpr float deg = 0.01745329252f;
  if (profile == "A") {return Slam::CorrectionThreshold{0.f, 0.f};}
  if (profile == "B") {return Slam::CorrectionThreshold{0.01f, 0.1f * deg};}
  if (profile == "C") {return Slam::CorrectionThreshold{0.02f, 0.2f * deg};}
  if (profile == "D") {return Slam::CorrectionThreshold{0.05f, 0.5f * deg};}
  throw std::invalid_argument("slam_correction must be legacy, A, B, C or D");
}

Pose rigid(const Eigen::Vector3d & t, Eigen::Quaterniond q)
{
  if (!t.allFinite() || !std::isfinite(q.norm()) || std::abs(q.norm() - 1.) > .01) {
    throw std::runtime_error("Gyro Z: invalid pose");
  }
  Pose p = Pose::Identity();
  p.translation() = t;
  p.linear() = q.normalized().toRotationMatrix();
  return p;
}

Pose rigid(const cuvslam::Pose & pose)
{
  const auto & t = pose.translation;
  const auto & q = pose.rotation;
  return rigid({t[0], t[1], t[2]}, {q[3], q[0], q[1], q[2]});
}

template<class T, class Q>
void assign(const Pose & p, T & t, Q & q)
{
  const Eigen::Quaterniond r(p.linear());
  t.x = p.translation().x(); t.y = p.translation().y(); t.z = p.translation().z();
  q.x = r.x(); q.y = r.y(); q.z = r.z(); q.w = r.w();
}

geometry_msgs::msg::TransformStamped transform(
  int64_t ns, const char * parent, const char * child, const Pose & pose)
{
  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp = rclcpp::Time(ns);
  msg.header.frame_id = parent;
  msg.child_frame_id = child;
  assign(pose, msg.transform.translation, msg.transform.rotation);
  return msg;
}

std::string decimal(double value)
{
  std::ostringstream out;
  out << std::setprecision(17) << value;
  return out.str();
}
}  // namespace

// All sensor callbacks belong to the same mutually exclusive callback group.
// The SLAM background thread shares only the per-request atomic result.
class GyroNode : public rclcpp::Node
{
  std::unique_ptr<Odometry> vo_;
  std::unique_ptr<Slam> slam_;
  GroundTrack ground_;
  GyroStream gyro_;
  tf2::BufferCore tf_;
  std::map<std::string, geometry_msgs::msg::TransformStamped> static_frames_;
  bool failed_ = false;
  bool live_ = false;
  std::string folder_, gyro_frame_;
  int max_nodes_;
  const bool ground_vo_, ground_slam_, fixed_map_;
  const std::string correction_profile_;
  const std::optional<Slam::CorrectionThreshold> correction_;
  bool show_cloud_;
  std::array<std::string, 2> optical_;
  std::array<Info::ConstSharedPtr, 2> info_;
  std::array<std::string, 2> info_topics_;
  std::array<std::deque<Image::ConstSharedPtr>, 2> images_;
  std::deque<Imu::ConstSharedPtr> pending_;
  std::optional<Eigen::Matrix3d> rotation_;
  Frame rig_{};
  int64_t last_ = 0;
  std::deque<std::pair<int64_t, Pose>> history_;
  Hint::ConstSharedPtr hint_;
  std::shared_ptr<std::atomic<int>> request_;
  bool localized_ = false;
  uint64_t pairs_ = 0, applied_ = 0;
  Clock::time_point retry_after_{};
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::Publisher<Hint>::SharedPtr retry_;
  rclcpp::Publisher<TF>::SharedPtr transforms_;
  rclcpp::Publisher<Odom>::SharedPtr odometry_;
  rclcpp::Publisher<Diagnostics>::SharedPtr diagnostics_;
  rclcpp::Publisher<Status>::SharedPtr status_;
  std::array<rclcpp::Publisher<Cloud>::SharedPtr, 2> clouds_;

public:
  explicit GyroNode(const rclcpp::NodeOptions & options)
  : Node("visual_slam", options),
    gyro_(declare_parameter("estimate_start_bias", true) ? std::nullopt :
      std::optional<double>(declare_parameter("gyro_bias_rad_s", 0.))),
    folder_(declare_parameter<std::string>("load_map_folder_path", "")),
    max_nodes_(declare_parameter("slam_max_map_size", 300)),
    ground_vo_(declare_parameter("enable_ground_constraint_in_odometry", true)),
    ground_slam_(declare_parameter("enable_ground_constraint_in_slam", true)),
    fixed_map_(declare_parameter("fixed_map_poses", true)),
    correction_profile_(declare_parameter<std::string>("slam_correction", "legacy")),
    correction_(correction_threshold(correction_profile_)),
    show_cloud_(declare_parameter("enable_landmarks_view", false))
  {
    const auto frames = declare_parameter<std::vector<std::string>>("camera_optical_frames");
    if (frames.size() != 2 || frames[0] == frames[1] || max_nodes_ <= 0) {
      throw std::invalid_argument("Gyro Z camera frames / map limit");
    }
    live_ = !get_parameter("use_sim_time").as_bool();
    const auto qos = rclcpp::SensorDataQoS();
    transforms_ = create_publisher<TF>("/tf", 100);
    odometry_ = create_publisher<Odom>("visual_slam/tracking/odometry", 30);
    diagnostics_ = create_publisher<Diagnostics>("/diagnostics", 30);
    status_ = create_publisher<Status>("visual_slam/status", 30);
    if (!folder_.empty()) {
      RCLCPP_INFO(get_logger(), "Gyro Z SLAM correction profile: %s, fixed saved poses: %s, SLAM ground: %s",
        correction_profile_.c_str(), fixed_map_ ? "on" : "off", ground_slam_ ? "on" : "off");
      retry_ = create_publisher<Hint>("visual_slam/trigger_hint", 10);
      subscriptions_.push_back(create_subscription<Hint>("visual_slam/initial_pose", 10,
        [this](Hint::ConstSharedPtr msg) {
          if (msg->header.frame_id == "map" && !request_) {hint_ = msg;}
        }));
      if (show_cloud_) {
        clouds_[0] = create_publisher<Cloud>("visual_slam/vis/landmarks_cloud", 1);
        clouds_[1] = create_publisher<Cloud>("visual_slam/vis/localizer_map_cloud", 1);
      }
    }
    subscriptions_.push_back(create_subscription<TF>("/tf_static", rclcpp::QoS(100).transient_local(),
      [this](const TF & msg) {
        try {
          for (const auto & t : msg.transforms) {
            auto [it, inserted] = static_frames_.emplace(t.child_frame_id, t);
            if (inserted) {
              if (!tf_.setTransform(t, "static", true)) {throw std::runtime_error("invalid static TF");}
            } else if (it->second.header.frame_id != t.header.frame_id || it->second.transform != t.transform) {
              throw std::runtime_error("static TF changed during tracking: " + t.child_frame_id);
            }
          }
          drain();
        } catch (const std::exception & e) {stop(e);}
      }));
    // Keep CameraInfo independent of other consumers of the stereo stream.
    rclcpp::SubscriptionOptions calibration;
    calibration.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    for (size_t i = 0; i < 2; ++i) {
      optical_[i] = frames[i];
      const auto topic = "visual_slam/camera_info_" + std::to_string(i);
      info_topics_[i] = get_node_topics_interface()->resolve_topic_name(topic);
      subscriptions_.push_back(create_subscription<Info>(topic, qos,
        [this, i](Info::ConstSharedPtr msg) {
          try {
            const bool frame_ok = atd_localization::camera_info_frame_matches(
              i, info_topics_, optical_, msg->header.frame_id, msg->p[3]);
            if (!frame_ok || (info_[i] && (info_[i]->p != msg->p ||
              info_[i]->width != msg->width || info_[i]->height != msg->height)))
            {
              throw std::runtime_error("Gyro Z: CameraInfo changed while tracking");
            }
            if (!info_[i]) {info_[i] = msg;}
            if (!vo_) {drain();}
          } catch (const std::exception & e) {stop(e);}
        }, calibration));
      subscriptions_.push_back(create_subscription<Image>("visual_slam/image_" + std::to_string(i),
        rclcpp::SensorDataQoS().keep_last(64), [this, i](Image::ConstSharedPtr msg) {
          try {
            if (msg->header.frame_id != optical_[i] || msg->encoding != "mono8" ||
              msg->step != msg->width || msg->data.size() != size_t(msg->step) * msg->height)
            {
              throw std::runtime_error("Gyro Z: expected rectified mono8 stereo images");
            }
            auto & q = images_[i];
            if (q.size() == 128 && !gyro_.latest()) {
              throw std::runtime_error("Gyro Z: no angular velocity or missing static TF");
            }
            if (q.size() == 128 || (live_ && !gyro_.bias() && !q.empty())) {q.pop_front();}
            q.push_back(msg);
            drain();
          } catch (const std::exception & e) {stop(e);}
        }));
    }
    subscriptions_.push_back(create_subscription<Imu>("visual_slam/imu", rclcpp::SensorDataQoS().keep_last(512),
      [this](Imu::ConstSharedPtr msg) {
        try {
          if (gyro_frame_.empty()) {gyro_frame_ = msg->header.frame_id;}
          if (gyro_frame_.empty() || gyro_frame_ != msg->header.frame_id ||
            msg->angular_velocity_covariance[0] < 0.)
          {
            throw std::runtime_error("Gyro Z: invalid angular velocity or changed IMU frame");
          }
          if (pending_.size() >= 1024) {throw std::runtime_error("Gyro Z: missing base_link to gyro static TF");}
          pending_.push_back(msg);
          drain();
        } catch (const std::exception & e) {stop(e);}
      }));
    if (!gyro_.bias()) {
      RCLCPP_WARN(get_logger(), "Gyro Z 校正のため起動時の最初の 1 秒は車体を静止させてください");
    }
    RCLCPP_INFO(get_logger(), "ATD 6DoF + Gyro Z, VO ground: %s, SLAM node limit %d",
      ground_vo_ ? "on" : "off", max_nodes_);
  }

private:
  // An invalid calibration must invalidate the entire localization session.
  // End the managed container cleanly instead of throwing through its executor.
  void stop(const std::exception & error)
  {
    if (failed_) {return;}
    failed_ = true;
    RCLCPP_FATAL(get_logger(), "Gyro Z tracking stopped: %s", error.what());
    rclcpp::shutdown(get_node_base_interface()->get_context(), error.what());
  }

  void drain()
  {
    if (gyro_frame_.empty()) {return;}
    if (!rotation_) {
      if (!tf_.canTransform("base_link", gyro_frame_, tf2::TimePointZero)) {return;}
      rotation_ = base_from(tf_, gyro_frame_).linear();
    }
    while (!pending_.empty()) {
      const auto & msg = *pending_.front();
      const auto & w = msg.angular_velocity;
      const auto ns = stamp(msg.header);
      if (gyro_.latest() && ns - gyro_.latest() > 1'000'000'000) {
        throw std::runtime_error("Gyro Z: IMU gap over 1 s. Restart tracking with a fresh calibration");
      }
      gyro_.push(ns, *rotation_ * Eigen::Vector3d(w.x, w.y, w.z));
      pending_.pop_front();
    }
    if (!gyro_.bias() || !info_[0] || !info_[1]) {return;}
    if (!vo_) {
      for (const auto & id : optical_) {
        if (!tf_.canTransform("base_link", id, tf2::TimePointZero)) {return;}
      }
      configure_stereo(rig_, info_, optical_, info_topics_, tf_);
      RCLCPP_INFO(get_logger(), "base_link Gyro Z bias %.10f rad/s", *gyro_.bias());
      initialize();
    }
    auto & left = images_[0];
    auto & right = images_[1];
    while (!left.empty() && !right.empty()) {
      const auto t = stamp(left.front()->header);
      const auto r = stamp(right.front()->header);
      auto & early = t <= r ? left : right;
      const auto next = early.size() > 1 ? std::optional<int64_t>(stamp(early[1]->header)) : std::nullopt;
      const auto match = stereo_match(std::min(t, r), std::max(t, r), next, false);
      if (match == Match::wait) {return;}
      if (match == Match::skip_early) {early.pop_front(); continue;}
      // Do not extrapolate or continue to publish a stale odometry stream on IMU loss.
      if (gyro_.latest() < t) {return;}
      if (last_ && (t <= last_ || t - last_ > 1'000'000'000)) {
        throw std::runtime_error("Gyro Z: image clock reversed or stopped for over 1 s");
      }
      for (const auto & q : images_) {
        if (int(q.front()->width) != rig_.width || int(q.front()->height) != rig_.height) {
          throw std::runtime_error("Gyro Z: dimensions changed");
        }
      }
      rig_.stamp_ns = t;
      rig_.stereo_skew_ns = r - t;
      rig_.left = left.front()->data.data();
      rig_.right = right.front()->data.data();
      track();
      left.pop_front();
      right.pop_front();
    }
  }

  void initialize()
  {
    vo_ = create_odometry(rig_, !folder_.empty());
    if (!folder_.empty()) {
      Slam::Config cfg{};
      cfg.planar_constraints = ground_slam_;
      cfg.correction_threshold = correction_;
      cfg.max_map_size = max_nodes_;
      cfg.use_gpu = true;
      cfg.throttling_time_ms = 500;
      cfg.enable_reading_internals = show_cloud_;
      slam_ = std::make_unique<Slam>(slam_rig(rig_), vo_->GetPrimaryCameras(), cfg);
      if (show_cloud_) {
        slam_->EnableReadingData(Slam::DataLayer::Landmarks, 50000);
        slam_->EnableReadingData(Slam::DataLayer::Map, 150000);
      }
    }
  }

  void retry(int64_t t)
  {
    if (!retry_) {return;}
    Hint msg;
    msg.header.stamp = rclcpp::Time(t);
    msg.header.frame_id = "map";
    msg.pose.pose.orientation.w = 1.;
    retry_->publish(msg);
    retry_after_ = Clock::now() + std::chrono::seconds(2);
  }

  void localize(int64_t t, const Odometry::ImageSet & images, const Pose & current)
  {
    if (request_) {
      const auto outcome = request_->load();
      if (outcome == 0) {return;}
      request_.reset();
      if (outcome == 1) {
        localized_ = true;
        RCLCPP_INFO(get_logger(), "Gyro Z: localized in saved cuVSLAM map");
      } else {
        RCLCPP_WARN(get_logger(), "Gyro Z: no map match, requesting VGL again");
        retry(t);
      }
    }
    if (!hint_) {
      if (!localized_ && Clock::now() >= retry_after_) {retry(t);}
      return;
    }
    const auto ns = stamp(hint_->header);
    if (ns > t + 1'000'000) {return;}
    auto hint = std::move(hint_);
    // VGL finishes after its source frame. Transport the guess with continuous VO,
    // then match the current stereo images and attach only on a successful match.
    auto past = std::find_if(history_.begin(), history_.end(),
      [ns](const auto & p) {return std::abs(ns - p.first) < 1'000'000;});
    if (past == history_.end()) {retry(t); return;}
    const auto & p = hint->pose.pose.position;
    const auto & q = hint->pose.pose.orientation;
    const auto basis = slam_from_base();
    const Pose guess = basis * rigid({p.x, p.y, p.z}, {q.w, q.x, q.y, q.z}) *
      past->second.inverse() * current * basis.inverse();
    const Eigen::Quaterniond rot(guess.linear());
    cuvslam::Pose initial;
    initial.translation = {float(guess.translation().x()), float(guess.translation().y()), float(guess.translation().z())};
    initial.rotation = {float(rot.x()), float(rot.y()), float(rot.z()), float(rot.w())};
    request_ = std::make_shared<std::atomic<int>>(0);
    Slam::LocalizationSettings settings{1.5f, .5f, .5f, .25f, .1745f};
    settings.freeze_loaded_poses = fixed_map_;
    slam_->LocalizeInMap(folder_, t, &initial, images, settings,
      [] {}, [response = request_, logger = get_logger()](const cuvslam::Result<cuvslam::Pose> & result) {
        if (!result.data) {RCLCPP_WARN(logger, "cuVSLAM: %s", result.error_message.c_str());}
        response->store(result.data ? 1 : -1);
      }, false);
  }

  void cloud(int64_t ns, size_t index, Slam::DataLayer layer)
  {
    if (!clouds_[index] || !clouds_[index]->get_subscription_count()) {return;}
    const auto points = slam_->ReadLandmarks(layer);
    if (!points || points->landmarks.empty()) {return;}
    Cloud msg;
    msg.header.stamp = rclcpp::Time(ns);
    msg.header.frame_id = "map";
    msg.height = 1;
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points->landmarks.size());
    sensor_msgs::PointCloud2Iterator<float> it(msg, "x");
    for (const auto & point : points->landmarks) {
      it[0] = -point.coords[2]; it[1] = -point.coords[0]; it[2] = point.coords[1];
      ++it;
    }
    clouds_[index]->publish(msg);
  }

  void publish_pose(int64_t ns, const Pose & pose)
  {
    Odom odom;
    odom.header.stamp = rclcpp::Time(ns);
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    assign(pose, odom.pose.pose.position, odom.pose.pose.orientation);
    if (last_ && !history_.empty()) {
      const Pose delta = history_.back().second.inverse() * pose;
      const double dt = double(ns - last_) * 1e-9;
      odom.twist.twist.linear.x = delta.translation().x() / dt;
      odom.twist.twist.linear.y = delta.translation().y() / dt;
      odom.twist.twist.angular.z = std::atan2(delta(1, 0), delta(0, 0)) / dt;
    }
    odometry_->publish(odom);
    TF tf;
    tf.transforms.push_back(transform(ns, "odom", "base_link", pose));
    if (slam_ && localized_) {
      const Pose map_base = rigid(slam_to_base(slam_->GetPose()));
      tf.transforms.push_back(transform(ns, "map", "odom", map_base * pose.inverse()));
      if (show_cloud_ && pairs_ % 30 == 0) {
        cloud(ns, 0, Slam::DataLayer::Landmarks);
        cloud(ns, 1, Slam::DataLayer::Map);
      }
    }
    transforms_->publish(tf);
  }

  void track()
  {
    const auto start = Clock::now();
    const int64_t t = rig_.stamp_ns;
    const auto images = stereo_images(rig_);
    cuvslam::internal::Internals settings{};
    bool solved = false;
    settings.vo_planar_solved = &solved;
    if (last_) {
      if (const auto delta = gyro_.integrate(last_, t)) {
        settings.vo_delta_yaw = *delta;
        settings.vo_yaw_precision = 1. / (.0001 * .0001);
      }
    }
    const auto estimate = vo_->Track(images, {}, {}, &settings);
    const auto end = Clock::now();
    const bool ok = solved && estimate.world_from_rig;
    ++pairs_;
    if (ok && settings.vo_yaw_precision > 0.) {++applied_;}
    if (estimate.world_from_rig && (ok || !last_)) {
      if (slam_) {
        Odometry::State state;
        vo_->GetState(state);
        if (state.timestamp_ns != t) {throw std::runtime_error("Gyro Z: invalid SLAM timestamp");}
        slam_state(state);
        slam_->Track(state);
      }
      const auto & raw = estimate.world_from_rig->pose;
      const Pose pose = rigid(ground_vo_ ? ground_.update(raw) : raw);
      if (ok) {
        if (slam_) {localize(t, images, pose);}
        // Do not expose buffered poses as live measurements during startup calibration.
        if (gyro_.latest() - t <= 100'000'000) {publish_pose(t, pose);}
      }
      history_.emplace_back(t, pose);
      while (history_.front().first < t - 3'000'000'000LL) {history_.pop_front();}
      last_ = ok ? t : 0;
    } else {
      localized_ = false;
      request_.reset();
      hint_.reset();
      last_ = 0;
      ground_.reset();
      history_.clear();
      slam_.reset();
      vo_.reset();
      initialize();
      retry(t);
    }
    Status status;
    status.header.stamp = rclcpp::Time(t);
    status.header.frame_id = "base_link";
    status.vo_state = ok ? 1 : estimate.world_from_rig ? 0 : 2;
    status.track_execution_time = std::chrono::duration<double>(end - start).count();
    Diagnostics diag;
    diag.header = status.header;
    auto & row = diag.status.emplace_back();
    row.name = "ATD Gyro Z";
    row.hardware_id = "visual_slam";
    row.level = ok ? row.OK : row.WARN;
    const auto add = [&](const char * key, const std::string & value) {
      auto & item = row.values.emplace_back();
      item.key = key; item.value = value;
    };
    add("vo_status", ok ? "OK" : "LOST");
    add("localized_in_exist_map", localized_ ? "Yes" : "No");
    add("gyro_bias_rad_s", decimal(*gyro_.bias()));
    add("gyro_intervals", std::to_string(applied_));
    add("gyro_pairs", std::to_string(pairs_));
    add("ground_constraint_in_odometry", ground_vo_ ? "true" : "false");
    if (!folder_.empty()) {
      add("slam_correction", correction_profile_);
      add("ground_constraint_in_slam", ground_slam_ ? "true" : "false");
      add("fixed_map_poses", fixed_map_ ? "true" : "false");
    }
    diagnostics_->publish(diag);
    status.node_callback_execution_time = std::chrono::duration<double>(Clock::now() - start).count();
    status_->publish(status);
  }
};
}  // namespace atd_vo
RCLCPP_COMPONENTS_REGISTER_NODE(atd_vo::GyroNode)
