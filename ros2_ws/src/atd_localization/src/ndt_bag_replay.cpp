#include "ndt_backend.hpp"
#include "ndt_ekf_correction.hpp"
#include "ndt_input.hpp"
#include "ndt_map_io.hpp"
#include "ndt_quality.hpp"
#include "typed_bag_message.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <nav_msgs/msg/odometry.hpp>
#include <nlohmann/json.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_transport/reader_writer_factory.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <tf2/buffer_core.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace atd_localization::ndt
{
namespace
{
using Clock = std::chrono::steady_clock;
using PointCloud = pcl::PointCloud<pcl::PointXYZ>;
using CloudMessage = sensor_msgs::msg::PointCloud2;
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Stamp = builtin_interfaces::msg::Time;
using Transform = geometry_msgs::msg::TransformStamped;
using Json = nlohmann::json;
namespace fs = std::filesystem;

double milliseconds(Clock::duration elapsed)
{
  return std::chrono::duration<double, std::milli>(elapsed).count();
}

struct Config
{
  explicit Config(rclcpp::Node & node)
  {
    bag = node.declare_parameter<std::string>("bag_path", "");
    map = node.declare_parameter<std::string>("map_path", "");
    output = node.declare_parameter<std::string>("output_dir", "");
    backend = node.declare_parameter<std::string>("backend", "pcl");
    library = node.declare_parameter<std::string>("cundt_library", "");
    depth = node.declare_parameter<std::string>("depth_topic", "/camera/camera/depth/image_rect_raw");
    info = node.declare_parameter<std::string>("camera_info_topic", "/camera/camera/depth/camera_info");
    odom = node.declare_parameter<std::string>("odom_topic", "/localization/rpm_imu/odom");
    odom_poses_path = node.declare_parameter<std::string>("odom_poses_path", "");
    rcl_interfaces::msg::ParameterDescriptor startup_only;
    startup_only.read_only = true;
    visualization = node.declare_parameter("visualization", false, startup_only);
    visualization_wait_for_subscribers = node.declare_parameter(
      "visualization_wait_for_subscribers", false, startup_only);
    ekf_ndt_feedback = node.declare_parameter("ekf_ndt_feedback", false, startup_only);
    const auto x = node.declare_parameter("initial_x", 0.);
    const auto y = node.declare_parameter("initial_y", 0.);
    const auto z = node.declare_parameter("initial_z", 0.);
    const auto yaw = node.declare_parameter("initial_yaw", 0.);
    rate = node.declare_parameter("rate", 1.);
    start = node.declare_parameter("start_s", 0.);
    duration = node.declare_parameter("duration_s", 0.);
    resolution = node.declare_parameter("resolution", .25);
    leaf = node.declare_parameter("leaf", .05);
    min_depth = node.declare_parameter("min_depth", .25);
    max_depth = node.declare_parameter("max_depth", 4.);
    max_points = node.declare_parameter("max_scan_points", 20000);
    iterations = node.declare_parameter("max_iterations", 30);
    min_points = node.declare_parameter("min_points", 100);
    inlier_distance = node.declare_parameter("inlier_distance", .15);
    min_inliers = node.declare_parameter("min_inlier_fraction", .35);
    min_geometry = node.declare_parameter("min_geometry_ratio", .005);
    max_translation = node.declare_parameter("max_translation_correction", .75);
    max_yaw = node.declare_parameter("max_yaw_correction", .5);
    odom_gap = node.declare_parameter("max_odom_gap_s", .15);
    const auto finite = [](double value) {return std::isfinite(value);};
    if (bag.empty() || map.empty() || output.empty() || !fs::is_directory(output) || !fs::is_empty(output) ||
      (ekf_ndt_feedback && !odom_poses_path.empty()) ||
      (backend != "pcl" && backend != "cuda" && backend != "cundt") ||
      !finite(x) || !finite(y) || !finite(z) || !finite(yaw) ||
      !(rate >= .01 && rate <= 100.) || !(start >= 0. && start <= 86400.) ||
      !(duration >= 0. && duration <= 86400.) || !(resolution > 0. && finite(resolution)) ||
      !(leaf > 0. && finite(leaf)) || !(min_depth > 0. && max_depth > min_depth && finite(max_depth)) ||
      min_points < 6 || max_points < min_points || max_points > 2000000 || iterations < 1 ||
      !(inlier_distance > 0. && finite(inlier_distance)) || !(min_inliers > 0. && min_inliers <= 1.) ||
      !(min_geometry >= 0. && min_geometry <= 1.) || !(max_translation > 0. && finite(max_translation)) ||
      !(max_yaw > 0. && max_yaw <= std::acos(-1.)) || !(odom_gap > 0. && odom_gap <= 10.))
    {
      throw std::invalid_argument("NDT replay の入力・閾値・空の出力ディレクトリを確認してください");
    }
    initial_pose = Eigen::Isometry3f::Identity();
    initial_pose.translation() = Eigen::Vector3f(x, y, z);
    initial_pose.rotate(Eigen::AngleAxisf(static_cast<float>(yaw), Eigen::Vector3f::UnitZ()));
    if (!initial_pose.matrix().allFinite()) {throw std::invalid_argument("初期姿勢が範囲外です");}
  }

  std::string bag, map, output, backend, library, depth, info, odom, odom_poses_path;
  double rate{}, start{}, duration{}, resolution{}, leaf{}, min_depth{}, max_depth{};
  double inlier_distance{}, min_inliers{}, min_geometry{}, max_translation{}, max_yaw{}, odom_gap{};
  int max_points{}, iterations{}, min_points{};
  bool visualization{}, visualization_wait_for_subscribers{}, ekf_ndt_feedback{};
  Eigen::Isometry3f initial_pose;
};

std::unique_ptr<rosbag2_cpp::Reader> open_reader(const Config & config)
{
  rosbag2_storage::StorageOptions storage;
  storage.uri = config.bag;
  auto reader = rosbag2_transport::ReaderWriterFactory::make_reader(storage);
  reader->open(storage);
  return reader;
}

void read_odom_prior(const std::string & path, OdomIndex & odometry)
{
  std::ifstream input(path);
  if (!input) {throw std::invalid_argument("オドメトリ軌跡を開けません: " + path);}
  const auto rows = Json::parse(input);
  if (!rows.is_array() || rows.size() < 2) {
    throw std::invalid_argument("オドメトリ軌跡に2件以上の姿勢が必要です: " + path);
  }
  int64_t previous = 0;
  for (const auto & row : rows) {
    if (!row.is_array() || row.size() != 8 || !row[0].is_number_integer()) {
      throw std::invalid_argument("オドメトリ軌跡の時刻または列数が不正です: " + path);
    }
    const auto stamp = row[0].get<int64_t>();
    const Eigen::Vector3d position(row[1].get<double>(), row[2].get<double>(), row[3].get<double>());
    const Eigen::Quaterniond orientation(row[7].get<double>(), row[4].get<double>(),
      row[5].get<double>(), row[6].get<double>());
    if (stamp <= previous || !odometry.add(stamp, "offline_odom", position, orientation)) {
      throw std::invalid_argument("オドメトリ軌跡の時刻順序または姿勢が不正です: " + path);
    }
    previous = stamp;
  }
}

class RecordedInputs
{
public:
  RecordedInputs(rosbag2_cpp::Reader & reader, const Config & config)
  {
    std::map<std::string, std::string> expected{
      {config.depth, "sensor_msgs/msg/Image"}, {config.info, "sensor_msgs/msg/CameraInfo"},
      {"/tf_static", "tf2_msgs/msg/TFMessage"}};
    if (expected.size() != 3 || (config.odom_poses_path.empty() &&
      !expected.emplace(config.odom, "nav_msgs/msg/Odometry").second))
    {
      throw std::invalid_argument("入力 topic が重複しています");
    }
    const auto topics = reader.get_all_topics_and_types();
    for (const auto & [name, type] : expected) {
      const auto matches = [&](const auto & topic) {return topic.name == name && topic.type == type;};
      if (std::none_of(topics.begin(), topics.end(), matches)) {
        throw std::invalid_argument("bag に必要な topic または型がありません: " + name + " (" + type + ")");
      }
    }

    rosbag2_storage::StorageFilter filter;
    filter.topics = {config.info, "/tf_static"};
    if (config.odom_poses_path.empty()) {filter.topics.push_back(config.odom);}
    reader.set_filter(filter);
    std::map<std::string, Transform> fixed;
    while (rclcpp::ok() && reader.has_next()) {
      const auto item = reader.read_next();
      if (item->topic_name == config.info) {
        auto info = read_sample<Info>(*item);
        const auto time = input_stamp_ns(info->header.stamp);
        if (time >= 0 && !info->header.frame_id.empty()) {
          auto & slot = cameras_[info->header.frame_id][time];
          if (slot && *slot != *info) {throw std::invalid_argument("同時刻の CameraInfo が一致しません");}
          slot = std::move(info);
        }
      } else if (config.odom_poses_path.empty() && item->topic_name == config.odom) {
        odom_.add(*read_sample<nav_msgs::msg::Odometry>(*item));
      } else if (item->topic_name == "/tf_static") {
        const auto transforms = read_sample<tf2_msgs::msg::TFMessage>(*item);
        for (const auto & tf : transforms->transforms) {
          const auto [at, added] = fixed.emplace(tf.child_frame_id, tf);
          if (!added && (at->second.header.frame_id != tf.header.frame_id || at->second.transform != tf.transform)) {
            throw std::invalid_argument("bag 内で static TF が変化しています: " + tf.child_frame_id);
          }
        }
      }
    }
    if (!rclcpp::ok()) {throw std::runtime_error("bag の走査を中断しました");}
    if (!config.odom_poses_path.empty()) {read_odom_prior(config.odom_poses_path, odom_);}
    odom_.finish();
    for (const auto & [child, tf] : fixed) {
      if (!tf_.setTransform(tf, "ndt_bag_replay", true)) {
        throw std::invalid_argument("bag の static TF が不正です: " + child);
      }
    }
  }

  const Info * camera(const std::string & frame, int64_t stamp) const
  {
    const auto found = cameras_.find(frame);
    if (found == cameras_.end()) {return nullptr;}
    const auto & entries = found->second;
    auto after = entries.upper_bound(stamp);
    return after == entries.begin() ? nullptr : std::prev(after)->second.get();
  }

  std::optional<Eigen::Matrix4f> optical_to_base(const std::string & frame) const
  {
    try {
      const auto pose = tf_.lookupTransform("base_link", frame, tf2::TimePointZero).transform;
      const auto & q = pose.rotation;
      Eigen::Isometry3f result = Eigen::Isometry3f::Identity();
      result.rotate(Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().cast<float>());
      result.translation() = Eigen::Vector3f(pose.translation.x, pose.translation.y, pose.translation.z);
      if (rigid_pose(result.matrix())) {return result.matrix();}
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
    return std::nullopt;
  }

  std::optional<OdomPose> odom_at(int64_t stamp, double max_gap) const
  {
    return odom_.at(stamp, std::llround(max_gap * 1e9));
  }

private:
  std::map<std::string, std::map<int64_t, std::unique_ptr<Info>>> cameras_;
  OdomIndex odom_;
  tf2::BufferCore tf_;
};

struct FrameResult
{
  std::string status{"invalid_input"};
  std::string common_gate;
  size_t valid_pixels{}, points{};
  double inlier_fraction{missing}, rmse{missing}, geometry{missing}, correction{missing}, yaw{missing};
  double projection_ms{missing}, quality_ms{missing};
  double prior_x{missing}, prior_y{missing};
  double fused_x{missing}, fused_y{missing}, fused_yaw{missing};
  int64_t last_correction_stamp_ns{};
  std::optional<Match> match;
};

void record_fused_pose(FrameResult & result, const Eigen::Matrix4f & pose, int64_t correction_stamp)
{
  result.fused_x = pose(0, 3);
  result.fused_y = pose(1, 3);
  result.fused_yaw = planar_yaw(pose);
  result.last_correction_stamp_ns = correction_stamp;
}

struct VisualizationFrame
{
  PointCloud::ConstPtr scan;
  Eigen::Matrix4f prior;
};

class Runner
{
public:
  Runner(const Config & config, const RecordedInputs & recorded, Matcher & matcher, const QualityMap & quality)
  : config_(config), recorded_(recorded), matcher_(matcher), quality_(quality) {}

  FrameResult process(const Image & image, const Info * camera, VisualizationFrame * view)
  {
    FrameResult result;
    const auto stamp = input_stamp_ns(image.header.stamp);
    if (stamp <= 0 || image.header.frame_id.empty() || (last_stamp_ && stamp <= *last_stamp_)) {
      result.status = "invalid_depth_stamp";
      return result;
    }
    last_stamp_ = stamp;
    std::optional<OdomPose> odom;
    if (config_.ekf_ndt_feedback) {
      odom = recorded_.odom_at(stamp, config_.odom_gap);
      if (prior_ && odom && odom->frame == prior_->first) {
        const Eigen::Matrix4f predicted = prior_->second * odom->odom_from_base;
        if (rigid_pose(predicted)) {record_fused_pose(result, predicted, last_correction_stamp_);}
      }
    }
    if (!camera) {result.status = "missing_camera_info"; return result;}
    auto [at, inserted] = transforms_.try_emplace(image.header.frame_id);
    if (inserted) {at->second = recorded_.optical_to_base(image.header.frame_id);}
    if (!at->second) {result.status = "missing_static_tf"; return result;}
    if (!config_.ekf_ndt_feedback) {odom = recorded_.odom_at(stamp, config_.odom_gap);}
    if (!odom) {result.status = "missing_odom"; return result;}
    if (prior_ && odom->frame != prior_->first) {result.status = "odom_epoch_changed"; return result;}

    const auto project_start = Clock::now();
    Projected projected;
    try {
      projected = project_depth(image, *camera, *at->second, config_.min_depth, config_.max_depth,
        config_.leaf, static_cast<size_t>(config_.max_points));
    } catch (const std::invalid_argument &) {
      result.status = "invalid_depth_or_calibration";
      return result;
    }
    result.projection_ms = milliseconds(Clock::now() - project_start);
    result.valid_pixels = projected.valid_pixels;
    result.points = projected.cloud->size();
    if (result.points < static_cast<size_t>(config_.min_points)) {
      result.status = "too_few_points";
      return result;
    }
    if (!prior_) {
      const Eigen::Matrix4f map_from_odom = config_.initial_pose.matrix() * odom->odom_from_base.inverse();
      prior_.emplace(odom->frame, map_from_odom);
      anchor_stamp_ = stamp;
    }
    const Eigen::Matrix4f guess = prior_->second * odom->odom_from_base;
    if (!rigid_pose(guess)) {result.status = "invalid_prior"; return result;}
    result.prior_x = guess(0, 3);
    result.prior_y = guess(1, 3);
    if (config_.ekf_ndt_feedback) {record_fused_pose(result, guess, last_correction_stamp_);}

    if (view) {
      view->scan = projected.cloud;
      view->prior = guess;
    }
    result.match = matcher_.align(projected.cloud, guess);
    const auto & match = *result.match;
    if (match.insufficient_support) {
      result.status = result.common_gate = "insufficient_ndt_support";
      return result;
    }
    if (!rigid_pose(match.pose)) {
      result.common_gate = "invalid_match_pose";
      result.status = match.output_unwritten ? "match_pose_unwritten" : result.common_gate;
      return result;
    }
    const auto quality_start = Clock::now();
    const auto score = quality_.score(*projected.cloud, match.pose);
    result.inlier_fraction = score.inlier_fraction;
    result.rmse = score.rmse;
    result.geometry = score.geometry_ratio;
    result.correction = (match.pose.block<3, 1>(0, 3) - guess.block<3, 1>(0, 3)).norm();
    const Eigen::Matrix3f relative = guess.block<3, 3>(0, 0).transpose() * match.pose.block<3, 3>(0, 0);
    result.yaw = std::abs(std::atan2(relative(1, 0), relative(0, 0)));
    result.quality_ms = milliseconds(Clock::now() - quality_start);
    if (result.correction > config_.max_translation || result.yaw > config_.max_yaw) {
      result.common_gate = "excessive_correction";
    } else if (result.inlier_fraction < config_.min_inliers) {result.common_gate = "low_overlap";}
    else if (config_.min_geometry > 0. && !(result.geometry >= config_.min_geometry)) {
      result.common_gate = "degenerate_geometry";
    } else {result.common_gate = "accepted";}
    result.status = result.common_gate == "accepted" && match.convergence_available && !match.converged ?
      "not_converged" : result.common_gate;
    if (config_.ekf_ndt_feedback && result.status == "accepted") {
      const auto & local = odom->odom_from_base;
      const auto correction = planar_map_from_odom(match.pose, local, prior_->second(2, 3));
      const Eigen::Matrix4f corrected = correction * local;
      if (!rigid_pose(corrected)) {
        result.status = "invalid_ekf_ndt_correction";
        return result;
      }
      prior_->second = correction;
      last_correction_stamp_ = stamp;
      record_fused_pose(result, corrected, last_correction_stamp_);
    }
    return result;
  }

  int64_t anchor_stamp() const {return anchor_stamp_;}

private:
  const Config & config_;
  const RecordedInputs & recorded_;
  Matcher & matcher_;
  const QualityMap & quality_;
  std::map<std::string, std::optional<Eigen::Matrix4f>> transforms_;
  std::optional<std::pair<std::string, Eigen::Matrix4f>> prior_;
  std::optional<int64_t> last_stamp_;
  int64_t anchor_stamp_{};
  int64_t last_correction_stamp_{};
};

std::unique_ptr<CloudMessage> visualization_cloud(const Stamp & stamp,
  const PointCloud * cloud = nullptr, const Eigen::Matrix4f * pose = nullptr)
{
  constexpr uint32_t point_bytes = 3 * sizeof(float);
  const auto points = cloud ? cloud->size() : 0;
  if (points > std::numeric_limits<uint32_t>::max() / point_bytes) {
    throw std::runtime_error("点群が PointCloud2 の型で表せるサイズを超えています");
  }
  auto message = std::make_unique<CloudMessage>();
  message->header.frame_id = "map";
  message->header.stamp = stamp;
  message->width = static_cast<uint32_t>(points);
  message->height = 1;
  message->point_step = point_bytes;
  message->row_step = message->width * point_bytes;
  message->is_dense = true;
  const uint16_t endian = 1;
  message->is_bigendian = *reinterpret_cast<const unsigned char *>(&endian) == 0;
  for (const auto * name : {"x", "y", "z"}) {
    auto & field = message->fields.emplace_back();
    field.name = name;
    field.offset = (message->fields.size() - 1) * sizeof(float);
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1;
  }
  if (points == 0) {return message;}

  // Write XYZ into the outbound message without a transformed PCL cloud or padding.
  message->data.resize(message->row_step);
  auto * out = message->data.data();
  for (const auto & point : *cloud) {
    Eigen::Vector3f xyz = point.getVector3fMap();
    if (pose) {xyz = pose->block<3, 3>(0, 0) * point.getVector3fMap() + pose->block<3, 1>(0, 3);}
    std::memcpy(out, xyz.data(), point_bytes);
    out += point_bytes;
  }
  return message;
}

class ReplayVisualization
{
  using Publisher = rclcpp::Publisher<CloudMessage>;
  struct ScanLayer
  {
    Publisher::SharedPtr publisher;
    bool has_points{};
  };

public:
  explicit ReplayVisualization(rclcpp::Node & node)
  {
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    rclcpp::PublisherOptions options;
    options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    map_ = node.create_publisher<CloudMessage>("/atd/ndt_replay/map", qos, options);
    prior_.publisher = node.create_publisher<CloudMessage>("/atd/ndt_replay/scan_prior", qos, options);
    aligned_.publisher = node.create_publisher<CloudMessage>("/atd/ndt_replay/scan_aligned", qos, options);
    rejected_.publisher = node.create_publisher<CloudMessage>("/atd/ndt_replay/scan_rejected", qos, options);
    static_tf_ = node.create_publisher<tf2_msgs::msg::TFMessage>("/tf_static", qos, options);
  }

  void start(rclcpp::Node & node, const PointCloud & map, const Config & config)
  {
    if (config.visualization_wait_for_subscribers) {
      const auto deadline = Clock::now() + std::chrono::seconds(8);
      while (rclcpp::ok() && !viewers_connected() && Clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
      }
      if (rclcpp::ok() && !viewers_connected()) {
        RCLCPP_WARN(node.get_logger(), "RViz のスキャン購読を確認できないまま再生を開始します");
      }
    }
    if (!rclcpp::ok()) {return;}

    // Declare the fixed frame for RViz using the user-supplied initial base pose.
    tf2_msgs::msg::TFMessage transforms;
    auto & tf = transforms.transforms.emplace_back();
    tf.header.frame_id = "map";
    tf.child_frame_id = "ndt_replay_initial_base";
    const auto xyz = config.initial_pose.translation();
    const Eigen::Quaternionf q(config.initial_pose.rotation());
    tf.transform.translation.x = xyz.x();
    tf.transform.translation.y = xyz.y();
    tf.transform.translation.z = xyz.z();
    tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y();
    tf.transform.rotation.z = q.z();
    tf.transform.rotation.w = q.w();
    static_tf_->publish(transforms);
    map_->publish(visualization_cloud(Stamp{}, &map));
    for (const auto * layer : {&prior_, &aligned_, &rejected_}) {
      // A preceding backend may have left its final scan visible in RViz.
      layer->publisher->publish(visualization_cloud(Stamp{}));
    }
  }

  void publish_frame(const Stamp & stamp, const VisualizationFrame & view, const FrameResult & result)
  {
    const auto * scan = view.scan.get();
    publish_scan(prior_, stamp, scan, scan ? &view.prior : nullptr);
    const bool has_match = scan && result.match && rigid_pose(result.match->pose);
    const auto * pose = has_match ? &result.match->pose : nullptr;
    const bool accepted = result.status == "accepted";
    publish_scan(aligned_, stamp, accepted && has_match ? scan : nullptr, pose);
    publish_scan(rejected_, stamp, !accepted && has_match ? scan : nullptr, pose);
  }

  void flush(rclcpp::Node & node) const
  {
    const std::array<const rclcpp::PublisherBase *, 5> publishers{
      map_.get(), prior_.publisher.get(), aligned_.publisher.get(), rejected_.publisher.get(), static_tf_.get()};
    const auto deadline = Clock::now() + std::chrono::milliseconds(500);
    try {
      for (const auto * publisher : publishers) {
        if (!rclcpp::ok() || !publisher->get_subscription_count()) {continue;}
        const auto remaining = std::max(Clock::duration::zero(), deadline - Clock::now());
        if (!publisher->wait_for_all_acked(remaining)) {
          RCLCPP_WARN(node.get_logger(), "可視化の最終メッセージの受信確認がタイムアウトしました");
          return;
        }
      }
    } catch (const std::exception & error) {
      RCLCPP_WARN(node.get_logger(), "可視化の最終メッセージの受信確認に失敗しました: %s", error.what());
    }
  }

private:
  bool viewers_connected() const
  {
    return prior_.publisher->get_subscription_count() || aligned_.publisher->get_subscription_count() ||
           rejected_.publisher->get_subscription_count();
  }

  static void publish_scan(ScanLayer & layer, const Stamp & stamp, const PointCloud * scan,
    const Eigen::Matrix4f * pose)
  {
    if (scan || layer.has_points) {layer.publisher->publish(visualization_cloud(stamp, scan, pose));}
    layer.has_points = scan != nullptr;
  }

  Publisher::SharedPtr map_;
  ScanLayer prior_, aligned_, rejected_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr static_tf_;
};

// Local, typed ROS transport; no serialized image publisher or inter-process image hop.
class IntraProcessInput
{
public:
  IntraProcessInput(const std::shared_ptr<rclcpp::Node> & publisher, const Config & config)
  : consumer_(std::make_shared<rclcpp::Node>("atd_ndt_input", rclcpp::NodeOptions().use_intra_process_comms(true)))
  {
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    depth_pub_ = publisher->create_publisher<Image>(config.depth, qos);
    info_pub_ = publisher->create_publisher<Info>(config.info, qos);
    depth_sub_ = consumer_->create_subscription<Image>(config.depth, qos,
      [this](Image::ConstSharedPtr image) {image_ = std::move(image); ++received_;});
    info_sub_ = consumer_->create_subscription<Info>(config.info, qos,
      [this](Info::ConstSharedPtr info) {camera_ = std::move(info);});
    executor_.add_node(consumer_);
  }

  void wait_for_connection() const
  {
    const auto deadline = Clock::now() + std::chrono::seconds(2);
    while (!connected() && rclcpp::ok() && Clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    verify();
  }

  void verify() const
  {
    if (!connected()) {
      throw std::runtime_error("Depth/CameraInfo の購読が同一プロセス内の各 1 件ではありません。専用 ROS domain を使ってください");
    }
  }

  void camera(const Info * chosen)
  {
    if (last_info_ == chosen) {return;}
    last_info_ = chosen;
    camera_.reset();
    if (chosen) {
      info_pub_->publish(std::make_unique<Info>(*chosen));
      drain_until([this] {return camera_ != nullptr;});
    }
  }

  void depth(std::unique_ptr<Image> image)
  {
    verify();
    image_.reset();
    const auto object = reinterpret_cast<uintptr_t>(image.get());
    const auto payload = reinterpret_cast<uintptr_t>(std::as_const(image->data).data());
    depth_pub_->publish(std::move(image));
    ++published_;
    drain_until([this] {return image_ != nullptr;});
    same_object_ += object == reinterpret_cast<uintptr_t>(image_.get());
    same_payload_ += payload != 0 && payload == reinterpret_cast<uintptr_t>(image_->data.data());
  }

  const Image & image() const {return *image_;}
  const Info * camera() const {return camera_.get();}

  Json counts() const
  {
    return {{"published_frames", published_}, {"received_frames", received_},
      {"depth_same_object_frames", same_object_}, {"depth_same_payload_frames", same_payload_},
      {"depth_intra_subscribers", depth_pub_->get_intra_process_subscription_count()},
      {"camera_info_intra_subscribers", info_pub_->get_intra_process_subscription_count()},
      {"depth_total_subscribers", depth_pub_->get_subscription_count()},
      {"camera_info_total_subscribers", info_pub_->get_subscription_count()}};
  }

private:
  bool connected() const
  {
    return depth_pub_->get_intra_process_subscription_count() == 1 && info_pub_->get_intra_process_subscription_count() == 1 &&
           depth_pub_->get_subscription_count() == 1 && info_pub_->get_subscription_count() == 1;
  }

  template<class Condition>
  void drain_until(Condition done)
  {
    const auto deadline = Clock::now() + std::chrono::seconds(1);
    while (!done() && rclcpp::ok() && Clock::now() < deadline) {
      executor_.spin_once(std::chrono::milliseconds(4));
    }
    if (!done()) {throw std::runtime_error("intra-process のメッセージ受信を確認できません");}
  }

  std::shared_ptr<rclcpp::Node> consumer_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<Image>::SharedPtr depth_pub_;
  rclcpp::Publisher<Info>::SharedPtr info_pub_;
  rclcpp::Subscription<Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<Info>::SharedPtr info_sub_;
  Image::ConstSharedPtr image_;
  Info::ConstSharedPtr camera_;
  const Info * last_info_{};
  size_t published_{}, received_{}, same_object_{}, same_payload_{};
};

void csv_number(std::ostream & out, double value)
{
  if (std::isfinite(value)) {out << value;}
}

void write_frame(std::ostream & out, size_t index, int64_t stamp, int64_t receive, const FrameResult & result,
  double deserialize, double dispatch, double publish_to_result, double replay_age, double elapsed)
{
  out << index << ',' << stamp << ',' << receive << ',' << result.status << ',' << result.valid_pixels << ',' << result.points;
  const auto field = [&](double value) {out << ','; csv_number(out, value);};
  field(result.inlier_fraction); field(result.rmse); field(result.correction); field(result.yaw);
  field(result.match && result.match->convergence_available ? result.match->converged : missing);
  field(result.match ? result.match->convergence_available : missing);
  field(deserialize); field(dispatch); field(result.projection_ms);
  field(result.match ? result.match->upload_ms : missing);
  field(result.match ? result.match->solve_ms : missing);
  field(result.quality_ms); field(publish_to_result); field(replay_age); field(elapsed);
  field(result.match ? static_cast<double>(result.match->upload_bytes) : missing);
  if (result.match && rigid_pose(result.match->pose)) {
    const auto & pose = result.match->pose;
    const Eigen::Quaternionf q(pose.block<3, 3>(0, 0));
    field(pose(0, 3)); field(pose(1, 3)); field(pose(2, 3));
    field(q.x()); field(q.y()); field(q.z()); field(q.w());
  } else {out << ",,,,,,,";}
  field(result.match ? result.match->download_ms : missing);
  field(result.match ? static_cast<double>(result.match->download_bytes) : missing);
  field(result.geometry);
  out << ',' << result.common_gate;
  field(result.prior_x);
  field(result.prior_y);
  field(result.fused_x);
  field(result.fused_y);
  field(result.fused_yaw);
  out << ',';
  if (result.last_correction_stamp_ns) {out << result.last_correction_stamp_ns;}
  out << '\n';
}

void run(const std::shared_ptr<rclcpp::Node> & node)
{
  const Config config(*node);
  auto reader = open_reader(config);
  const auto metadata = reader->get_metadata();
  const auto offset = std::llround(config.start * 1e9);
  if (offset > metadata.duration.count()) {throw std::invalid_argument("開始位置が bag の収録時間外です");}
  const auto start = std::chrono::duration_cast<std::chrono::nanoseconds>(
    metadata.starting_time.time_since_epoch()).count() + offset;
  const auto stop = config.duration > 0. ? start + std::llround(config.duration * 1e9) : std::numeric_limits<int64_t>::max();
  const RecordedInputs recorded(*reader, config);
  reader.reset();

  const auto map = load_xyz_map(config.map);
  if (map->size() < static_cast<size_t>(config.min_points)) {
    throw std::invalid_argument("PCD 地図の点数が不足しています");
  }
  auto matcher = make_matcher(config.backend, map, config.resolution, config.iterations, config.max_points, config.library);
  const QualityMap quality(map, config.inlier_distance, config.min_geometry > 0.);
  Runner runner(config, recorded, *matcher, quality);
  IntraProcessInput input(node, config);
  input.wait_for_connection();
  std::optional<ReplayVisualization> visualization;
  if (config.visualization) {
    visualization.emplace(*node);
    visualization->start(*node, *map, config);
  }

  reader = open_reader(config);
  rosbag2_storage::StorageFilter filter;
  filter.topics = {config.depth};
  reader->set_filter(filter);
  if (offset > 0) {reader->seek(start);}
  const auto directory = fs::path(config.output);
  std::ofstream csv(directory / "samples.csv");
  csv.exceptions(std::ios::badbit | std::ios::failbit);
  csv << std::setprecision(12);
  csv << "frame_index,stamp_ns,bag_receive_ns,status,valid_pixels,points,inlier_fraction,inlier_rmse_m,correction_m,"
    "correction_yaw_rad,converged,convergence_available,deserialize_ms,dispatch_ms,projection_ms,upload_ms,solve_ms,"
    "quality_ms,publish_to_result_ms,replay_age_ms,replay_elapsed_ms,upload_bytes,x,y,z,qx,qy,qz,qw,"
    "download_ms,download_bytes,geometry_ratio,common_gate,prior_x,prior_y,"
    "fused_x,fused_y,fused_yaw_rad,last_ndt_correction_stamp_ns\n";
  std::optional<int64_t> first_receive;
  Clock::time_point replay_start, last_result;
  size_t frames = 0, matched = 0, accepted = 0;
  bool logged_invalid_pose = false;
  bool logged_unwritten_pose = false;
  double visualization_ms = 0.;
  while (rclcpp::ok() && reader->has_next()) {
    const auto item = reader->read_next();
    if (item->topic_name != config.depth) {continue;}
    if (item->recv_timestamp < start) {continue;}
    if (item->recv_timestamp >= stop) {break;}
    if (!first_receive) {first_receive = item->recv_timestamp; replay_start = Clock::now();}
    const auto step = std::chrono::duration<double>((item->recv_timestamp - *first_receive) * 1e-9 / config.rate);
    const auto due = replay_start + std::chrono::duration_cast<Clock::duration>(step);
    const auto deserialize_start = Clock::now();
    auto image = read_sample<Image>(*item);
    const auto deserialize = milliseconds(Clock::now() - deserialize_start);
    const auto stamp = input_stamp_ns(image->header.stamp);
    const auto * camera = recorded.camera(image->header.frame_id, stamp);
    while (rclcpp::ok() && Clock::now() < due) {
      std::this_thread::sleep_until(std::min(due, Clock::now() + std::chrono::milliseconds(50)));
    }
    if (!rclcpp::ok()) {break;}
    input.camera(camera);
    const auto sent = Clock::now();
    input.depth(std::move(image));
    const auto received = Clock::now();
    VisualizationFrame view;
    const auto result = runner.process(input.image(), input.camera(), visualization ? &view : nullptr);
    last_result = Clock::now();
    ++frames;
    matched += result.match.has_value();
    accepted += result.status == "accepted";
    write_frame(csv, frames, stamp, item->recv_timestamp, result, deserialize,
      milliseconds(received - sent), milliseconds(last_result - sent),
      milliseconds(last_result - due), milliseconds(last_result - replay_start));
    if (visualization) {
      const auto view_start = Clock::now();
      visualization->publish_frame(stamp > 0 ? input.image().header.stamp : Stamp{}, view, result);
      visualization_ms += milliseconds(Clock::now() - view_start);
    }
    if (result.match && result.common_gate == "invalid_match_pose") {
      const bool unwritten = result.match->output_unwritten;
      auto & logged = unwritten ? logged_unwritten_pose : logged_invalid_pose;
      if (!logged) {
        std::cerr << config.backend << " NDT: " << result.status << " at " << stamp << " ns\n";
        if (!unwritten) {
          std::cerr << result.match->pose << '\n';
        }
        logged = true;
      }
    }
  }
  csv.close();
  if (!rclcpp::ok()) {throw std::runtime_error("NDT replay を中断しました");}
  if (!frames) {throw std::runtime_error("指定した区間に Depth フレームがありません");}
  auto manifest = input.counts();
  manifest.update(Json{{"backend", config.backend}, {"wall_elapsed_s", milliseconds(last_result - replay_start) / 1000.},
    {"replay_mode", "paced_lockstep"}, {"map_points", map->size()}, {"map_upload_bytes", matcher->map_upload_bytes()},
    {"processed", matched}, {"accepted", accepted},
    {"odom_source", config.odom_poses_path.empty() ? "recorded_same_epoch_interpolation" : "external_trajectory_interpolation"},
    {"initial_anchor_stamp_ns", runner.anchor_stamp() ? Json(runner.anchor_stamp()) : Json(nullptr)},
    {"prior_mode", config.ekf_ndt_feedback ? "accepted_ndt_updates_map_from_ekf_odom" :
      "fixed_initial_map_pose_and_open_loop_odom"}, {"depth_transport", "typed_intra_process"},
    {"input_payload_storage", "host"}, {"point_projection", "cpu"}, {"bag_decode", "cdr_to_typed_image"},
    {"reported_transfers", "adapter_explicit_only"}, {"visualization_enabled", config.visualization},
    {"visualization_publish_total_ms", config.visualization ? Json(visualization_ms) : Json(nullptr)}});
  std::ofstream details(directory / "manifest.json");
  details.exceptions(std::ios::badbit | std::ios::failbit);
  details << manifest.dump(2) << '\n';
  details.close();
  if (visualization) {visualization->flush(*node);}
  std::cout << config.backend << " NDT replay: " << accepted << '/' << frames << " pose updates\n";
}
}  // namespace
}  // namespace atd_localization::ndt

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto options = rclcpp::NodeOptions().use_intra_process_comms(true);
    atd_localization::ndt::run(std::make_shared<rclcpp::Node>("atd_ndt_bag_replay", options));
  } catch (const std::exception & error) {
    std::cerr << "NDT replay: " << error.what() << '\n';
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
