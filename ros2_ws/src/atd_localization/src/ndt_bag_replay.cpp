#include "ndt_backend.hpp"
#include "ndt_input.hpp"
#include "ndt_quality.hpp"
#include "typed_bag_message.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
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
#include <pcl/conversions.h>
#include <pcl/io/pcd_io.h>
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_transport/reader_writer_factory.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/buffer_core.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace atd_localization::ndt
{
namespace
{
using Clock = std::chrono::steady_clock;
using PointCloud = pcl::PointCloud<pcl::PointXYZ>;
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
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
      (backend != "pcl" && backend != "cundt") ||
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

  std::string bag, map, output, backend, library, depth, info, odom;
  double rate{}, start{}, duration{}, resolution{}, leaf{}, min_depth{}, max_depth{};
  double inlier_distance{}, min_inliers{}, min_geometry{}, max_translation{}, max_yaw{}, odom_gap{};
  int max_points{}, iterations{}, min_points{};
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

class RecordedInputs
{
public:
  RecordedInputs(rosbag2_cpp::Reader & reader, const Config & config)
  {
    const std::map<std::string, std::string> expected{
      {config.depth, "sensor_msgs/msg/Image"}, {config.info, "sensor_msgs/msg/CameraInfo"},
      {config.odom, "nav_msgs/msg/Odometry"}, {"/tf_static", "tf2_msgs/msg/TFMessage"}};
    if (expected.size() != 4) {throw std::invalid_argument("入力 topic が重複しています");}
    const auto topics = reader.get_all_topics_and_types();
    for (const auto & [name, type] : expected) {
      const auto matches = [&](const auto & topic) {return topic.name == name && topic.type == type;};
      if (std::none_of(topics.begin(), topics.end(), matches)) {
        throw std::invalid_argument("bag に必要な topic または型がありません: " + name + " (" + type + ")");
      }
    }

    rosbag2_storage::StorageFilter filter;
    filter.topics = {config.info, config.odom, "/tf_static"};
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
      } else if (item->topic_name == config.odom) {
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
  std::optional<Match> match;
};

class Runner
{
public:
  Runner(const Config & config, const RecordedInputs & recorded, Matcher & matcher, const QualityMap & quality)
  : config_(config), recorded_(recorded), matcher_(matcher), quality_(quality) {}

  FrameResult process(const Image & image, const Info * camera)
  {
    FrameResult result;
    const auto stamp = input_stamp_ns(image.header.stamp);
    if (stamp <= 0 || image.header.frame_id.empty() || (last_stamp_ && stamp <= *last_stamp_)) {
      result.status = "invalid_depth_stamp";
      return result;
    }
    last_stamp_ = stamp;
    if (!camera) {result.status = "missing_camera_info"; return result;}
    auto [at, inserted] = transforms_.try_emplace(image.header.frame_id);
    if (inserted) {at->second = recorded_.optical_to_base(image.header.frame_id);}
    if (!at->second) {result.status = "missing_static_tf"; return result;}
    const auto odom = recorded_.odom_at(stamp, config_.odom_gap);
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

    result.match = matcher_.align(projected.cloud, guess);
    const auto & match = *result.match;
    if (!rigid_pose(match.pose)) {
      result.status = result.common_gate = "invalid_match_pose";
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
  out << ',' << result.common_gate << '\n';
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

  auto map = std::make_shared<PointCloud>();
  {
    pcl::PCLPointCloud2 stored;
    if (pcl::io::loadPCDFile(config.map, stored) < 0) {throw std::invalid_argument("PCD を読み込めません");}
    for (const auto * axis : {"x", "y", "z"}) {
      const auto is_coordinate = [axis](const auto & field) {
        return field.name == axis && field.datatype == pcl::PCLPointField::FLOAT32 && field.count == 1;
      };
      if (std::count_if(stored.fields.begin(), stored.fields.end(), is_coordinate) != 1) {
        throw std::invalid_argument("PCD 地図に float32 の XYZ フィールドが必要です");
      }
    }
    pcl::fromPCLPointCloud2(stored, *map);
  }
  if (map->size() < static_cast<size_t>(config.min_points) ||
    std::any_of(map->begin(), map->end(), [](const auto & point) {return !point.getVector3fMap().allFinite();}))
  {
    throw std::invalid_argument("有限な XYZ を持つ PCD 地図と十分な点数が必要です");
  }
  auto matcher = make_matcher(config.backend, map, config.resolution, config.iterations, config.max_points, config.library);
  const QualityMap quality(map, config.inlier_distance, config.min_geometry > 0.);
  Runner runner(config, recorded, *matcher, quality);
  IntraProcessInput input(node, config);
  input.wait_for_connection();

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
    "download_ms,download_bytes,geometry_ratio,common_gate\n";
  std::optional<int64_t> first_receive;
  Clock::time_point replay_start, last_result;
  size_t frames = 0, matched = 0, accepted = 0;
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
    const auto result = runner.process(input.image(), input.camera());
    last_result = Clock::now();
    ++frames;
    matched += result.match.has_value();
    accepted += result.status == "accepted";
    write_frame(csv, frames, stamp, item->recv_timestamp, result, deserialize,
      milliseconds(received - sent), milliseconds(last_result - sent),
      milliseconds(last_result - due), milliseconds(last_result - replay_start));
  }
  csv.close();
  if (!rclcpp::ok()) {throw std::runtime_error("NDT replay を中断しました");}
  if (!frames) {throw std::runtime_error("指定した区間に Depth フレームがありません");}
  auto manifest = input.counts();
  manifest.update(Json{{"backend", config.backend}, {"wall_elapsed_s", milliseconds(last_result - replay_start) / 1000.},
    {"replay_mode", "paced_lockstep"}, {"map_points", map->size()}, {"map_upload_bytes", matcher->map_upload_bytes()},
    {"processed", matched}, {"accepted", accepted}, {"odom_source", "recorded_same_epoch_interpolation"},
    {"initial_anchor_stamp_ns", runner.anchor_stamp() ? Json(runner.anchor_stamp()) : Json(nullptr)},
    {"prior_mode", "fixed_initial_map_pose_and_open_loop_odom"}, {"depth_transport", "typed_intra_process"},
    {"input_payload_storage", "host"}, {"point_projection", "cpu"}, {"bag_decode", "cdr_to_typed_image"},
    {"reported_transfers", "adapter_explicit_only"}});
  std::ofstream details(directory / "manifest.json");
  details.exceptions(std::ios::badbit | std::ios::failbit);
  details << manifest.dump(2) << '\n';
  details.close();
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
