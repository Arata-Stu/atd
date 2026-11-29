#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <iterator>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "isaac_ros_visual_slam_interfaces/srv/localize_in_map.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace
{
using Json = nlohmann::json;
using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;
using Path = nav_msgs::msg::Path;
using Hint = geometry_msgs::msg::PoseWithCovarianceStamped;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
using Transforms = tf2_msgs::msg::TFMessage;
using Service = isaac_ros_visual_slam_interfaces::srv::LocalizeInMap;
using Stamp = builtin_interfaces::msg::Time;
using Steady = std::chrono::steady_clock;

int64_t stamp_ns(const Stamp & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
}

std::string trim_frame(const std::string & frame)
{
  const auto offset = frame.find_first_not_of('/');
  return offset == std::string::npos ? "" : frame.substr(offset);
}

template<typename Bytes>
std::string gid_hex(const Bytes & bytes)
{
  std::ostringstream text;
  text << std::hex << std::setfill('0');
  for (const auto byte : bytes) {text << std::setw(2) << static_cast<unsigned>(byte);}
  return text.str();
}

template<typename T>
T pixel(const uint8_t * data, bool swap)
{
  std::array<uint8_t, sizeof(T)> bytes;
  if (swap) {
    std::reverse_copy(data, data + sizeof(T), bytes.begin());
  } else {
    std::copy_n(data, bytes.size(), bytes.begin());
  }
  T result;
  std::memcpy(&result, bytes.data(), sizeof(T));
  return result;
}

struct Coordinate
{
  using Reader = double (*)(const uint8_t *, bool);
  std::size_t offset = 0;
  Reader read = nullptr;
};

template<typename T>
Coordinate coordinate(const Field & field, std::size_t step)
{
  if (field.count != 1 || field.offset > step || sizeof(T) > step - field.offset) {
    throw std::invalid_argument("点群座標fieldのoffset/countが不正です");
  }
  return {field.offset, [](const uint8_t * data, bool swap) {
      return static_cast<double>(pixel<T>(data, swap));
    }};
}

Coordinate point_coordinate(const Cloud & cloud, const std::string & name)
{
  const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(), [&](const Field & value) {
    return value.name == name;
  });
  if (field == cloud.fields.end()) {throw std::invalid_argument("点群に " + name + " fieldがありません");}
  switch (field->datatype) {
    case Field::FLOAT32: return coordinate<float>(*field, cloud.point_step);
    case Field::FLOAT64: return coordinate<double>(*field, cloud.point_step);
    case Field::INT8: return coordinate<int8_t>(*field, cloud.point_step);
    case Field::UINT8: return coordinate<uint8_t>(*field, cloud.point_step);
    case Field::INT16: return coordinate<int16_t>(*field, cloud.point_step);
    case Field::UINT16: return coordinate<uint16_t>(*field, cloud.point_step);
    case Field::INT32: return coordinate<int32_t>(*field, cloud.point_step);
    case Field::UINT32: return coordinate<uint32_t>(*field, cloud.point_step);
    default: throw std::invalid_argument("点群座標fieldの型に対応していません");
  }
}

std::vector<std::array<double, 3>> read_points(const Cloud & cloud)
{
  const std::array<Coordinate, 3> coordinates{
    point_coordinate(cloud, "x"), point_coordinate(cloud, "y"), point_coordinate(cloud, "z")};
  if (cloud.row_step == 0 || cloud.point_step == 0 ||
    cloud.width > cloud.row_step / cloud.point_step ||
    cloud.height > cloud.data.size() / cloud.row_step)
  {
    throw std::invalid_argument("点群のstepまたはデータ長が不正です");
  }
  const uint16_t endian = 1;
  const bool swap = cloud.is_bigendian == (*reinterpret_cast<const uint8_t *>(&endian) == 1);
  std::vector<std::array<double, 3>> points;
  points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
  for (std::size_t row = 0; row < cloud.height; ++row) {
    const auto * data = cloud.data.data() + row * cloud.row_step;
    for (std::size_t column = 0; column < cloud.width; ++column, data += cloud.point_step) {
      std::array<double, 3> point;
      for (std::size_t axis = 0; axis < coordinates.size(); ++axis) {
        const auto & coordinate = coordinates[axis];
        point[axis] = coordinate.read(data + coordinate.offset, swap);
      }
      if (std::all_of(point.begin(), point.end(), [](double value) {return std::isfinite(value);})) {
        points.push_back(point);
      }
    }
  }
  return points;
}

class CaptureCollector : public rclcpp::Node
{
public:
  explicit CaptureCollector(const rclcpp::NodeOptions & options)
  : Node("atd_map_collector", options)
  {
    const auto hint_topic = declare_parameter<std::string>("hint_topic", "");
    auto sensor = rclcpp::SensorDataQoS();
    tf_ = create_subscription<Transforms>("/tf", sensor,
      [this](const Transforms & msg, const rclcpp::MessageInfo & info) {on_tf(msg, info);});
    clouds_ = create_subscription<Cloud>("/visual_slam/vis/landmarks_cloud", sensor,
      [this](Cloud::ConstSharedPtr msg) {on_cloud(std::move(msg));});
    paths_ = create_subscription<Path>("/visual_slam/tracking/slam_path", sensor,
      [this](Path::UniquePtr msg) {on_path(std::move(msg));});
    diagnostics_ = create_subscription<Diagnostics>("/diagnostics", sensor,
      [this](const Diagnostics & msg) {on_diagnostic(msg);});
    if (!hint_topic.empty()) {
      hints_ = create_subscription<Hint>(hint_topic, 10, [this](const Hint & msg) {
        hint_ = {{"stamp_ns", std::to_string(stamp_ns(msg.header.stamp))}, {"frame", msg.header.frame_id}};
        RCLCPP_INFO(get_logger(), "VGL pose hint received; waiting for saved-map localization");
      });
    }
    client_ = create_client<Service>("/visual_slam/localize_in_map");
  }

  Json request(const Json & request)
  {
    const auto op = request.at("op").get<std::string>();
    if (op == "nodes") {
      Json names = Json::array();
      for (const auto & node : get_node_names()) {
        names.push_back(node.substr(node.find_last_of('/') + 1));
      }
      return names;
    }
    if (op == "subscribers") {return count_subscribers(request.at("topic").get<std::string>());}
    if (op == "service_ready") {return client_->service_is_ready();}
    if (op == "publishers") {
      Json publishers = Json::array();
      for (const auto & info : get_publishers_info_by_topic(request.at("topic").get<std::string>())) {
        publishers.push_back({{"node_name", info.node_name()}, {"node_namespace", info.node_namespace()},
          {"endpoint_gid", info.endpoint_gid()}});
      }
      return publishers;
    }
    if (op == "pin_tf") {
      tf_source_ = request.at("gid").get<std::string>();
      return nullptr;
    }
    if (op == "summary") {return summary();}
    if (op == "snapshot") {return snapshot();}
    throw std::invalid_argument("capture collector RPC が不正です");
  }

private:
  struct TransformSample
  {
    int64_t stamp;
    Json record;
  };

  bool accepts(int64_t stamp) const {return since_ && stamp >= *since_;}

  void on_diagnostic(const Diagnostics & msg)
  {
    const auto stamp = stamp_ns(msg.header.stamp);
    for (const auto & status : msg.status) {
      if (status.hardware_id != "visual_slam" || stamp < diagnostic_stamp_) {continue;}
      const bool localized = since_.has_value();
      map_status_.clear();
      vo_status_.clear();
      for (const auto & value : status.values) {
        if (value.key == "localized_in_exist_map") {map_status_ = value.value;}
        if (value.key == "vo_status") {vo_status_ = value.value;}
      }
      diagnostic_stamp_ = stamp;
      if (map_status_ == "Yes" && vo_status_ == "OK") {
        if (!since_) {since_ = stamp;}
        last_success_ = stamp;
      } else {
        since_.reset();
      }
      if (localized != since_.has_value()) {
        cloud_.reset();
        path_.reset();
        frames_.clear();
        RCLCPP_INFO_STREAM(get_logger(), "Saved-map localized: " << std::boolalpha << since_.has_value() <<
          "（診断stamp=" << diagnostic_stamp_ << " ns、localized_in_exist_map=" << map_status_ <<
          "、vo_status=" << vo_status_ << "）");
      }
    }
  }

  void on_tf(const Transforms & msg, const rclcpp::MessageInfo & info)
  {
    if (tf_source_.empty()) {return;}
    const auto & bytes = info.get_rmw_message_info().publisher_gid.data;
    if (std::none_of(std::begin(bytes), std::end(bytes), [](uint8_t b) {return b != 0;})) {
      throw std::invalid_argument("/tf メッセージの publisher GID を取得できません");
    }
    const auto gid = gid_hex(bytes);
    if (gid != tf_source_) {
      throw std::invalid_argument("/tf に cuVSLAM 以外の発行元があります（GID: " + gid +
        ", 期待値: " + tf_source_ + "）");
    }
    for (const auto & transform : msg.transforms) {
      const auto stamp = stamp_ns(transform.header.stamp);
      if (!accepts(stamp) || trim_frame(transform.header.frame_id) != "map") {continue;}
      const auto child = trim_frame(transform.child_frame_id);
      const auto & t = transform.transform.translation;
      const auto & q = transform.transform.rotation;
      if (!(std::isfinite(t.x) && std::isfinite(t.y) && std::isfinite(t.z) &&
        std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w)) ||
        q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w < 1e-18 || stamp < 0)
      {
        throw std::invalid_argument("TFが非有限または回転・stampが不正です");
      }
      const auto previous = frames_.find(child);
      if (previous != frames_.end() && previous->second.stamp > stamp) {continue;}
      const Json record{{"parent", "map"}, {"child", child}, {"stamp_ns", std::to_string(stamp)},
        {"translation", {t.x, t.y, t.z}}, {"rotation", {q.x, q.y, q.z, q.w}}};
      if (previous == frames_.end() || record != previous->second.record) {
        frames_.insert_or_assign(child, TransformSample{stamp, record});
        last_update_ = Steady::now();
      }
    }
  }

  void on_cloud(Cloud::ConstSharedPtr msg)
  {
    const auto stamp = stamp_ns(msg->header.stamp);
    if (!accepts(stamp)) {return;}
    if (!cloud_ || stamp > stamp_ns(cloud_->header.stamp) || cloud_->data != msg->data) {
      last_update_ = Steady::now();
    }
    if (msg->width && msg->height && (!cloud_ || stamp >= stamp_ns(cloud_->header.stamp))) {
      cloud_ = std::move(msg);
    }
  }

  void on_path(Path::UniquePtr msg)
  {
    const auto stamp = stamp_ns(msg->header.stamp);
    if (!accepts(stamp)) {return;}
    msg->poses.erase(std::remove_if(msg->poses.begin(), msg->poses.end(), [this](const auto & pose) {
      return !accepts(stamp_ns(pose.header.stamp));
    }), msg->poses.end());
    if (!path_ || stamp > stamp_ns(path_->header.stamp) || path_->poses != msg->poses) {
      last_update_ = Steady::now();
    }
    if (!msg->poses.empty() && (!path_ || stamp >= stamp_ns(path_->header.stamp))) {
      path_ = std::move(msg);
    }
  }

  Json summary() const
  {
    const auto tf = frames_.find("odom");
    return {
      {"quiet_s", std::chrono::duration<double>(Steady::now() - last_update_).count()},
      {"diagnostic_stamp", diagnostic_stamp_}, {"since", since_ ? Json(*since_) : Json(nullptr)},
      {"last_success", last_success_ ? Json(*last_success_) : Json(nullptr)},
      {"map_status", map_status_}, {"vo_status", vo_status_}, {"hint", hint_},
      {"cloud_stamp", cloud_ ? Json(stamp_ns(cloud_->header.stamp)) : Json(nullptr)},
      {"path_stamp", path_ ? Json(stamp_ns(path_->header.stamp)) : Json(nullptr)},
      {"tf_stamp", tf != frames_.end() ? Json(tf->second.stamp) : Json(nullptr)}};
  }

  Json snapshot() const
  {
    if (!cloud_ || !path_) {throw std::invalid_argument("No final landmarks or SLAM path received");}
    auto points = read_points(*cloud_);
    if (points.empty()) {throw std::invalid_argument("Final landmarks are empty");}
    const auto path_frame = trim_frame(path_->header.frame_id);
    std::vector<std::array<double, 3>> path;
    path.reserve(path_->poses.size());
    for (const auto & pose : path_->poses) {
      const auto & p = pose.pose.position;
      if (!(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))) {
        throw std::invalid_argument("SLAM軌跡が空または非有限です");
      }
      if (!pose.header.frame_id.empty() && trim_frame(pose.header.frame_id) != path_frame) {
        throw std::invalid_argument("SLAM軌跡に異なる座標系が混在しています");
      }
      path.push_back({p.x, p.y, p.z});
    }
    Json frames = Json::object();
    for (const auto & [child, tf] : frames_) {frames[child] = tf.record;}
    return {{"raw_points", std::move(points)}, {"raw_path", std::move(path)}, {"frames", std::move(frames)},
      {"cloud_frame", cloud_->header.frame_id}, {"path_frame", path_->header.frame_id},
      {"source_point_count", static_cast<uint64_t>(cloud_->width) * cloud_->height}};
  }

  std::string tf_source_, map_status_, vo_status_;
  std::map<std::string, TransformSample> frames_;
  int64_t diagnostic_stamp_ = -1;
  std::optional<int64_t> since_, last_success_;
  Json hint_;
  Cloud::ConstSharedPtr cloud_;
  Path::UniquePtr path_;
  Steady::time_point last_update_ = Steady::now();
  rclcpp::Subscription<Transforms>::SharedPtr tf_;
  rclcpp::Subscription<Cloud>::SharedPtr clouds_;
  rclcpp::Subscription<Path>::SharedPtr paths_;
  rclcpp::Subscription<Diagnostics>::SharedPtr diagnostics_;
  rclcpp::Subscription<Hint>::SharedPtr hints_;
  rclcpp::Client<Service>::SharedPtr client_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CaptureCollector>(
    rclcpp::NodeOptions().append_parameter_override("use_sim_time", true));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::string line;
  while (rclcpp::ok() && std::getline(std::cin, line)) {
    try {
      const auto request = Json::parse(line);
      Json value;
      if (request.at("op") == "spin") {
        const auto timeout = request.at("timeout_ms").get<int>();
        if (timeout < 0 || timeout > 1000) {throw std::invalid_argument("capture spin timeout が不正です");}
        executor.spin_once(std::chrono::milliseconds(timeout));
      } else {
        value = node->request(request);
      }
      std::cout << Json{{"value", std::move(value)}}.dump() << std::endl;
    } catch (const std::exception & error) {
      std::cout << Json{{"error", error.what()}}.dump() << std::endl;
    }
  }
  rclcpp::shutdown();
  return 0;
}
