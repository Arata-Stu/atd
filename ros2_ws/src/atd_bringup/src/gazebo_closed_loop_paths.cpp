#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <iterator>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>

#include "atd_control/pure_pursuit.hpp"
#include "atd_interfaces/msg/control_status.hpp"
#include "atd_interfaces/msg/localization_status.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Vector3.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace
{
using Json = nlohmann::json;
using Pose = geometry_msgs::msg::PoseStamped;
using Point = geometry_msgs::msg::Point;
using Quat = geometry_msgs::msg::Quaternion;
using Path = nav_msgs::msg::Path;
using Marker = visualization_msgs::msg::Marker;
using Markers = visualization_msgs::msg::MarkerArray;
using String = std_msgs::msg::String;
using Localization = atd_interfaces::msg::LocalizationStatus;
using Control = atd_interfaces::msg::ControlStatus;
using Stamp = std::int64_t;
using Segment = std::pair<std::string, std::uint32_t>;
constexpr double tau = 6.2831853071795864769;

Stamp stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  return Stamp{stamp.sec} * 1'000'000'000 + stamp.nanosec;
}

Point point(double x, double y, double z = 0.)
{
  Point p;
  p.x = x;
  p.y = y;
  p.z = z;
  return p;
}

bool finite(const Point & p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

double yaw(const Quat & q)
{
  return atd_control::yaw_from_quaternion(q.x, q.y, q.z, q.w);
}

Pose map_pose(Stamp stamp, double x, double y, double angle)
{
  Pose result;
  result.header.frame_id = "map";
  result.header.stamp = rclcpp::Time(stamp);
  result.pose.position = point(x, y);
  result.pose.orientation.z = std::sin(angle / 2);
  result.pose.orientation.w = std::cos(angle / 2);
  return result;
}

void color(Marker & marker, float r, float g, float b)
{
  marker.color.r = r;
  marker.color.g = g;
  marker.color.b = b;
  marker.color.a = 1.;
}

Marker arrow(const std::string & name, const std::optional<Pose> & pose,
  double length, double width, double lift, const std::array<float, 3> & rgb)
{
  Marker marker;
  marker.ns = name;
  marker.type = Marker::ARROW;
  marker.header.frame_id = "map";
  marker.action = pose ? Marker::ADD : Marker::DELETE;
  if (pose) {
    marker.header = pose->header;
    marker.pose = pose->pose;
    marker.pose.position.z += lift;
    marker.scale.x = length;
    marker.scale.y = marker.scale.z = width;
    color(marker, rgb[0], rgb[1], rgb[2]);
  }
  return marker;
}

class History
{
public:
  explicit History(std::size_t limit) : limit_(limit) {}

  void add(Pose pose, double height)
  {
    current = pose;
    if (limit_ == 0) {
      return;
    }
    Point position = pose.pose.position;
    position.z = height;
    if (!last_ || std::hypot(position.x - last_->x, position.y - last_->y, position.z - last_->z) >= .04) {
      if (points.size() == limit_) {
        points.pop_front();
      }
      points.push_back(std::move(pose));
      last_ = position;
      changed = true;
    }
  }

  void new_segment()
  {
    points.clear();
    last_.reset();
    changed = true;
  }

  std::optional<Pose> current;
  std::deque<Pose> points;
  bool changed{};

private:
  std::size_t limit_;
  std::optional<Point> last_;
};

struct WorldPose {Stamp stamp; double x, y, yaw;};

struct Alignment
{
  WorldPose anchor;
  Point origin;
  tf2::Quaternion rotation;

  explicit Alignment(const WorldPose & source, const Pose & destination)
  : anchor(source), origin(destination.pose.position)
  {
    const auto & q = destination.pose.orientation;
    tf2::Quaternion inverse_heading;
    inverse_heading.setRPY(0., 0., -anchor.yaw);
    rotation = tf2::Quaternion(q.x, q.y, q.z, q.w).normalized() * inverse_heading;
  }

  void add(History & history, const WorldPose & sample) const
  {
    const auto delta = tf2::quatRotate(rotation, tf2::Vector3(sample.x - anchor.x, sample.y - anchor.y, 0.));
    tf2::Quaternion heading;
    heading.setRPY(0., 0., sample.yaw);
    const auto q = rotation * heading;
    Quat orientation;
    orientation.x = q.x();
    orientation.y = q.y();
    orientation.z = q.z();
    orientation.w = q.w();
    history.add(map_pose(sample.stamp, origin.x + delta.x(), origin.y + delta.y(), yaw(orientation)),
      origin.z + delta.z());
  }
};

class ClosedLoopPaths : public rclcpp::Node
{
public:
  ClosedLoopPaths()
  : Node("atd_gazebo_closed_loop_paths"), rviz_(declare_parameter("rviz", true)),
    gt_(rviz_ ? 8192 : 0), estimate_(rviz_ ? 8192 : 0)
  {
    const auto config = Json::parse(declare_parameter("verified_reference_json", std::string("{}")));
    identity_ = config.at("identity");
    references_ = config.at("lines");
    const auto stream = declare_parameter("gt_stream_id", std::string{});
    footprint_ = Json::parse(declare_parameter("footprint_json", std::string("null")));
    world_sub_ = create_subscription<Pose>("/atd/gazebo/ground_truth_pose", rclcpp::SensorDataQoS(),
      [this](Pose::ConstSharedPtr msg) {world_pose(*msg);});
    loc_sub_ = create_subscription<Localization>("/localization/status", 10,
      [this](Localization::ConstSharedPtr msg) {localization(*msg);});
    if (!stream.empty() && !footprint_.is_null()) {
      live_metadata_ = identity_;
      live_metadata_["stream_id"] = stream;
      live_metadata_["footprint"] = footprint_;
      live_ = create_publisher<String>("/atd/gazebo/aligned_ground_truth", rclcpp::SensorDataQoS());
      live_timer_ = rclcpp::create_timer(this, get_clock(), std::chrono::milliseconds(100),
          [this]() {publish_live();});
    }
    if (!rviz_) {
      return;
    }
    auto latched = rclcpp::QoS(1).transient_local();
    reference_ = create_publisher<Path>("/atd/gazebo/reference_path", latched);
    gt_path_ = create_publisher<Path>("/atd/gazebo/ground_truth_path", latched);
    estimate_path_ = create_publisher<Path>("/atd/gazebo/estimated_path", latched);
    markers_ = create_publisher<Markers>("/atd/gazebo/current_poses", latched);
    lookahead_ = create_publisher<Markers>("/atd/gazebo/lookahead_markers", 1);
    pursuit_sub_ = create_subscription<Control>("/atd/gazebo/pursuit_status", 1,
      [this](Control::ConstSharedPtr msg) {
        pursuit_ = msg->valid ? msg : nullptr;
        publish_lookahead();
      });
    show_reference(declare_parameter("line", std::string("raceline")));
    reference_sub_ = create_subscription<String>("/atd/gazebo/reference_line", latched,
      [this](String::ConstSharedPtr msg) {receive_reference(*msg);});
    timer_ = rclcpp::create_timer(this, get_clock(), std::chrono::milliseconds(200), [this]() {publish();});
  }

private:
  template<typename T> bool valid_identity(const T & msg)
  {
    return msg.map_id == identity_.at("map_id").get_ref<const std::string &>() &&
           msg.map_sha256 == identity_.at("map_sha256").get_ref<const std::string &>() &&
           msg.hdmap_sha256 == identity_.at("hdmap_sha256").get_ref<const std::string &>();
  }

  void world_pose(const Pose & msg)
  {
    const auto stamp = stamp_ns(msg.header.stamp);
    const auto & p = msg.pose.position;
    if (msg.header.frame_id != "gazebo_world" || stamp < 0 || (gt_stamp_ && stamp <= *gt_stamp_) || !finite(p)) {
      return;
    }
    try {
      WorldPose sample{stamp, p.x, p.y, yaw(msg.pose.orientation)};
      gt_stamp_ = stamp;
      if (alignment_) {
        alignment_->add(gt_, sample);
      } else {
        world_.push_back(sample);
        if (world_.size() > 128) {world_.pop_front();}
        align();
      }
    } catch (const std::invalid_argument & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
    }
  }

  void localization(const Localization & msg)
  {
    if (msg.header.frame_id != "map" || msg.session_id.empty() || msg.state != "tracking" || !valid_identity(msg)) {
      segment_.reset();
      estimate_.current.reset();
      waiting_.clear();
      pursuit_.reset();
      publish_lookahead();
      return;
    }
    const auto stamp = stamp_ns(msg.header.stamp);
    if (stamp <= 0 || (estimate_stamp_ && stamp <= *estimate_stamp_) || !finite(msg.pose.position)) {
      return;
    }
    double angle;
    try {
      angle = yaw(msg.pose.orientation);
    } catch (const std::invalid_argument &) {return;}
    Segment key{msg.session_id, msg.epoch};
    if (segment_ != key) {
      estimate_.new_segment();
      waiting_.clear();
      segment_ = std::move(key);
    }
    estimate_stamp_ = stamp;
    const auto & p = msg.pose.position;
    estimate_.add(map_pose(stamp, p.x, p.y, angle), p.z);
    if (!alignment_) {
      Pose pose;
      pose.header = msg.header;
      pose.pose = msg.pose;
      waiting_.push_back(std::move(pose));
      if (waiting_.size() > 32) {waiting_.pop_front();}
      align();
    }
    publish_lookahead();
  }

  void align()
  {
    while (!waiting_.empty() && !world_.empty()) {
      const auto stamp = stamp_ns(waiting_.front().header.stamp);
      if (stamp > world_.back().stamp) {return;}
      auto pose = std::move(waiting_.front());
      waiting_.pop_front();
      const auto after = std::lower_bound(world_.begin(), world_.end(), stamp,
        [](const auto & sample, auto time) {return sample.stamp < time;});
      WorldPose anchor = *after;
      if (after->stamp != stamp) {
        if (after == world_.begin() || after->stamp - std::prev(after)->stamp > 250'000'000) {continue;}
        const auto & before = *std::prev(after);
        const double f = double(stamp - before.stamp) / (after->stamp - before.stamp);
        anchor = {stamp, before.x + f * (after->x - before.x), before.y + f * (after->y - before.y),
          std::remainder(before.yaw + f * std::remainder(after->yaw - before.yaw, tau), tau)};
      }
      alignment_.emplace(anchor, pose);
      alignment_->add(gt_, anchor);
      for (const auto & world : world_) {
        if (world.stamp > stamp) {alignment_->add(gt_, world);}
      }
      world_.clear();
      waiting_.clear();
      return;
    }
  }

  void receive_reference(const String & msg)
  {
    try {
      const auto data = Json::parse(msg.data);
      for (auto key : {"map_id", "map_sha256", "hdmap_sha256"}) {
        if (data.at(key) != identity_.at(key)) {throw std::invalid_argument("参照ラインの地図・版が一致しません");}
      }
      const auto & raw = data.at("stamp_ns");
      if (!raw.is_number_integer() ||
        (raw.is_number_unsigned() && raw.get<std::uint64_t>() > static_cast<std::uint64_t>(std::numeric_limits<Stamp>::max())))
      {
        throw std::invalid_argument("参照ラインの時刻が不正です");
      }
      const auto stamp = raw.get<Stamp>();
      const auto line = data.at("line").get<std::string>();
      if (stamp < selection_stamp_ || !references_.contains(line)) {return;}
      selection_stamp_ = stamp;
      if (selection_ != line) {
        show_reference(line);
        publish_lookahead();
      }
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
    }
  }

  void show_reference(const std::string & line)
  {
    Path path;
    path.header.frame_id = "map";
    for (const auto & p : references_.at(line)) {
      path.poses.push_back(map_pose(0, p.at(0).get<double>(), p.at(1).get<double>(), 0.));
    }
    reference_->publish(path);
    selection_ = line;
  }

  Stamp lookahead_remaining() const
  {
    if (!pursuit_ || !segment_) {return 0;}
    const auto & sample = *pursuit_;
    if (sample.controller != "pure_pursuit" || sample.header.frame_id != "map" || sample.line != selection_ ||
      sample.map_id != identity_.at("map_id").get_ref<const std::string &>() ||
      sample.map_sha256 != identity_.at("map_sha256").get_ref<const std::string &>() ||
      sample.hdmap_sha256 != identity_.at("hdmap_sha256").get_ref<const std::string &>() ||
      Segment{sample.session_id, sample.epoch} != *segment_)
    {
      return 0;
    }
    const auto stamp = stamp_ns(sample.header.stamp), current = now().nanoseconds();
    if (stamp <= selection_stamp_ || stamp > current || !std::isfinite(sample.validity_s) || sample.validity_s <= 0. ||
      !std::isfinite(sample.pose.position.x) || !std::isfinite(sample.pose.position.y) ||
      !std::isfinite(sample.target.x) || !std::isfinite(sample.target.y))
    {
      return 0;
    }
    return std::max<Stamp>(0, stamp + std::llround(std::min(.25, sample.validity_s) * 1e9) - current);
  }

  void publish_lookahead()
  {
    if (!lookahead_) {return;}
    const auto remaining = lookahead_remaining();
    const auto sample = remaining ? pursuit_ : nullptr;
    if (sample == drawn_pursuit_) {return;}
    drawn_pursuit_ = sample;
    Markers set;
    set.markers.resize(2);
    auto & target = set.markers[0];
    auto & line = set.markers[1];
    target.type = Marker::SPHERE;
    line.type = Marker::LINE_STRIP;
    line.id = 1;
    for (auto & marker : set.markers) {
      marker.ns = "Pure Pursuit";
      marker.header.frame_id = "map";
      marker.action = sample ? Marker::ADD : Marker::DELETE;
      if (sample) {
        marker.header = sample->header;
        marker.pose.orientation.w = 1.;
        marker.lifetime = rclcpp::Duration::from_nanoseconds(remaining);
        color(marker, .77f, .30f, 1.f);
      }
    }
    if (sample) {
      target.pose.position = point(sample->target.x, sample->target.y, .35);
      target.scale.x = target.scale.y = target.scale.z = .30;
      line.scale.x = .06;
      line.points = {point(sample->pose.position.x, sample->pose.position.y, .35), target.pose.position};
    }
    lookahead_->publish(set);
  }

  Marker footprint_marker() const
  {
    Marker marker;
    marker.ns = "Gazebo GT footprint";
    marker.type = Marker::LINE_STRIP;
    marker.header.frame_id = "map";
    if (!gt_.current || footprint_.is_null()) {
      marker.action = Marker::DELETE;
      return marker;
    }
    const double rear = footprint_.at("rear_axle_to_rear"), margin = footprint_.at("margin");
    const double front = footprint_.at("vehicle_length").get<double>() - rear + margin, back = -rear - margin;
    const double half = footprint_.at("vehicle_width").get<double>() / 2 + margin;
    marker.header = gt_.current->header;
    marker.pose = gt_.current->pose;
    marker.points = {point(back, -half, .14), point(front, -half, .14), point(front, half, .14),
      point(back, half, .14), point(back, -half, .14)};
    marker.scale.x = .025;
    color(marker, .1f, .95f, 1.f);
    return marker;
  }

  void publish_live()
  {
    if (!gt_.current || gt_.current == last_live_) {return;}
    last_live_ = gt_.current;
    const auto & sample = *last_live_;
    auto data = live_metadata_;
    data.update({{"frame", sample.header.frame_id}, {"stamp_s", stamp_ns(sample.header.stamp) * 1e-9},
      {"x", sample.pose.position.x}, {"y", sample.pose.position.y}, {"yaw", yaw(sample.pose.orientation)}});
    String msg;
    msg.data = data.dump();
    live_->publish(msg);
  }

  void publish()
  {
    publish_lookahead();
    for (const auto & entry : {std::make_pair(&gt_, gt_path_), std::make_pair(&estimate_, estimate_path_)}) {
      if (entry.first->changed) {
        Path path;
        path.header.frame_id = "map";
        path.header.stamp = now();
        path.poses.assign(entry.first->points.begin(), entry.first->points.end());
        entry.second->publish(path);
        entry.first->changed = false;
      }
    }
    if (gt_.current != last_gt_ || estimate_.current != last_estimate_) {
      Markers state;
      state.markers = {
        arrow("Gazebo GT", gt_.current, .8, .18, .10, {.24f, .69f, 1.f}),
        arrow("Localization", estimate_.current, .55, .12, .25, {1.f, .55f, .12f}), footprint_marker()};
      markers_->publish(state);
      last_gt_ = gt_.current;
      last_estimate_ = estimate_.current;
    }
  }

  bool rviz_;
  History gt_, estimate_;
  Json identity_, references_, footprint_, live_metadata_;
  std::string selection_;
  Stamp selection_stamp_{};
  std::optional<Stamp> gt_stamp_, estimate_stamp_;
  std::optional<Segment> segment_;
  std::optional<Alignment> alignment_;
  std::deque<WorldPose> world_;
  std::deque<Pose> waiting_;
  std::optional<Pose> last_live_, last_gt_, last_estimate_;
  Control::ConstSharedPtr pursuit_, drawn_pursuit_;
  rclcpp::Subscription<Pose>::SharedPtr world_sub_;
  rclcpp::Subscription<Localization>::SharedPtr loc_sub_;
  rclcpp::Subscription<String>::SharedPtr reference_sub_;
  rclcpp::Subscription<Control>::SharedPtr pursuit_sub_;
  rclcpp::Publisher<Path>::SharedPtr reference_, gt_path_, estimate_path_;
  rclcpp::Publisher<Markers>::SharedPtr markers_, lookahead_;
  rclcpp::Publisher<String>::SharedPtr live_;
  rclcpp::TimerBase::SharedPtr timer_, live_timer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ClosedLoopPaths>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("atd_gazebo_closed_loop_paths"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
