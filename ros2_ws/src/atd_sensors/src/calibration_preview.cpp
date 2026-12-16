// Sample full-resolution corners in the D455 process. Only thumbnails leave this component.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <stdexcept>
#include <vector>
#include <nlohmann/json.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/string.hpp>

namespace atd_sensors
{
using namespace std::chrono_literals;
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Text = std_msgs::msg::String;
using Json = nlohmann::json;

static std::string jpeg64(const cv::Mat & gray)
{
  cv::Mat small;
  double scale = std::min(1., 400. / gray.cols);
  cv::resize(gray, small, {}, scale, scale, cv::INTER_AREA);
  std::vector<unsigned char> bytes;
  cv::imencode(".jpg", small, bytes, {cv::IMWRITE_JPEG_QUALITY, 75});
  const char * alphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string output;
  for (size_t i = 0; i < bytes.size(); i += 3) {
    unsigned n = bytes[i] << 16;
    if (i + 1 < bytes.size()) {n |= bytes[i + 1] << 8;}
    if (i + 2 < bytes.size()) {n |= bytes[i + 2];}
    output += alphabet[n >> 18];
    output += alphabet[(n >> 12) & 63];
    output += i + 1 < bytes.size() ? alphabet[(n >> 6) & 63] : '=';
    output += i + 2 < bytes.size() ? alphabet[n & 63] : '=';
  }
  return output;
}

class CalibrationPreview : public rclcpp::Node
{
  static int64_t stamp(const Image::ConstSharedPtr & msg)
  {
    return rclcpp::Time(msg->header.stamp).nanoseconds();
  }

public:
  explicit CalibrationPreview(const rclcpp::NodeOptions & options)
  : Node("atd_calibration_preview", options)
  {
    mode_ = declare_parameter<std::string>("mode", "stereo_calib");
    const auto encoded = declare_parameter<std::string>("reference_json", "");
    if (encoded.rfind("json:", 0) != 0) {throw std::invalid_argument("D455 reference is missing");}
    reference_ = Json::parse(encoded.substr(5));
    if (mode_ == "stereo_rgb_calib") {eyes_.push_back("color");}
    pub_ = create_publisher<Text>("/camera/calibration/preview", rclcpp::SensorDataQoS().keep_last(1));
    ref_pub_ = create_publisher<Text>("/camera/calibration/reference", 1);
    for (const auto & eye : eyes_) {
      const std::string path = "/camera/camera/" + eye + "/";
      images_.push_back(create_subscription<Image>(
        path + (eye == "color" ? "image_raw" : "image_rect_raw"), rclcpp::SensorDataQoS(),
        [this, eye](Image::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> guard(lock_);
          auto & q = queues_[eye];
          q.push_back(msg);
          if (q.size() > 12) {q.pop_front();}
        }));
      info_.push_back(create_subscription<Info>(path + "camera_info", rclcpp::SensorDataQoS(),
        [this, eye](Info::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> guard(lock_);
          latest_[eye] = msg;
        }));
    }
    group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timer_ = create_wall_timer(200ms, [this]() {
      try {sample();} catch (const std::exception & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", e.what());
      }
    }, group_);
  }

private:
  void sample()
  {
    Text reference;
    reference.data = reference_.dump();
    ref_pub_->publish(reference);
    std::map<std::string, Image::ConstSharedPtr> frames;
    Json out = {{"mode", mode_}, {"sdk", reference_}, {"synced", true}};
    {
      std::lock_guard<std::mutex> guard(lock_);
      for (const auto & eye : eyes_) {
        if (queues_[eye].empty() || !latest_[eye]) {return;}
      }
      // The slowest stream determines how far the synchronized window has advanced.
      int64_t anchor = stamp(queues_["infra1"].back());
      for (const auto & eye : eyes_) {anchor = std::min(anchor, stamp(queues_[eye].back()));}
      if (anchor <= last_) {return;}
      last_ = anchor;
      for (const auto & eye : eyes_) {
        const auto & q = queues_[eye];
        auto delta = [anchor](const auto & msg) {return std::abs(stamp(msg) - anchor);};
        frames[eye] = *std::min_element(q.begin(), q.end(),
          [&](const auto & a, const auto & b) {return delta(a) < delta(b);});
        const auto & c = *latest_[eye];
        out["info"][eye] = {{"size", {c.width, c.height}}, {"frame", c.header.frame_id},
          {"model", c.distortion_model}, {"K", c.k}, {"D", c.d}, {"P", c.p}, {"R", c.r}};
      }
    }
    std::vector<cv::Point2f> left;
    for (const auto & eye : eyes_) {
      const auto & msg = *frames[eye];
      const bool color = eye == "color";
      if ((color && msg.encoding != "rgb8" && msg.encoding != "bgr8") ||
        (!color && msg.encoding != "mono8" && msg.encoding != "8UC1") ||
        !msg.width || !msg.height || msg.step < msg.width * (color ? 3u : 1u) ||
        msg.data.size() < size_t(msg.step) * msg.height ||
        out["info"][eye]["size"] != Json::array({msg.width, msg.height})) {return;}
      cv::Mat raw(msg.height, msg.width, color ? CV_8UC3 : CV_8UC1,
        const_cast<uint8_t *>(msg.data.data()), msg.step);
      cv::Mat gray;
      if (color) {cv::cvtColor(raw, gray, msg.encoding == "rgb8" ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);}
      else {gray = raw;}
      const auto ns = stamp(frames[eye]);
      if (std::abs(ns - stamp(frames["infra1"])) > (color ? 12000000 : 1000000)) {out["synced"] = false;}
      out["stamps"][eye] = std::to_string(ns);
      out["images"][eye] = jpeg64(gray);
      cv::Mat edges;
      cv::Scalar mean, deviation;
      cv::Laplacian(gray, edges, CV_32F);
      cv::meanStdDev(edges, mean, deviation);
      out["sharpness"][eye] = deviation[0] * deviation[0];
      std::vector<cv::Point2f> points;
      if (cv::findChessboardCornersSB(gray, {9, 6}, points, cv::CALIB_CB_NORMALIZE_IMAGE)) {
        if (eye == "infra1") {left = points;}
        else if (!left.empty() && (points.back()-points.front()).dot(left.back()-left.front()) < 0) {
          std::reverse(points.begin(), points.end());
        }
        for (const auto & p : points) {out["points"][eye].push_back({p.x, p.y});}
      } else {out["points"][eye] = Json::array();}
    }
    Text msg;
    msg.data = out.dump();
    pub_->publish(msg);
  }

  std::mutex lock_;
  int64_t last_{0};
  std::vector<std::string> eyes_{"infra1", "infra2"};
  std::string mode_;
  Json reference_;
  std::map<std::string, std::deque<Image::ConstSharedPtr>> queues_;
  std::map<std::string, Info::ConstSharedPtr> latest_;
  std::vector<rclcpp::Subscription<Image>::SharedPtr> images_;
  std::vector<rclcpp::Subscription<Info>::SharedPtr> info_;
  rclcpp::Publisher<Text>::SharedPtr pub_, ref_pub_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace atd_sensors
RCLCPP_COMPONENTS_REGISTER_NODE(atd_sensors::CalibrationPreview)
