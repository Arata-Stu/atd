#include "bag_input.hpp"
#include "stereo_rig.hpp"
#include "sample_alignment.hpp"
#include "../src/typed_bag_message.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/buffer_core.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace atd_vo
{
namespace
{
using atd_localization::read_sample;
using Info = sensor_msgs::msg::CameraInfo;
using Image = sensor_msgs::msg::Image;
using Imu = sensor_msgs::msg::Imu;
using TF = tf2_msgs::msg::TFMessage;
using Transform = geometry_msgs::msg::TransformStamped;
using Cameras = std::array<std::unique_ptr<Info>, 2>;

const std::array<std::string, 2> images{
  "/camera/camera/infra1/image_rect_raw", "/camera/camera/infra2/image_rect_raw"};
const std::array<std::string, 2> infos{
  "/camera/camera/infra1/camera_info", "/camera/camera/infra2/camera_info"};
const std::string raw_gyro = "/camera/camera/gyro/sample";
const std::string imu = "/camera/camera/imu";

// D455 の静的な校正値とジャイロを先に読む。記録順が画像より後の標本も補間に使える。
std::vector<GyroRate> read_calibration(
  const Options & options, Cameras & cameras, tf2::BufferCore & tf)
{
  rosbag2_cpp::Reader reader;
  reader.open(options.bag);
  std::map<std::string, std::string> topics;
  for (const auto & topic : reader.get_all_topics_and_types()) {
    topics.emplace(topic.name, topic.type);
  }
  const auto require = [&](const std::string & name, const char * type) {
    if (topics[name] != type) {
      throw std::invalid_argument("bag に必要な topic または型がありません: " + name);
    }
  };
  for (auto & name : images) {require(name, "sensor_msgs/msg/Image");}
  for (auto & name : infos) {require(name, "sensor_msgs/msg/CameraInfo");}
  require("/tf_static", "tf2_msgs/msg/TFMessage");

  rosbag2_storage::StorageFilter filter;
  filter.topics = {infos[0], infos[1], "/tf_static"};
  std::string gyro;
  if (options.gyro && (options.gyro_topic || topics.count(raw_gyro) || topics.count(imu))) {
    // gyro/sample が宣言だけされていて空の場合も、選択済みの imu を使う。
    gyro = options.gyro_topic.value_or(topics.count(raw_gyro) ? raw_gyro : imu);
    require(gyro, "sensor_msgs/msg/Imu");
    filter.topics.push_back(gyro);
  }
  reader.set_filter(filter);
  std::map<std::string, Transform> fixed;
  std::vector<std::pair<int64_t, Eigen::Vector3d>> samples;
  std::string gyro_frame;
  while (reader.has_next()) {
    const auto item = reader.read_next();
    if (item->topic_name == "/tf_static") {
      const auto tree = read_sample<TF>(*item);
      for (const auto & transform : tree->transforms) {
        const auto [it, added] = fixed.emplace(transform.child_frame_id, transform);
        if (!added && (it->second.header.frame_id != transform.header.frame_id ||
          it->second.transform != transform.transform))
        {
          throw std::invalid_argument("static TF が変化しています: " + transform.child_frame_id);
        }
      }
    } else if (item->topic_name == gyro) {
      const auto sample = read_sample<Imu>(*item);
      const auto & v = sample->angular_velocity;
      const Eigen::Vector3d w(v.x, v.y, v.z);
      if (sample->angular_velocity_covariance[0] < 0 || !w.allFinite()) {continue;}
      if (gyro_frame.empty()) {gyro_frame = sample->header.frame_id;}
      if (sample->header.frame_id != gyro_frame) {
        throw std::invalid_argument("ジャイロの座標系が変化しています");
      }
      samples.emplace_back(stamp(sample->header), w);
    } else {
      const auto i = item->topic_name == infos[0] ? 0 : 1;
      auto info = read_sample<Info>(*item);
      auto & previous = cameras[i];
      if (!previous) {
        previous = std::move(info);
      } else if (previous->width != info->width || previous->height != info->height ||
        previous->p != info->p || previous->header.frame_id != info->header.frame_id)
      {
        throw std::invalid_argument("収録中に校正値が変化しています: " + infos[i]);
      }
    }
  }
  if (!cameras[0] || !cameras[1]) {throw std::invalid_argument("左右の CameraInfo が必要です");}
  for (const auto & [child, transform] : fixed) {
    if (!tf.setTransform(transform, "planar_vo_bag", true)) {
      throw std::invalid_argument("不正な static TF: " + child);
    }
  }
  std::vector<GyroRate> rates;
  if (options.gyro_topic && samples.empty()) {
    throw std::invalid_argument("指定した topic に有効なジャイロ標本がありません: " + gyro);
  }
  if (!samples.empty()) {
    const auto pose = base_from(tf, gyro_frame);
    std::stable_sort(samples.begin(), samples.end(),
      [](const auto & a, const auto & b) {return a.first < b.first;});
    rates.reserve(samples.size());
    for (const auto & [t, w] : samples) {
      if (!rates.empty() && rates.back().stamp_ns == t) {continue;}
      const Eigen::Vector3d body = pose.linear() * w;
      rates.push_back({t, {body.x() - options.bias_x_rad_s, body.y() - options.bias_y_rad_s,
        body.z() - options.bias_rad_s}});
    }
  }
  if (options.gyro) {
    std::clog << "gyro_topic=" << (gyro.empty() ? "none" : gyro) << " samples=" << rates.size()
              << " frame=" << gyro_frame << '\n';
  }
  return rates;
}

struct Sample
{
  int64_t time;
  std::unique_ptr<Image> image;
};
}  // namespace

void read_bag(const Options & options, const std::function<void(const Frame &)> & callback)
{
  if (!std::isfinite(options.bias_rad_s) || !std::isfinite(options.max_gap_s) || options.max_gap_s <= 0. ||
    (options.gyro_xyz && (!std::isfinite(options.bias_x_rad_s) || !std::isfinite(options.bias_y_rad_s))))
  {
    throw std::invalid_argument("ジャイロバイアスまたは許容観測間隔が不正です");
  }
  if (options.gyro_topic && (!options.gyro ||
    (*options.gyro_topic != raw_gyro && *options.gyro_topic != imu)))
  {
    throw std::invalid_argument("--gyro-topic は --mode gyro で " + raw_gyro + " または " + imu + " を指定してください");
  }
  Cameras cameras;
  tf2::BufferCore tf;
  const auto rates = read_calibration(options, cameras, tf);
  rosbag2_cpp::Reader reader;
  reader.open(options.bag);
  rosbag2_storage::StorageFilter filter;
  filter.topics = {images[0], images[1]};
  reader.set_filter(filter);
  std::array<std::deque<Sample>, 2> queues;
  std::array<std::string, 2> ids;
  std::array<int64_t, 2> last{};
  std::array<size_t, 2> counts{};
  size_t pairs = 0;
  Frame frame{};
  const auto drain = [&](bool eof) {
    while (!queues[0].empty() && !queues[1].empty()) {
      const auto & left = queues[0].front();
      const auto & right = queues[1].front();
      auto & early = queues[left.time <= right.time ? 0 : 1];
      const auto next = early.size() > 1 ? std::optional<int64_t>(early[1].time) : std::nullopt;
      const auto match = stereo_match(early.front().time, std::max(left.time, right.time), next, eof);
      if (match == Match::wait) {break;}
      if (match == Match::skip_early) {early.pop_front(); continue;}
      if (pairs == 0) {
        // 保存する map の入力名と bag 内の光学フレームが異なると、後で深度を
        // 関連付ける際に誤った TF を引く。CameraInfo の対応は直後に検査する。
        if (options.require_d455_frames &&
          (ids[0] != "camera_infra1_optical_frame" || ids[1] != "camera_infra2_optical_frame"))
        {
          throw std::invalid_argument("保存画像には D455 標準の左右光学フレームが必要です: " +
            ids[0] + ", " + ids[1]);
        }
        configure_stereo(frame, cameras, ids, infos, tf);
      } else if (options.gyro) {
        frame.gyro_delta_rad.reset();
        frame.gyro_delta_xyz.reset();
        const auto delta = integrate_gyro(
          rates, frame.stamp_ns, left.time, options.max_gap_s, options.gyro_xyz);
        if (delta) {
          frame.gyro_delta_rad = (*delta)[2];
          if (options.gyro_xyz) {
            frame.gyro_delta_xyz.emplace((*delta)[0], (*delta)[1], (*delta)[2]);
          }
        }
      }
      frame.stamp_ns = left.time;
      frame.stereo_skew_ns = right.time - left.time;
      frame.left = left.image->data.data();
      frame.right = right.image->data.data();
      callback(frame);
      ++pairs;
      queues[0].pop_front();
      queues[1].pop_front();
    }
  };
  while (reader.has_next()) {
    const auto item = reader.read_next();
    const auto i = item->topic_name == images[0] ? 0 : 1;
    auto image = read_sample<Image>(*item);
    const auto t = stamp(image->header);
    if (t <= last[i]) {
      throw std::invalid_argument("画像の時刻が厳密な昇順ではありません: " + images[i]);
    }
    if (ids[i].empty()) {ids[i] = image->header.frame_id;}
    if (ids[i] != image->header.frame_id || image->width != cameras[i]->width ||
      image->height != cameras[i]->height || image->encoding != "mono8" ||
      image->step != image->width || image->data.size() != size_t(image->step) * image->height)
    {
      throw std::invalid_argument("画像の座標系・寸法・mono8 形式を確認してください: " + images[i]);
    }
    last[i] = t;
    ++counts[i];
    queues[i].push_back({t, std::move(image)});
    drain(false);
    // 片側の欠落で画像を無制限に保持しない。
    if (queues[i].size() > 128) {queues[i].pop_front();}
  }
  drain(true);
  std::clog << "infra1=" << counts[0] << " infra2=" << counts[1] << " pairs=" << pairs << '\n';
  if (pairs == 0) {throw std::runtime_error("左右の時刻差が 1 ms 未満の画像対がありません");}
}
}  // namespace atd_vo
