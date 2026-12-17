#pragma once

#include "bag_input.hpp"
#include "../src/camera_info_frame.hpp"
#include <array>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2/buffer_core.hpp>

namespace atd_vo
{
inline int64_t stamp(const std_msgs::msg::Header & header)
{
  const auto & t = header.stamp;
  if (t.sec < 0 || t.nanosec >= 1'000'000'000 || (t.sec == 0 && t.nanosec == 0) ||
    header.frame_id.empty())
  {
    throw std::invalid_argument("画像または IMU の header が不正です");
  }
  return int64_t(t.sec) * 1'000'000'000 + t.nanosec;
}

inline Eigen::Isometry3d base_from(const tf2::BufferCore & tf, const std::string & frame)
{
  const auto pose = tf.lookupTransform("base_link", frame, tf2::TimePointZero).transform;
  const auto & q = pose.rotation;
  const auto & p = pose.translation;
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
  result.translation() = Eigen::Vector3d(p.x, p.y, p.z);
  if (!result.matrix().allFinite()) {
    throw std::invalid_argument("base_link への static TF が不正です: " + frame);
  }
  return result;
}

template<class Cameras>
inline void configure_stereo(
  Frame & frame, const Cameras & cameras, const std::array<std::string, 2> & ids,
  const std::array<std::string, 2> & topics, const tf2::BufferCore & tf)
{
  const auto & left = *cameras[0];
  const auto & right = *cameras[1];
  // RealSense の右 CameraInfo は左光学フレームを基準に Tx を含む。
  // 外部パラメータには必ず左右それぞれの画像の frame_id を使う。
  if (!atd_localization::camera_info_frame_matches(0, topics, ids, left.header.frame_id, left.p[3]) ||
    !atd_localization::camera_info_frame_matches(1, topics, ids, right.header.frame_id, right.p[3]) ||
    !left.width || !left.height || left.width != right.width || left.height != right.height ||
    left.width > std::numeric_limits<int>::max() || left.height > std::numeric_limits<int>::max())
  {
    throw std::invalid_argument("ステレオ画像の座標系またはサイズと CameraInfo が一致しません");
  }
  frame.width = int(left.width);
  frame.height = int(left.height);
  frame.fx = left.p[0];
  frame.fy = left.p[5];
  frame.cx = left.p[2];
  frame.cy = left.p[6];
  const std::array<double, 12> expected{
    frame.fx, 0., frame.cx, 0., 0., frame.fy, frame.cy, 0., 0., 0., 1., 0.};
  for (size_t i = 0; i < expected.size(); ++i) {
    if (!std::isfinite(left.p[i]) || !std::isfinite(right.p[i]) ||
      std::abs(left.p[i] - expected[i]) > 1e-6 ||
      (i != 3 && std::abs(right.p[i] - expected[i]) > 1e-6))
    {
      throw std::invalid_argument("共通の内部パラメータで平行化された左右の P 行列が必要です");
    }
  }
  if (frame.fx <= 0 || frame.fy <= 0 || right.p[3] >= 0) {
    throw std::invalid_argument("P 行列の焦点距離または基線長が不正です");
  }
  frame.baseline_m = -right.p[3] / frame.fx;
  frame.base_from_left = base_from(tf, ids[0]);
  frame.base_from_right = base_from(tf, ids[1]);
  const auto relative = frame.base_from_left.inverse() * frame.base_from_right;
  if (!relative.linear().isIdentity(1e-5) ||
    (relative.translation() - Eigen::Vector3d(frame.baseline_m, 0., 0.)).norm() > 1e-5)
  {
    throw std::invalid_argument("左右の光学フレームの static TF と P 行列が一致しません");
  }
  std::clog << "stereo=" << frame.width << 'x' << frame.height
            << " fx=" << frame.fx << " fy=" << frame.fy << " cx=" << frame.cx
            << " cy=" << frame.cy << " baseline_m=" << frame.baseline_m
            << "\nbase_from_left=\n" << frame.base_from_left.matrix() << '\n';
}

}  // namespace atd_vo
