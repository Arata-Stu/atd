#pragma once

#include <memory>
#include "bag_input.hpp"
#include "slam_axes.hpp"
#include "cuvslam/cuvslam2_internal.h"

namespace atd_vo
{
using cuvslam::Odometry;

inline cuvslam::Camera camera(const Frame & f, const Eigen::Isometry3d & base_from_camera)
{
  cuvslam::Camera cam{};
  cam.size = {f.width, f.height};
  cam.focal = {float(f.fx), float(f.fy)};
  cam.principal = {float(f.cx), float(f.cy)};
  const Eigen::Quaterniond q(base_from_camera.rotation());
  const auto & t = base_from_camera.translation();
  cam.rig_from_camera.rotation = {float(q.x()), float(q.y()), float(q.z()), float(q.w())};
  cam.rig_from_camera.translation = {float(t.x()), float(t.y()), float(t.z())};
  return cam;
}

inline std::unique_ptr<Odometry> create_odometry(const Frame & f, bool slam)
{
  cuvslam::Rig rig;
  rig.cameras = {camera(f, f.base_from_left), camera(f, f.base_from_right)};
  Odometry::Config config{};
  config.use_gpu = true;
  config.async_sba = false;
  config.enable_observations_export = slam;
  config.enable_landmarks_export = slam;
  config.rectified_stereo_camera = true;
  config.odometry_mode = Odometry::OdometryMode::Multicamera;
  return std::make_unique<Odometry>(rig, config);
}

// VO とジャイロは ROS の base_link 軸で処理し続ける。SLAM に渡す
// rig_from_camera は出力側だけを変換し、光学座標・画素はそのまま使う。
inline cuvslam::Rig slam_rig(const Frame & frame)
{
  const auto c = atd_vo::slam_from_base();
  cuvslam::Rig rig;
  rig.cameras = {camera(frame, c * frame.base_from_left), camera(frame, c * frame.base_from_right)};
  return rig;
}

inline Odometry::ImageSet stereo_images(const Frame & frame)
{
  Odometry::ImageSet images(2);
  for (unsigned int i = 0; i < 2; ++i) {
    auto & image = images[i];
    image.pixels = i ? frame.right : frame.left;
    image.width = image.pitch = frame.width;
    image.height = frame.height;
    image.encoding = cuvslam::ImageData::Encoding::MONO;
    image.data_type = cuvslam::ImageData::DataType::UINT8;
    image.is_gpu_mem = false;
    image.timestamp_ns = frame.stamp_ns + (i ? frame.stereo_skew_ns : 0);
    image.camera_index = i;
  }
  return images;
}
}  // namespace atd_vo
