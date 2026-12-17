#pragma once

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>

#include "bag_input.hpp"

namespace atd_vo
{
// SLAM キーフレームの時だけ callback 内で左右の画素を退避する。
// 最適化済みの地図姿勢は全画像の処理後に landmark_frames.py が照合する。
class LandmarkFrames
{
  std::ofstream rig_, stamps_, images_;
  int width_ = 0, height_ = 0;
  int64_t last_left_ = 0, last_right_ = 0;

  void camera(const Frame & f, const char * side, const Eigen::Isometry3d & base_from_camera)
  {
    const auto & t = base_from_camera.translation();
    const Eigen::Quaterniond q(base_from_camera.linear());
    rig_ << side << ',' << f.width << ',' << f.height << ',' << f.fx << ',' << f.fy
         << ',' << f.cx << ',' << f.cy << ',' << f.baseline_m << ','
         << t.x() << ',' << t.y() << ',' << t.z() << ','
         << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << '\n';
  }

public:
  explicit LandmarkFrames(const std::filesystem::path & root)
  {
    const auto dir = root / ".landmark_frames";
    if (!std::filesystem::create_directory(dir)) {
      throw std::runtime_error("キーフレームの作業先が既にあります: " + dir.string());
    }
    for (auto * file : {&rig_, &stamps_, &images_}) {
      file->exceptions(std::ios::badbit | std::ios::failbit);
    }
    rig_.open(dir / "rig.csv");
    rig_ << "side,width,height,fx,fy,cx,cy,baseline_m,x,y,z,qx,qy,qz,qw\n" << std::setprecision(17);
    stamps_.open(dir / "stamps.csv");
    stamps_ << "left_ns,right_ns\n";
    images_.open(dir / "stereo.mono8", std::ios::binary);
  }

  void append(const Frame & f)
  {
    const auto right = f.stamp_ns + f.stereo_skew_ns;
    if (f.stamp_ns <= last_left_ || right <= last_right_ ||
      !f.left || !f.right || f.width <= 0 || f.height <= 0)
    {
      throw std::runtime_error("保存キーフレームの時刻または画素が不正です");
    }
    if (!last_left_) {
      width_ = f.width;
      height_ = f.height;
      camera(f, "left", f.base_from_left);
      camera(f, "right", f.base_from_right);
    } else if (f.width != width_ || f.height != height_) {
      throw std::runtime_error("保存キーフレームの画像サイズが変わりました");
    }
    stamps_ << f.stamp_ns << ',' << right << '\n';
    const auto bytes = static_cast<std::streamsize>(width_) * height_;
    images_.write(reinterpret_cast<const char *>(f.left), bytes);
    images_.write(reinterpret_cast<const char *>(f.right), bytes);
    last_left_ = f.stamp_ns;
    last_right_ = right;
  }

  void finish()
  {
    rig_.close();
    stamps_.close();
    images_.close();
    if (!last_left_) {throw std::runtime_error("保存キーフレームがありません");}
  }
};
}  // namespace atd_vo
