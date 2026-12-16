#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>

#include <Eigen/Geometry>

namespace atd_vo
{
struct Options
{
  std::string bag;
  bool gyro{false};
  double bias_rad_s{0.};  // base_link の z 軸成分から引く定数
  double max_gap_s{0.03};
};

struct Frame
{
  int64_t stamp_ns;  // 左右の遅い方の header stamp
  int width, height;
  const uint8_t * left;
  const uint8_t * right;
  double fx, fy, cx, cy, baseline_m;
  Eigen::Isometry3d base_from_left, base_from_right;
  // 直前のステレオ対の時刻からの角度差。最初、無効時、未観測区間は欠測。
  std::optional<double> gyro_delta_rad;
  int64_t stereo_skew_ns;  // 右 - 左
};

// 画像は行パディングなしの mono8。バッファを参照できるのは callback の実行中のみ。
void read_bag(const Options & options, const std::function<void(const Frame &)> & callback);
}  // namespace atd_vo
