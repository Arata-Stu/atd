#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <vector>

#include <Eigen/Core>
#include "sample_alignment.hpp"

namespace atd_vo
{
// 入力は static TF で base_link へ回した角速度 [rad/s]。呼び出し元が直列化する。
// 外部バイアスがない場合は、車体を静止させた先頭 1 秒だけを校正に用いる。
class GyroStream
{
public:
  explicit GyroStream(std::optional<double> explicit_bias)
  : explicit_bias_(explicit_bias), bias_(explicit_bias)
  {
    if (bias_ && !std::isfinite(*bias_)) {
      throw std::runtime_error("Gyro Z の指定バイアスが非有限値です");
    }
  }

  void reset()
  {
    rates_.clear();
    bias_ = explicit_bias_;
    failed_ = false;
  }

  std::optional<double> bias() const {return bias_;}
  int64_t latest() const {return rates_.empty() ? 0 : rates_.back().stamp_ns;}

  void push(int64_t ns, const Eigen::Vector3d & body_rate)
  {
    if (failed_) {throw std::runtime_error("Gyro Z の異常後は明示的なリセットが必要です");}
    if (ns <= latest() || !body_rate.allFinite() || body_rate.cwiseAbs().maxCoeff() > 1e4) {
      fail("ジャイロの時刻が不正・重複・逆行しているか、角速度が不正です");
    }
    // [t0, t0+1s) の外の最初の標本は校正に含めない。
    if (!bias_ && !rates_.empty() && ns - rates_.front().stamp_ns >= window_ns) {
      calibrate();
    }
    rates_.push_back({ns, {body_rate.x(), body_rate.y(), body_rate.z() - bias_.value_or(0.)}});
    // 3 秒境界の補間に必要な直前の 1 点だけは残す。
    const auto begin = std::upper_bound(rates_.begin(), rates_.end(), ns - history_ns,
      [](int64_t t, const GyroRate & r) {return t < r.stamp_ns;});
    if (begin != rates_.begin()) {rates_.erase(rates_.begin(), begin - 1);}
  }

  std::optional<double> integrate(int64_t start_ns, int64_t end_ns) const
  {
    if (!bias_ || start_ns < latest() - history_ns) {return std::nullopt;}
    const auto delta = integrate_gyro(rates_, start_ns, end_ns, .03, false);
    if (!delta) {return std::nullopt;}
    return (*delta)[2];
  }

private:
  static constexpr int64_t window_ns = 1'000'000'000;
  static constexpr int64_t history_ns = 3 * window_ns;
  std::optional<double> explicit_bias_, bias_;
  std::vector<GyroRate> rates_;
  bool failed_ = false;

  [[noreturn]] void fail(const char * reason)
  {
    failed_ = true;
    bias_.reset();
    throw std::runtime_error(reason);
  }

  void calibrate()
  {
    // gyro_calibration.py::window_stats と同じ判定。標本標準偏差は軸ごと、
    // ピークはベクトル長、最大間隔は窓末尾までの欠測を含む。
    if (rates_.size() < 100) {fail("冒頭 1 秒のジャイロ標本が 100 件未満です");}
    int64_t previous = rates_.front().stamp_ns;
    int64_t gap = window_ns - (latest() - previous);
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (const auto & sample : rates_) {
      gap = std::max(gap, sample.stamp_ns - previous);
      previous = sample.stamp_ns;
      const Eigen::Map<const Eigen::Vector3d> rate(sample.rad_s.data());
      if (rate.norm() > .050) {fail("静止校正中の角速度のピークが大きすぎます");}
      sum += rate;
    }
    if (gap > 30'000'000) {fail("静止校正中のジャイロ標本間隔が 30 ms を超えました");}
    const Eigen::Vector3d mean = sum / static_cast<double>(rates_.size());
    Eigen::Array3d squares = Eigen::Array3d::Zero();
    for (const auto & sample : rates_) {
      const Eigen::Map<const Eigen::Vector3d> rate(sample.rad_s.data());
      squares += (rate - mean).array().square();
    }
    if (std::sqrt(squares.maxCoeff() / static_cast<double>(rates_.size() - 1)) > .010) {
      fail("静止校正中の角速度のばらつきが大きすぎます");
    }
    bias_ = mean.z();
    // 校正中も画像をバッファしているため、先頭の標本から同じ補正を行う。
    for (auto & sample : rates_) {sample.rad_s[2] -= *bias_;}
  }
};
}  // namespace atd_vo
