#pragma once

#include <atd_control/speed_controller.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <numbers>
#include <utility>
#include <vector>

#include "atd_vehicle_interface/manual_board.hpp"

namespace atd_vehicle_interface
{
struct Curve
{
  std::vector<double> x, y;

  double interpolate(double value, const char * field) const
  {
    if (!(x.front() <= value && value <= x.back())) {
      throw std::invalid_argument(std::string(field) + " が校正範囲外です");
    }
    const auto index = std::max<size_t>(1, std::lower_bound(x.begin(), x.end(), value) - x.begin());
    const auto weight = (value - x[index - 1]) / (x[index] - x[index - 1]);
    return y[index - 1] + weight * (y[index] - y[index - 1]);
  }
};

inline double calibration_number(const YAML::Node & node, double lo, double hi, const char * field)
{
  if (!node.IsScalar() || node.Tag() == "!" || node.Tag() == "tag:yaml.org,2002:str") {
    throw std::invalid_argument(std::string(field) + " には数値を指定してください");
  }
  const auto value = node.as<double>();
  if (!(lo <= value && value <= hi)) {
    throw std::invalid_argument(std::string(field) + " が範囲外です");
  }
  return value;
}

inline Curve calibration_curve(const YAML::Node & points, const char * xkey, const char * ykey,
  double min_x, double max_x, double max_y, bool integral_x)
{
  if (!points.IsSequence() || points.size() < 2) {
    throw std::invalid_argument("校正に2点以上の実測点を指定してください");
  }
  Curve result;
  int direction = 0;
  for (const auto & point : points) {
    if (!point.IsMap()) {throw std::invalid_argument("校正の実測点が不正です");}
    const auto x = calibration_number(point[xkey], min_x, max_x, xkey);
    const auto y = calibration_number(point[ykey], 1000., max_y, ykey);
    if (std::floor(y) != y || (integral_x && std::floor(x) != x)) {
      throw std::invalid_argument("PWM パルス幅と S.BUS raw は整数で指定してください");
    }
    if (!result.x.empty()) {
      const int sign = (y > result.y.back()) - (y < result.y.back());
      if (!(x > result.x.back()) || !sign || (direction && sign != direction)) {
        throw std::invalid_argument("校正には昇順の入力と単調に変化する出力が必要です");
      }
      direction = sign;
    }
    result.x.push_back(x);
    result.y.push_back(y);
  }
  return result;
}

inline YAML::Node load_drive_yaml(const std::string & path)
{
  const auto map = YAML::LoadFile(path);
  if (!map.IsMap() || map["schema"].as<std::string>() != "atd.auto_drive.v1") {
    throw std::invalid_argument("実測した atd.auto_drive.v1 の校正ファイルを指定してください");
  }
  return map;
}

inline Curve steering_calibration(const YAML::Node & map)
{
  auto steering = calibration_curve(map["steering"], "angle_deg", "servo_us", -89.99, 89.99, 2000., false);
  if (!(steering.x.front() < 0. && steering.x.back() > 0.) ||
    std::find(steering.x.begin(), steering.x.end(), 0.) == steering.x.end())
  {
    throw std::invalid_argument("操舵には右・直進（0度）・左の実測点が必要です");
  }
  for (auto & value : steering.x) {value *= std::numbers::pi / 180.;}
  return steering;
}

inline std::pair<double, double> brake_calibration(const YAML::Node & map)
{
  const auto level = calibration_number(map["brake_level"], 0., 1., "brake_level");
  if (quantize(level) < 2) {
    throw std::invalid_argument("brake_level が Rev6 のパルス幅分解能を下回っています");
  }
  return {level, calibration_number(map["brake_hold_s"], .1, 2., "brake_hold_s")};
}

struct AutoCalibration
{
  Curve steering, throttle;
  atd_control::SpeedTable table;
  double brake_level, brake_hold_s;

  static AutoCalibration load(const std::string & path, const std::string & feedforward)
  {
    try {
      std::ifstream stream(feedforward);
      if (!stream) {throw std::runtime_error("FF 表を開けません");}
      auto table = atd_control::SpeedTable::from_json(nlohmann::json::parse(stream));
      const auto map = load_drive_yaml(path);
      auto steering = steering_calibration(map);
      auto throttle = calibration_curve(map["forward_throttle"], "ch2_raw", "esc_us", 0., 2047., 1500., true);
      const auto neutral = table.direction > 0 ? 0 : throttle.x.size() - 1;
      if (throttle.y[neutral] != 1500.) {
        throw std::invalid_argument("前進校正の中立 1500 µs と FF 表の CH2 増減方向が一致しません");
      }
      if (std::any_of(table.raw.begin(), table.raw.end(), [&](double raw) {
          return (raw - throttle.x[neutral]) * table.direction <= 0.;
        }))
      {
        throw std::invalid_argument("FF 表にプロポの中立または後退側の CH2 値があります");
      }
      const auto [level, hold] = brake_calibration(map);
      return {std::move(steering), std::move(throttle), std::move(table), level, hold};
    } catch (const std::exception & error) {
      throw std::invalid_argument(std::string("前進用の実車校正を読み込めません。") + error.what());
    }
  }

  template<typename Speed>
  std::pair<double, double> commands(double angle, const Speed & speed, double limit) const
  {
    if (!speed.valid || !speed.has_speeds || speed.calibration_run_id != table.run_id ||
      speed.proposal_sha256 != table.proposal)
    {
      throw std::invalid_argument("速度制御が無効か、起動時に採用した FF 表と異なります");
    }
    if (!(0. <= limit && limit <= atd_control::kMapDriveMaxSpeedMps &&
      0. < speed.target_speed_mps && speed.target_speed_mps <= limit))
    {
      throw std::invalid_argument("前進目標速度が低速上限を超えたか停止目標です");
    }
    const auto ff = table.interpolate(speed.target_speed_mps);
    if (!ff || !(std::abs(*ff - speed.feedforward_raw) <=
      1e-10 * std::max(std::abs(*ff), std::abs(speed.feedforward_raw))) || !std::isfinite(speed.feedforward_raw))
    {
      throw std::invalid_argument("目標速度に対応する校正済み FF 値が一致しません");
    }
    const auto [lo, hi] = std::minmax(table.raw.front(), table.raw.back());
    if (!(lo <= speed.calculated_raw && speed.calculated_raw <= hi)) {
      throw std::invalid_argument("速度制御の CH2 raw が校正範囲外です");
    }
    const auto bounds = table.bounds(limit);
    if (!bounds) {throw std::invalid_argument("低速上限と FF 表の校正速度域が重なりません");}
    const auto raw = std::clamp(speed.calculated_raw, bounds->first, bounds->second);
    const auto servo = steering.interpolate(angle, "等価前輪舵角 [rad]");
    const auto esc = throttle.interpolate(raw, "前進校正の CH2 raw");
    return {(servo - 1500.) / 500., (1500. - esc) / 500.};
  }
};
}  // namespace atd_vehicle_interface
