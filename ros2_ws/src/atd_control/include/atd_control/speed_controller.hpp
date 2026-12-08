#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <regex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "nlohmann/json.hpp"

namespace atd_control
{
inline constexpr double kMapDriveDefaultSpeedMps = 1.5;
inline constexpr double kMapDriveMaxSpeedMps = 10.0;

struct SpeedTable
{
  std::string run_id, proposal;
  std::vector<double> speeds, raw;
  int direction{};

  static SpeedTable from_json(const nlohmann::json & doc)
  {
    if (!doc.is_object() || doc.value("schema", "") != std::string("atd.throttle_feedforward.v1") ||
      doc.value("usable", false) != true || doc.value("input_unit", "") != std::string("m/s") ||
      doc.value("output_unit", "") != std::string("sbus_raw_ch2") ||
      doc.value("interpolation", "") != std::string("linear") || doc.value("extrapolation", "") != std::string("none"))
    {
      throw std::invalid_argument("速度 FF 表には使用可能な CH2 raw の前進校正結果が必要です");
    }
    SpeedTable out;
    out.run_id = doc.at("run_id").get<std::string>();
    out.proposal = doc.at("proposal_sha256").get<std::string>();
    if (out.run_id.find_first_not_of(" \t\r\n") == std::string::npos ||
      !std::regex_match(out.proposal, std::regex("[0-9a-f]{64}")))
    {
      throw std::invalid_argument("速度 FF 表の校正 run ID または SHA256 が不正です");
    }
    const auto direction = doc.at("direction").get<std::string>();
    if (direction == "increasing") {out.direction = 1;}
    else if (direction == "decreasing") {out.direction = -1;}
    else {throw std::invalid_argument("CH2 の増減方向が不明です");}
    const auto & points = doc.at("points");
    if (!points.is_array() || points.size() < 2) {
      throw std::invalid_argument("速度 FF 表には2点以上の観測が必要です");
    }
    for (const auto & point : points) {
      const auto speed = point.at("speed_mps").get<double>();
      const auto & raw = point.at("throttle_raw");
      if (!point.at("speed_mps").is_number() || !(std::isfinite(speed) && speed > 0.) || !raw.is_number_integer() || raw < 0 || raw > 2047 ||
        (!out.speeds.empty() && speed <= out.speeds.back()) ||
        (!out.raw.empty() && (raw.get<double>() - out.raw.back()) * out.direction <= 0.))
      {
        throw std::invalid_argument("速度 FF 表の校正点が不正です");
      }
      out.speeds.push_back(speed);
      out.raw.push_back(raw.get<double>());
    }
    if (doc.at("speed_min_mps") != out.speeds.front() || doc.at("speed_max_mps") != out.speeds.back()) {
      throw std::invalid_argument("速度 FF 表の有効速度域が端点と一致しません");
    }
    return out;
  }

  std::optional<double> interpolate(double target) const
  {
    if (!(std::isfinite(target) && speeds.front() <= target && target <= speeds.back())) {
      return std::nullopt;
    }
    const auto it = std::upper_bound(speeds.begin(), speeds.end(), target);
    const auto i = std::min(static_cast<std::size_t>(it - speeds.begin() - 1), raw.size() - 2);
    const auto ratio = (target - speeds[i]) / (speeds[i + 1] - speeds[i]);
    return raw[i] + (raw[i + 1] - raw[i]) * ratio;
  }

  std::optional<std::pair<double, double>> bounds(double limit) const
  {
    const auto top = interpolate(limit > 0. ? std::min(limit, speeds.back()) : speeds.back());
    if (!top) {return std::nullopt;}
    const auto [minimum, maximum] = std::minmax(raw.front(), *top);
    return std::make_pair(minimum, maximum);
  }

  bool operator==(const SpeedTable & other) const
  {
    return run_id == other.run_id && proposal == other.proposal &&
           speeds == other.speeds && raw == other.raw && direction == other.direction;
  }

};

struct SpeedPID
{
  std::array<double, 3> gains{40., 8., 1.};
  double limit{};
  struct Result {double feedforward, p, i, d, output; bool saturated, forward_output_limited;};
  struct Sample {std::int64_t stamp; double target, measured, integral;};
  std::optional<Sample> previous;

  void validate() const
  {
    if (!(0. <= limit && limit <= kMapDriveMaxSpeedMps) ||
      !std::all_of(gains.begin(), gains.end(), [](double x) {return std::isfinite(x) && x >= 0.;}))
    {
      throw std::invalid_argument("前進速度上限または PID ゲインが不正です");
    }
  }

  double limit_target(double target) const
  {
    return limit > 0. && std::isfinite(target) ? std::min(limit, target) : target;
  }

  Result update(const SpeedTable & table, std::int64_t stamp, double target, double measured)
  {
    if (stamp <= 0 || !std::isfinite(target) || target < 0. || !std::isfinite(measured)) {
      throw std::invalid_argument("速度観測または元時刻が不正です");
    }
    measured = limit > 0. && std::abs(measured) <= .05 ? 0. : measured;
    if (measured < 0.) {
      throw std::invalid_argument("後退中は前進の速度校正表を適用できません");
    }
    const auto ff = table.interpolate(target);
    const auto bounds = table.bounds(limit);
    if (!ff || !bounds) {throw std::invalid_argument("目標速度が前進 FF 表の校正速度域外です");}
    const auto [lo, hi] = *bounds;
    const double error = target - measured;
    const double p = table.direction * gains[0] * error;
    double i = 0., d = 0., step = 0.;
    if (previous && stamp - previous->stamp <= 500'000'000) {
      const double dt = (stamp - previous->stamp) * 1e-9;
      if (dt <= 0.) {throw std::invalid_argument("速度観測の元時刻が逆行または重複しています");}
      d = -table.direction * gains[2] * (measured - previous->measured) / dt;
      i = previous->integral;
      const auto previous_error = previous->target - previous->measured;
      step = table.direction * gains[1] * .5 * (error + previous_error) * dt;
    }
    const auto base = *ff + p + d + i;
    const auto unconstrained = base + step;
    if (!std::isfinite(unconstrained)) {
      throw std::invalid_argument("速度 PID の計算が有限範囲を超えました");
    }
    i += step >= 0. ? std::min(step, std::max(0., hi - base)) : std::max(step, std::min(0., lo - base));
    previous = Sample{stamp, target, measured, i};
    return {*ff, p, i, d, std::clamp(*ff + p + i + d, lo, hi),
      unconstrained < lo || unconstrained > hi, table.direction > 0 ? unconstrained > hi : unconstrained < lo};
  }
};
}  // namespace atd_control
