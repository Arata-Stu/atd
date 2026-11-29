#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string_view>

namespace atd_control
{
inline constexpr double kMaxAgeS = .5;
inline constexpr double kEpsilonM = 1e-8;

struct Lookahead
{
  double minimum{.35}, time{.4}, maximum{1.5};

  void validate() const
  {
    if (!(std::isfinite(minimum) && std::isfinite(time) && std::isfinite(maximum) &&
      0. < minimum && minimum <= maximum && time >= 0.))
    {
      throw std::invalid_argument("先読み距離は 0 < 最小 ≤ 最大 [m]、先読み時間は 0 以上 [s] の有限値を指定してください");
    }
  }
};

inline bool known_line(std::string_view line)
{
  return line == "raceline" || line == "centerline" || line == "custom";
}

inline double yaw_from_quaternion(double x, double y, double z, double w)
{
  if (!(std::isfinite(x) && std::isfinite(y) && std::isfinite(z) && std::isfinite(w))) {
    throw std::invalid_argument("車体姿勢に非有限値があります");
  }
  const auto norm = std::hypot(std::hypot(x, y), std::hypot(z, w));
  if (std::abs(norm - 1.) > .01) {
    throw std::invalid_argument("車体姿勢のクォータニオンが正規化されていません");
  }
  x /= norm;
  y /= norm;
  z /= norm;
  w /= norm;
  return std::atan2(2. * (w * z + x * y), 1. - 2. * (y * y + z * z));
}

struct Pursuit
{
  std::string_view reason;
  double target_x{}, target_y{}, requested{}, actual{}, curvature{};
  std::optional<double> steering;
  bool preview_limited{};
};

using XY = std::array<double, 2>;

inline std::optional<XY> forward_intersection(const XY & start, const XY & end, double radius)
{
  const auto dx = end[0] - start[0], dy = end[1] - start[1];
  const auto length = std::hypot(dx, dy);
  if (!std::isfinite(length) || length <= kEpsilonM) {return std::nullopt;}
  const auto ux = dx / length, uy = dy / length;
  const auto along = -(start[0] * ux + start[1] * uy);
  const auto perpendicular = std::abs(start[0] * uy - start[1] * ux);
  if (perpendicular > radius) {return std::nullopt;}
  const auto ratio = perpendicular / radius;
  const auto half_chord = radius * std::sqrt(std::max(0., 1. - ratio * ratio));
  for (const auto distance : {along - half_chord, along + half_chord}) {
    if (-kEpsilonM <= distance && distance <= length + kEpsilonM) {
      const auto d = std::clamp(distance, 0., length);
      XY point{start[0] + ux * d, start[1] + uy * d};
      if (point[0] > kEpsilonM) {return point;}
    }
  }
  return std::nullopt;
}

template<typename Trajectory>
Pursuit pure_pursuit(const Trajectory & trajectory, double x, double y, double yaw, double speed,
  std::optional<double> wheelbase, const Lookahead & config, bool low_speed_drive)
{
  auto invalid = [](std::string_view reason) {Pursuit result; result.reason = reason; return result;};
  if (!(std::isfinite(x) && std::isfinite(y) && std::isfinite(yaw) && std::isfinite(speed))) {
    return invalid("後輪軸の姿勢または推定速度が不正です");
  }
  if (low_speed_drive && std::abs(speed) <= .05) {speed = 0.;}
  if (speed < 0.) {return invalid("後退中です。前進用の追従計算を休止しています");}
  if (wheelbase && (!std::isfinite(*wheelbase) || *wheelbase <= 0.)) {
    return invalid("ホイールベースには正の有限値 [m] が必要です");
  }
  if (trajectory.size() < 2) {return invalid("目標を選べる前方の軌道区間がありません");}
  const auto radius = std::min(config.maximum, config.minimum + std::abs(speed) * config.time);
  const auto cos_yaw = std::cos(yaw), sin_yaw = std::sin(yaw);
  const auto body_point = [&](const auto & p) -> XY {
    const auto dx = p.x - x, dy = p.y - y;
    return {cos_yaw * dx + sin_yaw * dy, -sin_yaw * dx + cos_yaw * dy};
  };
  const auto last = body_point(trajectory.back());
  std::optional<XY> target;
  XY previous{};
  bool outside{}, nontrivial{};
  for (size_t index = 0; index < trajectory.size(); ++index) {
    const auto & point = trajectory[index];
    if (!(std::isfinite(point.x) && std::isfinite(point.y))) {
      return invalid("前方軌道の座標が不正です");
    }
    const auto current = body_point(point);
    if (!(std::isfinite(current[0]) && std::isfinite(current[1]))) {
      return invalid("車体座標への変換結果が不正です");
    }
    if (index && !target) {target = forward_intersection(previous, current, radius);}
    outside = outside || std::hypot(current[0], current[1]) > radius;
    nontrivial = nontrivial || std::hypot(current[0] - last[0], current[1] - last[1]) > kEpsilonM;
    previous = current;
  }
  const bool limited = !target;
  if (limited) {
    if (last[0] <= kEpsilonM || outside || !nontrivial) {
      return invalid("先読み円と交わる前方軌道、または円内の前方終端がありません");
    }
    target = last;
  }
  const auto [tx, ty] = *target;
  const auto actual = std::hypot(tx, ty);
  const auto curvature = 2. * (ty / actual) / actual;
  return {"", x + cos_yaw * tx - sin_yaw * ty, y + sin_yaw * tx + cos_yaw * ty,
    radius, actual, curvature, wheelbase ? std::optional<double>(std::atan(*wheelbase * curvature)) :
    std::nullopt, limited};
}
}  // namespace atd_control
