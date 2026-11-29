#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace atd_planning
{
inline constexpr double kMaxAgeS = .5;
inline constexpr double kDefaultHorizonM = 2.;

struct Point {double x{}, y{};};
struct Segment {double x{}, y{}, ux{}, uy{}, length{}, start{};};

inline double wrapped(double number, double length)
{
  const auto value = std::fmod(number, length);
  return value < 0. ? value + length : value;
}

class Reference
{
public:
  Reference(const std::vector<Point> & points, std::vector<double> speeds, bool closed)
  : speeds_(std::move(speeds)), closed_(closed)
  {
    if (points.size() < (closed ? 3U : 2U) || speeds_.size() != points.size()) {
      throw std::invalid_argument("保存ラインの点列または速度が不足しています");
    }
    for (size_t i = 0; i < points.size() - (closed ? 0U : 1U); ++i) {
      const auto [x, y] = points[i];
      const auto & next = points[(i + 1) % points.size()];
      const auto dx = next.x - x, dy = next.y - y;
      const auto size = std::hypot(dx, dy);
      if (!std::isfinite(size) || size < 1e-8) {
        throw std::invalid_argument("保存ラインに重複点または不正な線分があります");
      }
      stations_.push_back(length_);
      segments_.push_back({x, y, dx / size, dy / size, size, length_});
      length_ += size;
    }
    if (!std::isfinite(length_)) {throw std::invalid_argument("ライン全長が有限値ではありません");}
    if (!closed) {stations_.push_back(length_);}
  }

  double normalized(double progress) const
  {
    return closed_ ? wrapped(progress, length_) : std::clamp(progress, 0., length_);
  }

  double delta(double progress, double previous) const
  {
    const auto offset = progress - previous;
    return closed_ ? wrapped(offset + length_ * .5, length_) - length_ * .5 : offset;
  }

  std::pair<size_t, size_t> nearby(double progress, double radius) const
  {
    const auto count = segments_.size();
    if (closed_ && 2 * radius >= length_) {return {0, count};}
    const auto first = index(normalized(progress - radius));
    const auto last = index(normalized(progress + radius));
    if (closed_ && std::floor((progress - radius) / length_) != std::floor((progress + radius) / length_)) {
      return {first, std::min(first + count, count + last + 1)};
    }
    return {first, last + 1};
  }

  std::pair<Point, double> sample(double progress) const
  {
    const auto distance = normalized(progress);
    const auto i = index(distance);
    const auto & edge = segments_[i];
    const auto ds = std::clamp(distance - edge.start, 0., edge.length);
    const auto ratio = ds / edge.length;
    const auto speed = std::hypot(std::sqrt(1. - ratio) * speeds_[i],
        std::sqrt(ratio) * speeds_[(i + 1) % speeds_.size()]);
    return {{edge.x + ds * edge.ux, edge.y + ds * edge.uy}, speed};
  }

  std::vector<std::pair<Point, double>> preview(double progress, double horizon) const
  {
    const auto start = normalized(progress);
    const auto end = std::min(start + horizon, closed_ ? start + length_ : length_);
    std::vector<std::pair<Point, double>> result{sample(start)};
    for (size_t i = index(start) + 1; ; ++i) {
      const auto lap = i / stations_.size(), j = i % stations_.size();
      if (lap && !closed_) {break;}
      if (stations_[j] + length_ * static_cast<double>(lap) >= end - 1e-9) {break;}
      result.push_back({{segments_[j].x, segments_[j].y}, speeds_[j]});
    }
    if (end > start + 1e-9) {result.push_back(sample(end));}
    return result;
  }

  const std::vector<Segment> & segments() const {return segments_;}
  const std::vector<double> & stations() const {return stations_;}
  double minimum_speed() const {return *std::min_element(speeds_.begin(), speeds_.end());}

private:
  size_t index(double station) const
  {
    const auto after = static_cast<size_t>(std::upper_bound(stations_.begin(), stations_.end(), station) - stations_.begin());
    return std::min(segments_.size() - 1, after ? after - 1 : 0);
  }
  std::vector<Segment> segments_;
  std::vector<double> stations_;
  std::vector<double> speeds_;
  bool closed_{};
  double length_{};
};

struct Projection
{
  std::string reason;
  double station{}, lateral{}, target_speed{};
  std::vector<std::pair<Point, double>> trajectory;
};

class Planner
{
public:
  Planner(Reference reference, double horizon, double max_offset)
  : reference_(std::move(reference)), horizon_(horizon), max_offset_(max_offset)
  {
    if (!(std::isfinite(horizon) && std::isfinite(max_offset) && horizon > 0. && max_offset > 0.)) {
      throw std::invalid_argument("前方距離と投影距離の上限は正の有限値 [m] が必要です");
    }
  }

  void reset()
  {
    previous_.reset();
    source_ = {};
    stamp_ = last_seen_ = 0;
    last_speed_ = 0.;
  }

  Projection update(int64_t stamp, double x, double y, double yaw, double speed,
    const std::string & session, uint32_t epoch)
  {
    const auto invalid = [](const char * reason) {Projection result; result.reason = reason; return result;};
    if (stamp <= 0 || session.empty() || !(std::isfinite(x) && std::isfinite(y) &&
      std::isfinite(yaw) && std::isfinite(speed)))
    {
      reset();
      return invalid("自己位置の時刻・姿勢・速度・追跡世代が不正です");
    }
    auto source = std::pair(session, epoch);
    if (source != source_) {reset();}
    source_ = std::move(source);
    if (stamp < last_seen_) {return invalid("自己位置の観測時刻が逆行しました");}
    if (last_seen_ && stamp - last_seen_ > kMaxAgeS * 1e9) {
      previous_.reset();
      stamp_ = 0;
    }
    last_seen_ = stamp;
    const auto dt = stamp_ ? std::min(kMaxAgeS, (stamp - stamp_) * 1e-9) : 0.;
    const auto predicted = .5 * (last_speed_ + speed) * dt;
    const auto radius = .25 + dt * (1. + std::max(std::abs(speed), std::abs(last_speed_)));
    const auto & segments = reference_.segments();
    const auto [first, end] = previous_ ? reference_.nearby(*previous_, radius) : std::pair<size_t, size_t>(0, segments.size());
    const auto hx = std::cos(yaw), hy = std::sin(yaw);
    std::vector<std::tuple<double, double, double>> candidates;
    for (size_t i = first; i < end; ++i) {
      const auto & edge = segments[i % segments.size()];
      const auto dot = hx * edge.ux + hy * edge.uy;
      if (dot < .25) {continue;}
      const auto dx = x - edge.x, dy = y - edge.y;
      const auto along = std::clamp(dx * edge.ux + dy * edge.uy, 0., edge.length);
      const auto distance = std::hypot(dx - along * edge.ux, dy - along * edge.uy);
      if (distance > max_offset_) {continue;}
      const auto station = reference_.normalized(edge.start + along);
      const auto ds = previous_ ? reference_.delta(station, *previous_) : 0.;
      if (previous_ && std::abs(ds) > radius) {continue;}
      const auto score = distance + .15 * (1. - dot) + (previous_ ? .15 * std::abs(predicted - ds) : 0.);
      candidates.emplace_back(score, station, edge.ux * dy - edge.uy * dx);
    }
    if (candidates.empty()) {return invalid("車両の位置・向き・前回の進捗と整合するライン区間がありません");}
    const auto [best, station, lateral] = *std::min_element(candidates.begin(), candidates.end(),
        [](const auto & a, const auto & b) {return std::get<0>(a) < std::get<0>(b);});
    for (const auto & candidate : candidates) {
      if (std::get<0>(candidate) < best + .035 && std::abs(reference_.delta(std::get<1>(candidate), station)) > .35) {
        return invalid("近接する異なるライン区間を識別できません");
      }
    }
    previous_ = station;
    stamp_ = stamp;
    last_speed_ = speed;
    return {"", station, lateral, reference_.sample(station).second, reference_.preview(station, horizon_)};
  }

private:
  Reference reference_;
  double horizon_{}, max_offset_{};
  std::optional<double> previous_;
  std::pair<std::string, uint32_t> source_;
  int64_t stamp_{}, last_seen_{};
  double last_speed_{};
};
}  // namespace atd_planning
