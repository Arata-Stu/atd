#ifndef ATD_BRINGUP_LAP_TRACKING_HPP_
#define ATD_BRINGUP_LAP_TRACKING_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

#include "nlohmann/json.hpp"

namespace atd_bringup::lap
{
using Json = nlohmann::json;
using Stamp = std::int64_t;
using Point = std::array<double, 3>;
inline constexpr Stamp second = 1'000'000'000;

inline double distance(const Point & a, const Point & b)
{
  return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

inline Json map_databases(const std::filesystem::path & folder)
{
  auto files = Json::object();
  for (const auto & entry : std::filesystem::directory_iterator(folder)) {
    const auto path = entry.path();
    if (path.extension() != ".mdb" || path.filename() == "lock.mdb") {
      continue;
    }
    if (entry.is_symlink() || !entry.is_regular_file() || entry.file_size() == 0) {
      throw std::invalid_argument("cuVSLAM 地図のデータベースが不完全です: " + path.filename().string());
    }
    files[path.filename().string()] = entry.file_size();
  }
  if (files.empty()) {
    throw std::invalid_argument("cuVSLAM の保存先に非空の地図データベース (*.mdb) がありません");
  }
  return files;
}

class Tracking
{
public:
  void add_odometry(Stamp stamp, Point position)
  {
    if (!std::all_of(position.begin(), position.end(), [](double value) {return std::isfinite(value);})) {
      throw std::invalid_argument("VO の位置に非有限値があります");
    }
    if (append_time(odometry_times_, stamp)) {
      positions_.push_back(position);
    }
  }

  void add_status(Stamp stamp, int state)
  {
    if (append_time(status_times_, stamp)) {
      states_.push_back(state);
    }
  }

  bool ready(Stamp now) const
  {
    return now > 0 && !states_.empty() && states_.back() == 1 && !odometry_times_.empty() &&
           std::abs(now - odometry_times_.back()) <= second &&
           std::abs(now - status_times_.back()) <= second;
  }

  Stamp latest_status() const {return status_times_.back();}

  bool reached(Stamp stamp) const
  {
    return !odometry_times_.empty() && !status_times_.empty() &&
           std::min(odometry_times_.back(), status_times_.back()) >= stamp;
  }

  Json assess(Stamp start, Stamp finish) const
  {
    if (start <= 0 || finish <= start) {
      throw std::invalid_argument("周回の発着時刻が不正です");
    }
    Json result = {
      {"start_sim_ns", start}, {"finish_sim_ns", finish}, {"coverage", "continuous"},
      {"gap_threshold_sim_s", 1.}, {"first_loss_lap_s", nullptr}, {"first_gap_lap_s", nullptr}};
    assess_interval(result, "status", status_times_, start, finish, true);
    assess_interval(result, "odometry", odometry_times_, start, finish, false);
    const auto & loss = result.at("first_loss_lap_s");
    const auto & gap = result.at("first_gap_lap_s");
    result["first_interruption_lap_s"] = loss.is_null() ? gap : (gap.is_null() ? loss : std::min(loss, gap));
    if (!result["first_interruption_lap_s"].is_null()) {
      result["coverage"] = "interrupted";
    }
    return result;
  }

private:
  static bool append_time(std::vector<Stamp> & times, Stamp stamp)
  {
    if (!times.empty() && stamp < times.back()) {
      throw std::invalid_argument("cuVSLAM の時刻が逆行しました");
    }
    if (stamp <= 0 || (!times.empty() && stamp == times.back())) {
      return false;
    }
    times.push_back(stamp);
    return true;
  }

  void assess_interval(
    Json & result, const std::string & name, const std::vector<Stamp> & times,
    Stamp start, Stamp finish, bool check_status) const
  {
    const auto before = std::upper_bound(times.begin(), times.end(), start);
    const auto after = std::lower_bound(times.begin(), times.end(), finish);
    if (before == times.begin() || after == times.end()) {
      throw std::invalid_argument(name + " の時刻が周回の両端を含んでいません");
    }
    const auto first = static_cast<std::size_t>(before - times.begin() - 1);
    const auto last = static_cast<std::size_t>(after - times.begin());
    for (auto edge : {start, finish}) {
      const auto left = std::upper_bound(times.begin(), times.end(), edge) - times.begin() - 1;
      const auto right = std::lower_bound(times.begin(), times.end(), edge) - times.begin();
      if (std::max(edge - times[left], times[right] - edge) > second) {
        throw std::invalid_argument("周回の発着時刻付近に " + name + " が届いていません");
      }
      if (check_status && (states_[left] != 1 || states_[right] != 1)) {
        throw std::invalid_argument("cuVSLAM が周回の発着時に追跡を確認できませんでした");
      }
    }
    Stamp max_gap = 0;
    bool saw_gap = false;
    double travel = 0., farthest = 0.;
    int losses = 0;
    for (std::size_t i = first; i <= last; ++i) {
      if (i > first) {
        const auto gap = times[i] - times[i - 1];
        max_gap = std::max(max_gap, gap);
        if (!saw_gap && gap > second) {
          const double lap_s = std::max<Stamp>(0, times[i - 1] - start) / double(second);
          if (result["first_gap_lap_s"].is_null() ||
            lap_s < result["first_gap_lap_s"].get<double>())
          {
            result["first_gap_lap_s"] = lap_s;
          }
          saw_gap = true;
        }
      }
      if (check_status) {
        if (states_[i] != 1 && losses++ == 0) {
          result["first_loss_lap_s"] = (times[i] - start) / double(second);
        }
      } else {
        farthest = std::max(farthest, distance(positions_[first], positions_[i]));
        if (i > first) {
          travel += distance(positions_[i - 1], positions_[i]);
        }
      }
    }
    result[name + "_samples"] = last - first + 1;
    result[name + "_max_gap_sim_s"] = max_gap / double(second);
    if (check_status) {
      result["loss_samples"] = losses;
    } else {
      if (farthest < .01) {
        throw std::invalid_argument("周回中に VO による移動を確認できませんでした");
      }
      result["vo_distance_m"] = travel;
      result["vo_endpoint_separation_m"] = distance(positions_[first], positions_[last]);
    }
  }

  std::vector<Stamp> status_times_, odometry_times_;
  std::vector<int> states_;
  std::vector<Point> positions_;
};
}  // namespace atd_bringup::lap
#endif
