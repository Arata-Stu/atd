#pragma once

#include "atd_vehicle_interface/auto_board.hpp"
#include "atd_control/speed_controller.hpp"

#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <tuple>

namespace atd_vehicle_interface
{
inline constexpr int64_t kMaxAgeNs = 250000000;
inline constexpr double kStandstill = .05;
inline constexpr size_t kMaxPending = 32;
enum Kind {localization, steering, speed};

inline bool drive_line(std::string_view line)
{
  return line == "raceline" || line == "centerline" || line == "custom";
}

inline bool fresh(int64_t now, int64_t stamp, int64_t ttl)
{
  return stamp > 0 && now >= stamp && now - stamp < ttl;
}

using Identity = std::tuple<std::string, std::string, std::string, uint32_t>;
struct SpeedLimit
{
  double planned, cap;
  bool forward_output_limited;
  bool operator==(const SpeedLimit &) const = default;
};

struct Input
{
  int64_t stamp{};
  bool stamp_valid{};
  std::string frame, map, map_sha, hdmap_sha, session, line, reason, state, controller;
  uint32_t epoch{};
  bool valid{}, has_steering{}, has_speeds{}, normalized{};
  double validity{}, estimated{}, angle{}, target{}, ff{}, output{};
  std::string run, proposal;
  std::optional<SpeedLimit> limit;

  Identity identity() const {return {map_sha, hdmap_sha, session, epoch};}

  bool matches(std::string_view selected) const
  {
    const auto hash = [](const std::string & value) {
        return value.size() == 64 && std::all_of(value.begin(), value.end(),
          [](char c) {return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');});
      };
    return frame == "map" && map == selected && !session.empty() && hash(map_sha) && hash(hdmap_sha);
  }
};

struct SpeedPair
{
  int64_t stamp, ttl;
  double estimated, target;
  std::string session;
  uint32_t epoch;
  std::optional<SpeedLimit> limit;
};

class DriveSpeeds
{
public:
  void clear(int64_t stamp)
  {
    floor_ = std::max(floor_, stamp);
    loc_.clear();
    speed_.clear();
  }

  void receive(Kind kind, const Input & msg, std::string_view map, std::string_view line,
    int64_t wall, int64_t steady)
  {
    if (kind == steering) {return;}
    const auto stamp = msg.stamp;
    if (!msg.stamp_valid || !fresh(wall, stamp, kMaxAgeNs) || !msg.matches(map)) {clear(wall); return;}
    auto identity = msg.identity();
    if (identity != identity_) {
      if (identity_) {clear(stamp - 1);}
      identity_ = std::move(identity);
    }
    if (stamp <= floor_) {return;}
    int64_t ttl = kMaxAgeNs;
    if (kind == localization) {
      if (msg.state != "tracking" || !std::isfinite(msg.estimated)) {clear(stamp); return;}
    } else {
      if (msg.line != line || !msg.has_speeds || !(std::isfinite(msg.target) && msg.target >= 0.) ||
        !std::isfinite(msg.estimated) || !(std::isfinite(msg.validity) && msg.validity > 0.))
      {
        clear(stamp);
        return;
      }
      ttl = std::min(kMaxAgeNs, static_cast<int64_t>(std::llround(std::min(1., msg.validity) * 1e9)));
    }
    auto & rows = kind == localization ? loc_ : speed_;
    if (!rows.empty() && stamp <= rows.rbegin()->first) {
      const auto & [last_stamp, last] = *rows.rbegin();
      if (stamp != last_stamp || last.estimated != msg.estimated || last.target != msg.target ||
        last.ttl != ttl || last.limit != msg.limit) {
        clear(last_stamp);
      }
      return;
    }
    if (rows.size() >= kMaxPending) {rows.erase(rows.begin());}
    rows.emplace(stamp, Row{msg.estimated, msg.target, ttl, steady + ttl - (wall - stamp), msg.limit});
  }

  std::optional<SpeedPair> latest(int64_t wall, int64_t steady) const
  {
    for (auto it = loc_.rbegin(); it != loc_.rend(); ++it) {
      const auto &[stamp, loc] = *it;
      const auto match = speed_.find(stamp);
      if (match == speed_.end()) {continue;}
      const auto & speed_data = match->second;
      const auto ttl = std::min(loc.ttl, speed_data.ttl);
      if (loc.estimated != speed_data.estimated || !fresh(wall, stamp, ttl) ||
        steady >= std::min(loc.expires, speed_data.expires))
      {
        return std::nullopt;
      }
      return SpeedPair{stamp, ttl, loc.estimated, speed_data.target, std::get<2>(*identity_),
        std::get<3>(*identity_), speed_data.limit};
    }
    return std::nullopt;
  }

private:
  struct Row {double estimated, target; int64_t ttl, expires; std::optional<SpeedLimit> limit;};
  int64_t floor_{};
  std::optional<Identity> identity_;
  std::map<int64_t, Row> loc_, speed_;
};

struct Stop {int64_t stamp; std::string reason; std::optional<double> overspeed;};

template<typename Calibration>
class AutoGate
{
public:
  AutoGate(std::string map, std::string line_name, double ceiling, const Calibration & calibration)
  : map_id(std::move(map)), line(std::move(line_name)), max_speed(ceiling),
    speed_ceiling(ceiling), calibration_(&calibration)
  {
    if (map_id.empty() || !drive_line(line)) {throw std::invalid_argument("地図 ID と保存済み走行ラインを選択してください");}
    if (!(0. < ceiling && ceiling <= atd_control::kMapDriveMaxSpeedMps)) {
      throw std::invalid_argument("地図走行の速度上限は 0 より大きく 10.0 m/s 以下で指定してください");
    }
  }

  void retune(const std::string & selected, double limit, int64_t stamp)
  {
    if (!drive_line(selected) || !(0. < limit && limit <= speed_ceiling)) {
      throw std::invalid_argument("走行ラインまたは実車の速度上限が範囲外です");
    }
    line = selected;
    max_speed = limit;
    settings_stamp_ = stamp;
    for (auto & rows : samples_) {rows.clear();}
    speeds.clear(stamp);
    switching_ = active;
  }

  void invalidate(std::string reason, std::optional<double> overspeed = std::nullopt)
  {
    for (auto & rows : samples_) {rows.clear();}
    if (host_since && fault.empty()) {
      fault = std::move(reason);
      fault_overspeed_ = overspeed;
    }
  }

  bool receive(Kind kind, Input msg, int64_t wall, int64_t steady)
  {
    const auto ns = msg.stamp;
    const auto is_loc = kind == localization;
    speeds.receive(kind, msg, map_id, line, wall, steady);
    if (0 < ns && ns <= settings_stamp_ && (!is_loc || msg.state == "tracking")) {return false;}
    int64_t ttl = kMaxAgeNs;
    if (!is_loc) {
      if (!msg.valid || !std::isfinite(msg.validity) || msg.validity <= 0.) {
        invalidate(msg.reason.empty() ? "制御指令が無効です" : msg.reason);
        return false;
      }
      ttl = std::min(ttl, static_cast<int64_t>(std::min(1., msg.validity) * 1e9));
    }
    if (!msg.matches(map_id) || (!is_loc && msg.line != line)) {
      invalidate("走行指令の地図・ライン・座標系または追跡セッションが不一致です");
      return false;
    }
    if (!msg.stamp_valid || !fresh(wall, ns, ttl)) {
      invalidate("元観測の時刻が有効期間外です");
      return false;
    }
    auto identity = msg.identity();
    if (identity != identity_) {
      if (identity_) {
        const auto & previous = *identity_;
        const bool loss = is_loc && msg.state != "tracking" &&
          std::get<0>(identity) == std::get<0>(previous) && std::get<1>(identity) == std::get<1>(previous) &&
          std::get<2>(identity) == std::get<2>(previous) && std::get<3>(identity) > std::get<3>(previous);
        if (!loss) {invalidate("地図または追跡セッションが変わりました");}
      }
      identity_ = std::move(identity);
    }
    if (is_loc) {
      if (msg.state != "tracking" || !std::isfinite(msg.estimated)) {
        invalidate(msg.reason.empty() ? "自己位置の追跡を失いました" : msg.reason);
        return false;
      }
    } else if (kind == steering) {
      if (msg.controller != "pure_pursuit" || !msg.has_steering || !std::isfinite(msg.angle)) {
        invalidate("実測ホイールベースによる Pure Pursuit 舵角を確認できません");
        return false;
      }
    } else {
      if (!msg.has_speeds || !(0. < msg.target && msg.target <= max_speed)) {
        invalidate("目標速度が低速前進の許可範囲外です");
        return false;
      }
      if (std::isfinite(msg.estimated) && msg.estimated > speed_ceiling) {
        invalidate("推定速度が起動時の速度上限を超えました", msg.estimated);
        return false;
      }
      const double maximum = msg.normalized ? 1. : 2047.;
      if (!(-kStandstill <= msg.estimated && std::isfinite(msg.estimated) &&
        0. <= msg.ff && msg.ff <= maximum && 0. <= msg.output && msg.output <= maximum))
      {
        invalidate("速度制御が報告した推定速度または前進指令が範囲外です");
        return false;
      }
    }

    auto & rows = samples_[kind];
    if (!rows.empty() && ns <= rows.rbegin()->first) {
      const auto &[stamp, previous] = *rows.rbegin();
      const auto & p = previous.input;
      bool same = p.estimated == msg.estimated;
      if (kind == steering) {same = p.angle == msg.angle && previous.ttl == ttl;}
      if (kind == speed) {
        same = same && p.target == msg.target && p.normalized == msg.normalized && p.ff == msg.ff && p.output == msg.output &&
          p.run == msg.run && p.proposal == msg.proposal && previous.ttl == ttl;
      }
      if (stamp != ns || !same) {invalidate("元観測が逆行、または同時刻の指令内容が変化しました");}
      return false;
    }
    if (is_loc) {
      velocity_ = Velocity{ns, steady, msg.estimated};
      if (msg.estimated > speed_ceiling) {
        invalidate("推定速度が起動時の速度上限を超えました", msg.estimated);
        return false;
      }
      if (msg.estimated < -kStandstill) {
        invalidate("推定速度が低速前進の許可範囲外です");
        return false;
      }
    }
    if (rows.size() >= kMaxPending) {rows.erase(rows.begin());}
    rows.emplace(ns, Observation{std::move(msg), ttl, steady + ttl - (wall - ns)});
    return std::all_of(samples_.begin(), samples_.end(), [&](const auto & stream) {return stream.contains(ns);});
  }

  template<typename Board>
  std::string trip(Board & board, std::string reason, int64_t wall, int64_t steady,
    std::optional<double> overspeed = std::nullopt)
  {
    if (requested || rc_seen) {last_stop = Stop{wall, reason, overspeed};}
    if (requested) {
      if (active && velocity_ && velocity_->value > kStandstill &&
        fresh(wall, velocity_->stamp, kMaxAgeNs + 100000000) &&
        fresh(steady, velocity_->receipt, kMaxAgeNs + 100000000))
      {
        board.stop_forward();
      } else {
        board.disarm();
      }
    }
    requested = active = rc_seen = switching_ = false;
    fault = reason;
    fault_overspeed_ = overspeed;
    return reason + "。停止を要求しました。操作権スイッチをプロポ側へ戻してください";
  }

  template<typename Board>
  void standby(Board & board)
  {
    if (requested) {board.disarm();}
    requested = active = switching_ = false;
    host_since.reset();
  }

  template<typename Board>
  std::string step(Board & board, const std::optional<BoardSample> & sample, int64_t wall, int64_t steady)
  {
    if (!sample || !sample->host) {
      const auto released = host_since.has_value();
      standby(board);
      if (sample && sample->report.selector == 0 && sample->report.path == 1 && !sample->report.fault &&
        1000 <= sample->report.rc_mode && sample->report.rc_mode <= 1300)
      {
        fault.clear();
        rc_seen = true;
        return "プロポ手動・操作権スイッチの HOST 選択を待機中";
      }
      if (released || !sample || (sample->report.fault != 0 && sample->report.fault != 8)) {rc_seen = false;}
      return "Pico の操作経路を確認中";
    }
    if (!fault.empty()) {return trip(board, fault, wall, steady, fault_overspeed_);}
    if (!rc_seen) {return "操作権スイッチを一度プロポ側にしてから HOST に切り替えてください";}
    if (!host_since) {host_since = {wall, steady};}
    int64_t stamp{};
    for (auto it = samples_[localization].rbegin(); it != samples_[localization].rend(); ++it) {
      if (samples_[steering].contains(it->first) && samples_[speed].contains(it->first)) {
        stamp = it->first;
        break;
      }
    }
    const auto & report = sample->report;
    if (switching_) {
      if (steady >= last_drive_expires_) {
        return trip(board, "設定変更後の新しい制御指令が期限内にそろいません", wall, steady);
      }
      if (!stamp) {
        if (report.path != 2 || !board.drive(0., 0.)) {
          return trip(board, "設定切替中に 操作権スイッチの HOST 許可が解除されました", wall, steady);
        }
        return "中立出力・新しい走行設定での操舵とスロットルを待機中";
      }
    }
    if (stamp <= host_since->first) {
      if (steady - host_since->second < kMaxAgeNs) {return "切替後の自己位置・操舵・スロットルを待機中";}
      return trip(board, "切替後の新しい制御指令がそろいません", wall, steady);
    }
    const auto & loc = samples_[localization].at(stamp);
    const auto & steer = samples_[steering].at(stamp);
    const auto & motion = samples_[speed].at(stamp);
    const auto expires = std::min({loc.expires, steer.expires, motion.expires});
    if (!fresh(wall, stamp, kMaxAgeNs) || steady >= expires) {
      return trip(board, "自己位置・操舵・スロットルの元観測が失効しました", wall, steady);
    }
    if (loc.input.estimated != motion.input.estimated) {
      return trip(board, "自己位置と速度制御の推定速度が不一致です", wall, steady);
    }
    double turn{}, throttle{};
    try {
      std::tie(turn, throttle) = calibration_->commands(steer.input.angle, SpeedInput(motion.input), max_speed, board);
      if (!(-1. <= turn && turn <= 1. && 0. <= throttle && throttle <= 1.)) {
        throw std::invalid_argument("変換後の指令が低速前進の許可範囲外です");
      }
    } catch (const std::invalid_argument & error) {
      return trip(board, error.what(), wall, steady);
    }
    if (!requested) {
      if (loc.input.estimated > kStandstill) {
        return trip(board, "開始時の停車を確認できません", wall, steady);
      }
      if (report.path != 0 || !board.arm()) {
        return trip(board, "Pico の HOST 中立待機を確認できません", wall, steady);
      }
      requested = true;
      return "Pico の HOST 中立出力を確認中";
    }
    if (!active) {
      if (report.path == 0) {return "Pico の HOST 中立出力を確認中";}
      if (report.path != 2 || report.servo != 1500 || report.esc != 1500) {
        return trip(board, "Pico の初回中立出力が不正です", wall, steady);
      }
      active = true;
    }
    if (report.path != 2 || !board.drive(turn, throttle)) {
      board.disarm();
      requested = active = false;
      return trip(board, "操作権スイッチの HOST 許可が解除されました", wall, steady);
    }
    dispatch_stamp = stamp;
    last_drive_expires_ = expires;
    switching_ = false;
    return "低速前進の自動走行中";
  }

  std::string map_id, line;
  double max_speed, speed_ceiling;
  std::optional<std::pair<int64_t, int64_t>> host_since;
  int64_t dispatch_stamp{};  // Observed pose of the last successful drive() in this tick.
  bool rc_seen{}, active{}, requested{};
  std::string fault;
  std::optional<Stop> last_stop;
  DriveSpeeds speeds;

private:
  struct SpeedInput
  {
    explicit SpeedInput(const Input & msg)
    : valid(msg.valid), has_speeds(msg.has_speeds), normalized(msg.normalized),
      calibration_run_id(msg.run), proposal_sha256(msg.proposal),
      target_speed_mps(msg.target), feedforward(msg.ff), calculated(msg.output), estimated(msg.estimated) {}
    bool valid, has_speeds, normalized;
    const std::string & calibration_run_id, & proposal_sha256;
    double target_speed_mps, feedforward, calculated, estimated;
  };
  struct Observation {Input input; int64_t ttl, expires;};
  struct Velocity {int64_t stamp, receipt; double value;};
  const Calibration * calibration_;
  std::array<std::map<int64_t, Observation>, 3> samples_;
  std::optional<Identity> identity_;
  std::optional<Velocity> velocity_;
  std::optional<double> fault_overspeed_;
  int64_t settings_stamp_{}, last_drive_expires_{};
  bool switching_{};
};
}  // namespace atd_vehicle_interface
