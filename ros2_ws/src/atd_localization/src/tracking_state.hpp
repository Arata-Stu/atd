#ifndef ATD_LOCALIZATION__TRACKING_STATE_HPP_
#define ATD_LOCALIZATION__TRACKING_STATE_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>

namespace atd_localization
{
inline bool camera_info_frame_matches(
  std::size_t side, const std::array<std::string, 2> & topics,
  const std::array<std::string, 2> & frames, std::string_view frame, double projection_tx)
{
  // The D455 stereo driver names right CameraInfo after the left optical
  // frame when P encodes the right camera baseline. Right images use their own frame.
  return frame == frames[side] ||
         (side == 1 && topics[0] == "/camera/camera/infra1/camera_info" &&
         topics[1] == "/camera/camera/infra2/camera_info" && frame == frames[0] &&
         std::isfinite(projection_tx) && projection_tx < 0.);
}

struct RigidPose
{
  std::array<double, 3> xyz;
  std::array<double, 4> xyzw;

  static std::optional<RigidPose> checked(std::array<double, 3> p, std::array<double, 4> q)
  {
    if (!std::all_of(p.begin(), p.end(), [](double v) {return std::isfinite(v);}) ||
      !std::all_of(q.begin(), q.end(), [](double v) {return std::isfinite(v);}))
    {
      return std::nullopt;
    }
    const auto [x, y, z, w] = q;
    const double norm = std::sqrt(x * x + y * y + z * z + w * w);
    if (std::abs(norm - 1.) > .01) {return std::nullopt;}
    for (auto & value : q) {value /= norm;}
    return RigidPose{p, q};
  }

  RigidPose compose(const RigidPose & child) const
  {
    const auto [x, y, z, w] = xyzw;
    const auto [a, b, c, d] = child.xyzw;
    const auto [px, py, pz] = child.xyz;
    const double tx = 2. * (y * pz - z * py);
    const double ty = 2. * (z * px - x * pz);
    const double tz = 2. * (x * py - y * px);
    const auto result = checked(
      {xyz[0] + px + w * tx + y * tz - z * ty, xyz[1] + py + w * ty + z * tx - x * tz,
        xyz[2] + pz + w * tz + x * ty - y * tx},
      {w * a + x * d + y * c - z * b, w * b - x * c + y * d + z * a,
        w * c + x * b - y * a + z * d, w * d - x * a - y * b - z * c});
    if (!result) {throw std::invalid_argument("非有限値または不正な合成姿勢です");}
    return *result;
  }
};

struct Observation
{
  int64_t stamp;
  RigidPose pose;
  double speed;
  double yaw_rate;
};

struct TrackingStatus
{
  std::string state;
  std::string reason;
  std::optional<Observation> observation;
};

class TrackingState
{
public:
  TrackingState(double max_age, bool sparse, const std::string & correction)
  : max_age_(max_age), vgl_(correction == "vgl"), sparse_(sparse || vgl_)
  {
    if (!std::isfinite(max_age_) || max_age_ <= 0.) {
      throw std::invalid_argument("鮮度の判定秒数は正の有限値で指定してください");
    }
    if (!vgl_ && correction != "cuvslam") {
      throw std::invalid_argument("map_correction_source は cuvslam または vgl が必要です");
    }
  }

  uint32_t epoch() const {return epoch_;}
  bool registered() const {return registered_;}
  bool uses_vgl() const {return vgl_;}
  int64_t hint_stamp() const {return hint_stamp_;}
  int64_t registration_stamp() const {return registered_since_.value_or(-1);}

  void clock(int64_t now)
  {
    if (now < clock_ns_) {
      ++epoch_;
      cameras_ = {};
      frames_.clear();
      corrections_.clear();
      pending_.clear();
      registered_since_.reset();
      last_sample_.reset();
      last_output_.reset();
      last_diag_ = barrier_ = hint_stamp_ = -1;
      registered_ = needs_clear_ = lost_ = was_tracking_ = false;
    }
    clock_ns_ = now;
  }

  template<std::size_t Size>
  bool source(const std::string & stream, const std::array<uint8_t, Size> & gid)
  {
    const std::string bytes(gid.begin(), gid.end());
    if (std::none_of(gid.begin(), gid.end(), [](uint8_t v) {return v != 0;}) ||
      sources_.try_emplace(stream, bytes).first->second != bytes)
    {
      conflict_ = stream + " の配信元を一意に確認できません。起動構成を確認してください";
    }
    return conflict_.empty();
  }

  void camera(std::size_t side, int64_t stamp, double receipt, bool matches)
  {
    if (valid_stamp(stamp) && (!cameras_[side] || stamp > cameras_[side]->first)) {
      if (!matches) {camera_mismatch_ = side;}
      cameras_[side] = std::make_pair(stamp, receipt);
    }
  }

  void hint(int64_t stamp)
  {
    if (!valid_stamp(stamp) || stamp <= barrier_) {return;}
    hint_stamp_ = std::max(stamp, hint_stamp_);
    if (vgl_) {
      pending_[stamp].match = true;
      complete_vgl(stamp);
    }
  }

  void diagnostic(int64_t stamp, double receipt, const std::string & localized, bool vo_ok)
  {
    if (!valid_stamp(stamp) || stamp <= last_diag_) {return;}
    last_diag_ = stamp;
    if (vgl_) {
      if (vo_ok) {
        part(stamp, &Frame::diagnostic, receipt);
      } else {
        if (registered_) {++epoch_;}
        registered_ = was_tracking_ = false;
        lost_ = true;
        barrier_ = stamp;
        if (hint_stamp_ <= stamp) {hint_stamp_ = -1;}
        erase_through(frames_, stamp);
        erase_through(corrections_, stamp);
        erase_through(pending_, stamp);
        registered_since_.reset();
        last_sample_.reset();
      }
      return;
    }

    if (localized == "No") {needs_clear_ = false;}
    if (localized != "Yes" || !vo_ok) {
      if (registered_) {
        ++epoch_;
        registered_ = was_tracking_ = false;
        lost_ = true;
        needs_clear_ = localized != "No";
        hint_stamp_ = -1;
        barrier_ = stamp;
        frames_.clear();
        corrections_.clear();
        registered_since_.reset();
        last_sample_.reset();
      }
      return;
    }
    // A latched registration result from before VO loss cannot restore tracking.
    if (hint_stamp_ <= barrier_ || stamp < hint_stamp_ || needs_clear_) {return;}
    if (!registered_) {registered_since_ = stamp;}
    registered_ = true;
    lost_ = false;
    part(stamp, &Frame::diagnostic, receipt);
  }

  void transform(int64_t stamp, double receipt, const RigidPose & pose)
  {
    if (!sparse_) {
      part(stamp, &Frame::transform, std::make_pair(pose, receipt));
    } else if (valid_stamp(stamp) && stamp > barrier_) {
      if (vgl_) {
        pending_[stamp].transform = pose;
        complete_vgl(stamp);
      } else {
        store_correction(stamp, pose);
      }
    }
  }

  void odometry(int64_t stamp, double receipt, const RigidPose & pose, double speed, double yaw_rate)
  {
    if (std::isfinite(speed) && std::isfinite(yaw_rate)) {
      part(stamp, &Frame::odometry, std::make_pair(Observation{stamp, pose, speed, yaw_rate}, receipt));
    }
  }

  std::optional<TrackingStatus> next_status(double receipt, bool heartbeat)
  {
    if (sparse_) {apply_sparse_correction();}
    auto status = current_status(receipt);
    const bool tracking = status.state == "tracking";
    if (was_tracking_ && !tracking && !(sparse_ && status.state == "stale")) {++epoch_;}
    was_tracking_ = tracking;
    const auto key = std::make_tuple(
      epoch_, status.state, status.reason, status.observation ? status.observation->stamp : -1);
    if (last_output_ == key && (status.observation || !heartbeat)) {return std::nullopt;}
    last_output_ = key;
    return status;
  }

private:
  static constexpr std::size_t limit_ = 128;
  struct Frame
  {
    std::optional<double> diagnostic;
    std::optional<std::pair<RigidPose, double>> transform;
    std::optional<std::pair<Observation, double>> odometry;
  };
  struct VglParts
  {
    bool match = false;
    std::optional<RigidPose> transform;
  };

  bool valid_stamp(int64_t stamp) const {return stamp > 0 && stamp - clock_ns_ <= 100000000;}

  template<typename Map>
  static void erase_through(Map & map, int64_t stamp)
  {
    map.erase(map.begin(), map.upper_bound(stamp));
  }

  template<typename T>
  void part(int64_t stamp, std::optional<T> Frame::* member, T value)
  {
    if (!valid_stamp(stamp) || stamp <= barrier_ ||
      (last_sample_ && stamp <= last_sample_->first.stamp))
    {
      return;
    }
    auto & frame = frames_[stamp];
    if (frame.*member) {return;}
    frame.*member = value;
    if (frame.diagnostic && frame.transform && frame.odometry) {
      compose(frame, frame.transform->first);
      frames_.erase(stamp);
    }
    if (frames_.size() > limit_) {frames_.erase(frames_.begin());}
  }

  void compose(const Frame & frame, const RigidPose & correction)
  {
    auto sample = frame.odometry->first;
    sample.pose = correction.compose(sample.pose);
    double oldest = std::min(*frame.diagnostic, frame.odometry->second);
    if (frame.transform) {oldest = std::min(oldest, frame.transform->second);}
    last_sample_ = std::make_pair(sample, oldest);
  }

  void store_correction(int64_t stamp, const RigidPose & pose)
  {
    corrections_.insert_or_assign(stamp, pose);
    if (corrections_.size() > limit_) {corrections_.erase(corrections_.begin());}
  }

  void complete_vgl(int64_t stamp)
  {
    const auto & parts = pending_.at(stamp);
    if (parts.match && parts.transform) {
      store_correction(stamp, *parts.transform);
      pending_.erase(stamp);
    } else if (pending_.size() > limit_) {
      pending_.erase(pending_.begin());
    }
  }

  void apply_sparse_correction()
  {
    const auto earliest = vgl_ ? std::optional<int64_t>(barrier_ + 1) : registered_since_;
    if (!earliest || corrections_.empty()) {return;}
    const auto frame = std::find_if(frames_.rbegin(), frames_.rend(), [](const auto & entry) {
      return entry.second.diagnostic && entry.second.odometry;
    });
    if (frame == frames_.rend()) {return;}
    auto correction = corrections_.upper_bound(frame->first);
    if (correction == corrections_.begin() || (--correction)->first < *earliest) {return;}
    const auto stamp = frame->first;
    compose(frame->second, correction->second);
    erase_through(frames_, stamp);
    if (vgl_ && !registered_) {
      registered_since_ = correction->first;
      registered_ = true;
      lost_ = false;
    }
  }

  bool fresh(int64_t stamp, double received, double receipt) const
  {
    const double age = (clock_ns_ - stamp) * 1e-9;
    return age >= -.1 && age <= max_age_ &&
           receipt >= received && receipt - received <= max_age_;
  }

  TrackingStatus current_status(double receipt) const
  {
    if (!conflict_.empty()) {return {"lost", conflict_, {}};}
    const std::array<std::string, 2> label{"左", "右"};
    if (camera_mismatch_) {
      return {"lost", label[*camera_mismatch_] +
        " CameraInfo の解像度・光学フレームを地図設定に合わせて再起動してください", {}};
    }
    for (std::size_t side = 0; side < cameras_.size(); ++side) {
      if (!cameras_[side]) {
        return {"waiting_hint", label[side] + " CameraInfo の受信を待っています", {}};
      }
      if (!fresh(cameras_[side]->first, cameras_[side]->second, receipt) && !(sparse_ && lost_)) {
        return {"stale", "新しい" + label[side] + " CameraInfo を待っています", {}};
      }
    }
    if (lost_) {
      return {"lost", vgl_ ? "VO 追跡喪失後の新しい VGL 地図補正と車体オドメトリを待っています" :
        "追跡喪失。新しい地図照合の確証が必要です。必要に応じて自己位置推定を再起動してください", {}};
    }
    if (hint_stamp_ < 0) {return {"waiting_hint", "VGL の初期位置候補を待っています", {}};}
    if (!registered_) {
      return {"localizing", vgl_ ? "VGL 照合と同じ時刻の地図補正 TF および追跡中の VO を待っています" :
        "cuVSLAM の保存地図への位置合わせを待っています", {}};
    }
    if (!last_sample_ || !fresh(last_sample_->first.stamp, last_sample_->second, receipt)) {
      return {"stale", sparse_ ? "保存地図の補正 TF と、新しい同時刻の追跡診断・車体オドメトリを待っています" :
        "同じ観測時刻の追跡診断・map→odom・車体オドメトリを待っています", {}};
    }
    return {"tracking", "保存地図上で追跡中", last_sample_->first};
  }

  double max_age_;
  bool vgl_;
  bool sparse_;
  uint32_t epoch_ = 0;
  int64_t clock_ns_ = -1;
  int64_t last_diag_ = -1;
  int64_t barrier_ = -1;
  int64_t hint_stamp_ = -1;
  bool registered_ = false;
  bool needs_clear_ = false;
  bool lost_ = false;
  bool was_tracking_ = false;
  std::map<std::string, std::string> sources_;
  std::string conflict_;
  std::optional<std::size_t> camera_mismatch_;
  std::array<std::optional<std::pair<int64_t, double>>, 2> cameras_;
  std::map<int64_t, Frame> frames_;
  std::map<int64_t, RigidPose> corrections_;
  std::map<int64_t, VglParts> pending_;
  std::optional<int64_t> registered_since_;
  std::optional<std::pair<Observation, double>> last_sample_;
  std::optional<std::tuple<uint32_t, std::string, std::string, int64_t>> last_output_;
};
}  // namespace atd_localization

#endif  // ATD_LOCALIZATION__TRACKING_STATE_HPP_
