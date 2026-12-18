#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "bag_input.hpp"
#include "ground_constraint.hpp"
#include "landmark_frames.hpp"
#include "mapping_distance.hpp"
#include "mapping_yaw.hpp"
#include "stereo_vo.hpp"
#include "cuvslam/cuvslam2.h"
#include "cuvslam/cuvslam2_internal.h"

namespace
{
using Clock = std::chrono::steady_clock;
using atd_vo::Frame;
using cuvslam::Odometry;

double number(const std::string & value)
{
  size_t end{};
  const double x = std::stod(value, &end);
  if (end != value.size() || !std::isfinite(x)) {
    throw std::invalid_argument("数値が不正です: " + value);
  }
  return x;
}

// 最終 SLAM 軌跡との照合には画像を保持せず、時刻と VO の情報だけを残す。
struct Row
{
  int64_t stamp_ns;
  std::optional<double> gyro_delta_rad;
  double track_ms;
  bool applied;
};

struct Trajectory
{
  std::ofstream csv;
  double max_z = 0., max_tilt = 0.;
  bool spatial = false;
  bool flat = false;

  void open(const std::string & path, bool six, bool constrained)
  {
    if (std::filesystem::exists(std::filesystem::symlink_status(path))) {throw std::runtime_error("既存の出力先: " + path);}
    spatial = six;
    flat = constrained;
    csv.exceptions(std::ios::badbit | std::ios::failbit);
    csv.open(path);
    csv << "stamp_ns,status,x,y,yaw,track_ms,gyro_delta_rad,gyro_used";
    if (spatial) {csv << ",z,qx,qy,qz,qw";}
    csv << '\n' << std::setprecision(15);
  }

  void write(const Row & frame, const cuvslam::Pose * pose, bool initializing)
  {
    csv << frame.stamp_ns << ',';
    Eigen::Quaterniond q;
    if (pose) {
      const auto & r = pose->rotation;
      const auto & t = pose->translation;
      q = Eigen::Quaterniond(r[3], r[0], r[1], r[2]);
      if (!std::isfinite(q.norm()) || q.norm() < 1.e-6 || !std::isfinite(t[0]) ||
        !std::isfinite(t[1]) || !std::isfinite(t[2]))
      {
        throw std::runtime_error("推定姿勢が不正です");
      }
      q.normalize();
      const auto rotation = q.toRotationMatrix();
      const double tilt = std::acos(std::clamp(rotation(2, 2), -1., 1.));
      max_z = std::max(max_z, std::abs(double(t[2])));
      max_tilt = std::max(max_tilt, tilt);
      if (flat && (max_z > 1e-4 || max_tilt > 1e-4)) {
        throw std::runtime_error("推定姿勢が平面から逸脱しました");
      }
      csv << "ok," << t[0] << ',' << t[1] << ',' << std::atan2(rotation(1, 0), rotation(0, 0));
    } else {
      csv << (initializing ? "initializing" : "lost") << ",,,";
    }
    csv << ',' << frame.track_ms << ',';
    if (frame.gyro_delta_rad) {csv << *frame.gyro_delta_rad;}
    csv << ',' << int(frame.applied);
    if (spatial) {
      if (pose) {
        csv << ',' << pose->translation[2] << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w();
      } else {
        csv << ",,,,,";
      }
    }
    csv << '\n';
  }
};

struct Tum
{
  std::ofstream stream;

  void open(const std::filesystem::path & path)
  {
    stream.exceptions(std::ios::badbit | std::ios::failbit);
    stream.open(path);
    stream << std::setprecision(16) << std::setfill('0');
  }

  void write(int64_t ns, const cuvslam::Pose & pose)
  {
    const auto & t = pose.translation;
    const auto & r = pose.rotation;
    Eigen::Quaterniond q(r[3], r[0], r[1], r[2]);
    if (!std::isfinite(q.norm()) || q.norm() < 1.e-6 || !std::isfinite(t[0]) ||
      !std::isfinite(t[1]) || !std::isfinite(t[2]))
    {
      throw std::runtime_error("TUM 軌跡に不正な姿勢があります");
    }
    q.normalize();
    stream << ns / 1'000'000'000 << '.' << std::setw(9) << ns % 1'000'000'000 << ' '
           << t[0] << ' ' << t[1] << ' ' << t[2] << ' ' << q.x() << ' ' << q.y() << ' '
           << q.z() << ' ' << q.w() << '\n';
  }
};

class SlamReplay
{
  struct Observation
  {
    Row row;
    bool solved;
    bool keyframe;
    bool loop;
    double slam_ms;
  };
  std::unique_ptr<cuvslam::Slam> slam_;
  Trajectory current_, final_;
  Tum odom_, ground_, optimized_;
  std::optional<atd_vo::LandmarkFrames> writer_;
  std::ofstream loops_;
  std::vector<Observation> frames_;
  std::map<int64_t, cuvslam::Slam::Metrics> metrics_;
  bool ready_ = false;
  std::filesystem::path out_;

  void save_map() const
  {
    const auto path = out_ / "cuvslam_map";
    // SaveMap は指定先を再帰削除するため、新規作成できた空の専用ディレクトリに限定する。
    if (!std::filesystem::create_directory(path)) {
      throw std::runtime_error("既存の地図を上書きできません: " + path.string());
    }
    auto done = std::make_shared<std::promise<bool>>();
    auto result = done->get_future();
    slam_->SaveMap(path.string(), [done](bool success) {done->set_value(success);});
    if (result.wait_for(std::chrono::minutes(5)) != std::future_status::ready || !result.get()) {
      throw std::runtime_error("cuVSLAM SaveMap が失敗しました: " + path.string());
    }
    const auto database = path / "data.mdb";
    if (!std::filesystem::is_regular_file(database) || std::filesystem::file_size(database) == 0) {
      throw std::runtime_error("非空の data.mdb がありません: " + path.string());
    }
    std::clog << "map=" << path << " bytes=" << std::filesystem::file_size(database)
              << " trajectory=" << out_ / "poses/keyframe_pose_optimized.tum" << '\n';
  }

public:
  SlamReplay(
    const Frame & frame, const Odometry & vo, const std::filesystem::path & output,
    bool ground, bool save_frames)
  : out_(std::filesystem::absolute(output).parent_path())
  {
    const auto poses = out_ / "poses";
    if (std::filesystem::exists(std::filesystem::symlink_status(out_ / "cuvslam_map")) ||
      !std::filesystem::create_directory(poses))
    {
      throw std::runtime_error("既存の地図または軌跡を上書きできません: " + out_.string());
    }
    odom_.open(poses / "odom_poses.tum");
    if (ground) {ground_.open(poses / "ground_poses.tum");}
    optimized_.open(poses / "keyframe_pose_optimized.tum");
    if (save_frames) {writer_.emplace(out_);}
    const auto prefix = (output.parent_path() / output.stem()).string();
    current_.open(prefix + "_slam.csv", true, false);
    final_.open(prefix + "_final.csv", true, false);
    const std::string path = prefix + "_loops.csv";
    if (std::filesystem::exists(std::filesystem::symlink_status(path))) {throw std::runtime_error("既存の出力先: " + path);}
    loops_.exceptions(std::ios::badbit | std::ios::failbit);
    loops_.open(path);
    loops_ << "stamp_ns,keyframe,slam_track_ms,loop_applied,metrics_stamp_ns,lc_status,pgo_status,"
           << "lc_selected_landmarks_count,lc_tracked_landmarks_count,lc_pnp_landmarks_count,"
           << "lc_good_landmarks_count\n" << std::setprecision(15);

    cuvslam::Slam::Config config{};
    config.use_gpu = true;
    config.sync_mode = true;
    config.planar_constraints = true;
    config.max_map_size = 0;
    config.throttling_time_ms = 500;
    slam_ = std::make_unique<cuvslam::Slam>(slam_rig(frame), vo.GetPrimaryCameras(), config);
  }

  bool update(
    const Odometry & vo, const Frame & frame, const Row & row,
    const cuvslam::Pose & odom, const cuvslam::Pose * ground, bool solved)
  {
    // 初回の PnP が未確定でも world_from_rig とキーフレームが存在し得る。
    // CSV は従来どおり initializing とし、TUM は公式処理と同じく全時刻を保存する。
    odom_.write(row.stamp_ns, odom);
    if (ground) {ground_.write(row.stamp_ns, *ground);}
    Odometry::State state;
    vo.GetState(state);
    if (state.timestamp_ns != row.stamp_ns) {throw std::runtime_error("SLAM 入力時刻が不一致です");}
    atd_vo::slam_state(state);
    const auto start = Clock::now();
    slam_->Track(state);
    const double ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    bool loop = false;
    if (state.keyframe) {
      ready_ = true;
      if (writer_) {writer_->append(frame);}
      std::vector<cuvslam::PoseStamped> recent;
      slam_->GetLoopClosurePoses(recent);
      loop = !recent.empty() && recent.back().timestamp_ns == row.stamp_ns;
    }
    // 同期モードでもメトリクスは次の Track で回収される。観測時刻へ戻す。
    cuvslam::Slam::Metrics metrics{};
    slam_->GetSlamMetrics(metrics);
    if (metrics.timestamp_ns > 0) {metrics_.emplace(metrics.timestamp_ns, metrics);}
    const bool ok = solved && ready_;
    const auto pose = ok ? atd_vo::slam_to_base(slam_->GetPose()) : cuvslam::Pose{};
    current_.write(row, ok ? &pose : nullptr, true);
    frames_.push_back({row, ok, state.keyframe, loop, ms});
    return state.keyframe;
  }

  void finish()
  {
    current_.csv.close();
    odom_.stream.close();
    if (ground_.stream.is_open()) {ground_.stream.close();}
    if (writer_) {writer_->finish();}
    if (!ready_) {throw std::runtime_error("SLAM キーフレームがありません");}
    std::vector<cuvslam::PoseStamped> poses;
    slam_->GetAllSlamPoses(poses);
    if (poses.size() != frames_.size()) {
      throw std::runtime_error("最適化後の SLAM 履歴に欠落があります");
    }
    size_t applied = 0, keys = 0;
    for (size_t i = 0; i < frames_.size(); ++i) {
      const auto & obs = frames_[i];
      const auto stamp = obs.row.stamp_ns;
      if (poses[i].timestamp_ns != stamp) {
        throw std::runtime_error("最適化後の画像時刻が不一致: " + std::to_string(stamp));
      }
      // SLAM が出した軌跡と地図の整合を保つ。独自に Z や傾きを落とさない。
      const auto converted = atd_vo::slam_to_base(poses[i].pose);
      optimized_.write(stamp, converted);
      final_.write(obs.row, obs.solved ? &converted : nullptr, true);
      keys += obs.keyframe;
      applied += obs.loop;
      loops_ << stamp << ',' << int(obs.keyframe) << ',' << obs.slam_ms << ',' << int(obs.loop);
      const auto it = metrics_.find(stamp);
      if (it == metrics_.end()) {
        loops_ << ",,,,,,,";
      } else {
        const auto & m = it->second;
        loops_ << ',' << m.timestamp_ns << ',' << int(m.lc_status) << ',' << int(m.pgo_status)
               << ',' << m.lc_selected_landmarks_count << ',' << m.lc_tracked_landmarks_count
               << ',' << m.lc_pnp_landmarks_count << ',' << m.lc_good_landmarks_count;
      }
      loops_ << '\n';
    }
    loops_.close();
    final_.csv.close();
    optimized_.stream.close();
    std::clog << "slam_keyframes=" << keys << " loop_applied=" << applied
              << " slam_frames=" << poses.size() << " map_axes=legacy" << '\n';
    save_map();
  }
};

int run(int argc, char ** argv)
{
  atd_vo::Options options;
  std::string mode, output, raw_output;
  bool map = false, save_frames = false;
  bool ground = false;
  bool planar = true;
  double sigma = .01;
  std::optional<double> yaw_degrees, distance_m;
  for (int i = 1; i < argc; i += 2) {
    const std::string key = argv[i];
    if (i + 1 >= argc) {throw std::invalid_argument("引数に値が必要です: " + key);}
    const std::string value = argv[i + 1];
    if (key == "--bag") {options.bag = value;}
    else if (key == "--mode") {mode = value;}
    else if (key == "--dof" && (value == "3" || value == "6")) {planar = value == "3";}
    else if (key == "--slam" && (value == "off" || value == "planar")) {map = value == "planar";}
    else if (key == "--save-frames" && (value == "true" || value == "false")) {
      save_frames = value == "true";
    }
    else if (key == "--raw-output") {raw_output = value;}
    else if (key == "--ground-constraint" && (value == "true" || value == "false")) {
      ground = value == "true";
    }
    else if (key == "--output") {output = value;}
    else if (key == "--bias-rad-s") {options.bias_rad_s = number(value);}
    else if (key == "--bias-x-rad-s") {options.bias_x_rad_s = number(value);}
    else if (key == "--bias-y-rad-s") {options.bias_y_rad_s = number(value);}
    else if (key == "--mapping-kf-distance-m") {distance_m = number(value);}
    else if (key == "--mapping-kf-yaw-deg") {yaw_degrees = number(value);}
    else if (key == "--gyro-topic") {options.gyro_topic = value;}
    else if (key == "--gyro-axes" && (value == "xyz" || value == "z")) {
      options.gyro_xyz = value == "xyz";
    }
    else if (key == "--max-gap-s") {options.max_gap_s = number(value);}
    else if (key == "--gyro-sigma-rad") {sigma = number(value);}
    else {throw std::invalid_argument("不明な引数: " + key);}
  }
  if (options.bag.empty() || (mode != "visual" && mode != "gyro") || output.empty()) {
    throw std::invalid_argument("--bag BAG --mode visual|gyro --output CSV が必要です");
  }
  options.gyro = mode == "gyro";
  if ((options.gyro_xyz && (planar || !options.gyro)) ||
    (!options.gyro_xyz && (options.bias_x_rad_s != 0. || options.bias_y_rad_s != 0.)))
  {
    throw std::invalid_argument("3 軸ジャイロは --dof 6 --mode gyro --gyro-axes xyz で有効です");
  }
  const double precision = 1. / (sigma * sigma);
  if (sigma <= 0. || !std::isfinite(precision) || precision == 0.) {
    throw std::invalid_argument("--gyro-sigma-rad は有効な正の値で指定してください");
  }
  if (ground != !raw_output.empty() || (ground && (planar || raw_output == output))) {
    throw std::invalid_argument("地面拘束には --dof 6 と別の --raw-output が必要です");
  }
  if (save_frames && !map) {
    throw std::invalid_argument("--save-frames true には --slam planar が必要です");
  }
  if (map && !yaw_degrees) {
    if (const auto * env = std::getenv("ATD_MAPPING_KF_YAW_DEG")) {yaw_degrees = number(env);}
  }
  if (map && !distance_m) {
    if (const auto * env = std::getenv("ATD_MAPPING_KF_DISTANCE_M")) {distance_m = number(env);}
  }
  if (!map && distance_m) {
    throw std::invalid_argument("--mapping-kf-distance-m requires --slam planar");
  }
  if (!map && yaw_degrees) {
    throw std::invalid_argument("--mapping-kf-yaw-deg requires --slam planar");
  }
  atd_vo::MappingYaw mapping_yaw(yaw_degrees.value_or(0.));
  atd_vo::MappingDistance mapping_distance(distance_m.value_or(0.));
  size_t yaw_requests = 0, distance_requests = 0, both_requests = 0;
  options.require_d455_frames = save_frames;
  Trajectory result, raw;
  result.open(output, !planar, planar || ground);
  if (ground) {raw.open(raw_output, true, false);}
  atd_vo::GroundTrack ground_track;
  std::unique_ptr<Odometry> odometry;
  std::optional<SlamReplay> slam;
  bool previous_valid = false;
  size_t n = 0, solved = 0, used = 0;
  std::clog << "cuVSLAM 18.0.0 ATD dof=" << (planar ? 3 : 6) << " mode=" << mode
            << (planar ? " PnP=planarCUDA" : " PnP=originalSE3")
            << " SBA=OriginalGPU async=false sigma_rad=" << sigma
            << " ground_constraint=" << ground << " slam=" << (map ? "planar" : "off")
            << " gyro_axes=" << (options.gyro_xyz ? "xyz" : "z")
            << " bias_x=" << options.bias_x_rad_s << " bias_y=" << options.bias_y_rad_s
            << " bias_rad_s=" << options.bias_rad_s << " max_gap_s=" << options.max_gap_s << '\n';
  atd_vo::read_bag(options, [&](const Frame & frame) {
    if (!odometry) {
      odometry = create_odometry(frame, map);
      if (map) {slam.emplace(frame, *odometry, output, ground, save_frames);}
    }
    const auto images = atd_vo::stereo_images(frame);
    bool solved_frame = false;
    cuvslam::internal::Internals tuning{};
    tuning.vo_planar = planar;
    tuning.vo_planar_solved = &solved_frame;
    // 初回・再初期化・前回喪失・ジャイロ欠測時は事前分布を渡さない。
    if (options.gyro && previous_valid && frame.gyro_delta_rad) {
      tuning.vo_delta_yaw = *frame.gyro_delta_rad;
      tuning.vo_yaw_precision = precision;
      if (options.gyro_xyz) {
        tuning.vo_gyro_xyz = true;
        tuning.vo_delta_roll = frame.gyro_delta_xyz.value().x();
        tuning.vo_delta_pitch = frame.gyro_delta_xyz.value().y();
      }
    }
    // A disengaged override leaves cuVSLAM's own keyframe selector active.
    const bool force_yaw = map && previous_valid && mapping_yaw.request(frame.gyro_delta_rad);
    const bool force_distance = map && previous_valid && mapping_distance.request(frame.stamp_ns);
    if (force_yaw || force_distance) {
      tuning.kf_override_frame_selection = true;
      yaw_requests += force_yaw;
      distance_requests += force_distance;
      both_requests += force_yaw && force_distance;
    }
    const auto start = Clock::now();
    const auto estimate = odometry->Track(images, {}, {}, &tuning);
    const double ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    const bool ok = estimate.world_from_rig && solved_frame;
    const bool applied = ok && tuning.vo_yaw_precision > 0.;
    const bool initializing = static_cast<bool>(estimate.world_from_rig);
    const auto * pose = ok ? &estimate.world_from_rig->pose : nullptr;
    const Row row{frame.stamp_ns, frame.gyro_delta_rad, ms, applied};
    cuvslam::Pose projected;
    if (ground) {
      raw.write(row, pose, initializing);
      if (pose) {
        projected = ground_track.update(*pose);
        pose = &projected;
      } else {
        ground_track.reset();
      }
    }
    result.write(row, pose, initializing);
    if (slam) {
      if (!estimate.world_from_rig) {
        throw std::runtime_error("地図作成中に追跡を喪失しました: " + std::to_string(frame.stamp_ns));
      }
      const auto & raw_pose = estimate.world_from_rig->pose;
      // 初期化中の姿勢を出力する際も、従来の VO 積分器の状態を変えない。
      if (ground && !ok) {projected = atd_vo::GroundTrack{}.update(raw_pose);}
      const bool keyframe = slam->update(
        *odometry, frame, row, raw_pose, ground ? &projected : nullptr, ok);
      const auto & vehicle = ground ? projected : raw_pose;
      mapping_distance.observe(frame.stamp_ns, vehicle.translation[0], vehicle.translation[1], keyframe);
      if (yaw_degrees.value_or(0.) > 0.) {
        const auto & r = vehicle.rotation;
        const auto rotation = Eigen::Quaterniond(r[3], r[0], r[1], r[2]).normalized().toRotationMatrix();
        mapping_yaw.observe(std::atan2(rotation(1, 0), rotation(0, 0)), keyframe);
      }
    }
    previous_valid = ok;
    solved += ok;
    used += applied;
    if (++n % 1000 == 0) {std::clog << "frames=" << n << " ok=" << solved << '\n';}
  });
  result.csv.close();
  if (ground) {raw.csv.close();}
  if (slam) {
    if (!solved) {throw std::runtime_error("地図作成に利用できる VO 姿勢がありません");}
    if (options.gyro && !used) {
      throw std::runtime_error("ジャイロを一度も適用できませんでした。トピックと画像との時刻差を確認してください");
    }
    std::clog << "mapping_kf_yaw_deg=" << yaw_degrees.value_or(0.)
              << " yaw_requests=" << yaw_requests
              << " mapping_kf_distance_m=" << distance_m.value_or(0.)
              << " distance_requests=" << distance_requests << " both_requests=" << both_requests << '\n';
    slam->finish();
  }
  std::clog << "frames=" << n << " solved=" << solved << " gyro_used=" << used
            << " max_abs_z_m=" << result.max_z << " max_tilt_rad=" << result.max_tilt << '\n';
  return solved ? 0 : 1;
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    return run(argc, argv);
  } catch (const std::exception & e) {
    std::cerr << "planar_vo_bag: " << e.what() << '\n';
    return 1;
  }
}
