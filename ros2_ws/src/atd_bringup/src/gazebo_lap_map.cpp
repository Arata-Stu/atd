#include <chrono>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "isaac_ros_visual_slam_interfaces/msg/visual_slam_status.hpp"
#include "isaac_ros_visual_slam_interfaces/srv/file_path.hpp"
#include "lap_tracking.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
namespace fs = std::filesystem;
using namespace std::chrono_literals;
using namespace atd_bringup::lap;
using Clock = std::chrono::steady_clock;
using SlamStatus = isaac_ros_visual_slam_interfaces::msg::VisualSlamStatus;
using SaveMap = isaac_ros_visual_slam_interfaces::srv::FilePath;
using Odometry = nav_msgs::msg::Odometry;

constexpr auto kOdomTopic = "/visual_slam/tracking/odometry";
constexpr auto kStatusTopic = "/visual_slam/status";

Stamp stamp(const std_msgs::msg::Header & header)
{
  return Stamp{header.stamp.sec} * second + header.stamp.nanosec;
}

void write_json(const fs::path & path, const Json & data)
{
  auto pending = path;
  pending.replace_extension(".tmp");
  {
    std::ofstream stream(pending);
    stream.exceptions(std::ios::failbit | std::ios::badbit);
    stream << data.dump(2) << '\n';
  }
  fs::rename(pending, path);
}

struct Options
{
  fs::path run_dir, map_dir;
  std::optional<int> max_map_size;

  static Options parse(const std::vector<std::string> & args)
  {
    Options settings;
    for (std::size_t i = 1; i < args.size(); i += 2) {
      if (i + 1 >= args.size()) {
        throw std::invalid_argument("値がありません: " + args[i]);
      }
      if (args[i] == "--run-dir") {
        settings.run_dir = args[i + 1];
      } else if (args[i] == "--map-dir") {
        settings.map_dir = args[i + 1];
      } else if (args[i] == "--slam-max-map-size") {
        std::size_t end;
        settings.max_map_size = std::stoi(args[i + 1], &end);
        if (end != args[i + 1].size()) {
          throw std::invalid_argument("--slam-max-map-size は整数で指定してください");
        }
      } else {
        throw std::invalid_argument("未知の引数: " + args[i]);
      }
    }
    if (settings.run_dir.empty() || settings.map_dir.empty()) {
      throw std::invalid_argument("--run-dir と --map-dir を指定してください");
    }
    return settings;
  }
};

class LapMap
{
public:
  explicit LapMap(Options options)
  : options_(std::move(options)), node_(std::make_shared<rclcpp::Node>("gazebo_lap_map"))
  {
    executor_.add_node(node_);
    odom_ = node_->create_subscription<Odometry>(kOdomTopic, 100, [this](Odometry::ConstSharedPtr msg) {
        if (msg->header.frame_id != "odom" || msg->child_frame_id != "base_link") {
          throw std::invalid_argument("VO のフレームが odom → base_link と一致しません");
        }
        const auto & point = msg->pose.pose.position;
        tracking_.add_odometry(stamp(msg->header), {point.x, point.y, point.z});
      });
    status_ = node_->create_subscription<SlamStatus>(kStatusTopic, 100, [this](SlamStatus::ConstSharedPtr msg) {
        tracking_.add_status(stamp(msg->header), msg->vo_state);
      });
    save_ = node_->create_client<SaveMap>("/visual_slam/save_map");
  }

  Json run()
  {
    if (!options_.map_dir.is_absolute() || fs::is_symlink(options_.map_dir)) {
      throw std::invalid_argument("地図の保存先には実ディレクトリの絶対パスを指定してください");
    }
    fs::create_directories(options_.map_dir);
    if (!fs::is_empty(options_.map_dir)) {
      throw std::invalid_argument("地図の保存先は空である必要があります: " + options_.map_dir.string());
    }
    wait_until(
      [&]() {return save_->service_is_ready() && tracking_.ready(node_->now().nanoseconds());},
      180s, "開始位置で有効な cuVSLAM 追跡・VO・地図保存サービスを確認できませんでした");
    check_sources();
    write_json(options_.run_dir / "mapping.ready", {{"tracking_sim_ns", tracking_.latest_status()}});
    RCLCPP_INFO(node_->get_logger(), "cuVSLAM の初期追跡を確認。最終周のゴールまで待ちます。");

    const auto finish_file = options_.run_dir / "lap.complete.json";
    auto sim_time = node_->now().nanoseconds();
    auto progress = Clock::now();
    while (!fs::is_regular_file(finish_file)) {
      spin();
      const auto current = node_->now().nanoseconds();
      if (current > sim_time) {
        sim_time = current;
        progress = Clock::now();
      }
      if (Clock::now() - progress > 120s) {
        throw std::runtime_error("周回中に /clock の進行が途切れました");
      }
    }
    std::ifstream stream(finish_file);
    const auto lap = Json::parse(stream);
    const auto start = read_stamp(lap, "start_sim_ns");
    const auto finish = read_stamp(lap, "finish_sim_ns");
    if (!(0 < start && start < finish)) {
      throw std::invalid_argument("Gazebo の完走時刻が不正です");
    }
    wait_until(
      [&]() {return tracking_.reached(finish);}, 60s,
      "ゴール時刻まで cuVSLAM の追跡・VO が届きませんでした");
    const auto report = tracking_.assess(start, finish);

    check_sources();
    auto request = std::make_shared<SaveMap::Request>();
    request->file_path = options_.map_dir.string();
    auto response = save_->async_send_request(request);
    wait_until(
      [&]() {return response.wait_for(0s) == std::future_status::ready;}, 180s,
      "cuVSLAM の地図保存が時間内に終了しませんでした");
    if (!response.get()->success) {
      throw std::runtime_error("cuVSLAM の save_map サービスが保存失敗を返しました");
    }
    check_sources();
    check_cancel();
    Json result = {
      {"status", "complete"}, {"tracking", report}, {"databases", map_databases(options_.map_dir)}};
    if (options_.max_map_size) {
      result["slam_max_map_size"] = *options_.max_map_size;
    }
    return result;
  }

private:
  static Stamp read_stamp(const Json & lap, const char * key)
  {
    const auto & raw = lap.at(key);
    if (!raw.is_number_integer() ||
      (raw.is_number_unsigned() && raw.get<std::uint64_t>() > static_cast<std::uint64_t>(std::numeric_limits<Stamp>::max())))
    {
      throw std::invalid_argument("Gazebo の完走時刻が不正です");
    }
    return raw.get<Stamp>();
  }

  void check_cancel() const
  {
    if (!rclcpp::ok() || fs::is_regular_file(options_.run_dir / "mapping.cancel")) {
      throw std::runtime_error("地図作成が中断されました");
    }
  }

  void check_sources() const
  {
    for (auto topic : {kOdomTopic, kStatusTopic}) {
      if (node_->count_publishers(topic) > 1) {
        throw std::runtime_error(std::string(topic) + " の発行元が複数あります");
      }
    }
  }

  void spin()
  {
    check_cancel();
    const auto wall = Clock::now();
    if (wall >= next_graph_) {
      check_sources();
      next_graph_ = wall + 1s;
    }
    executor_.spin_once(100ms);
  }

  template<typename Predicate>
  void wait_until(Predicate pred, std::chrono::seconds timeout, const char * error)
  {
    const auto deadline = Clock::now() + timeout;
    while (!pred()) {
      spin();
      if (Clock::now() > deadline) {
        throw std::runtime_error(error);
      }
    }
  }

  Options options_;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_;
  rclcpp::Subscription<SlamStatus>::SharedPtr status_;
  rclcpp::Client<SaveMap>::SharedPtr save_;
  Tracking tracking_;
  Clock::time_point next_graph_{};
};
}  // namespace

int main(int argc, char ** argv)
{
  const auto remaining = rclcpp::init_and_remove_ros_arguments(argc, argv);
  if (remaining.size() == 2 && (remaining[1] == "--help" || remaining[1] == "-h")) {
    std::cout << "使い方: gazebo_lap_map --run-dir RUN_DIR --map-dir MAP_DIR "
      "[--slam-max-map-size SIZE] [--ros-args ...]\n";
    rclcpp::shutdown();
    return 0;
  }
  int code = 0;
  fs::path directory;
  try {
    auto options = Options::parse(remaining);
    directory = options.run_dir;
    LapMap mapping(std::move(options));
    write_json(directory / "mapping.saved.json", mapping.run());
  } catch (const std::exception & error) {
    if (!directory.empty()) {
      try {
        write_json(directory / "mapping.failed.json", {{"status", "error"}, {"error", error.what()}});
      } catch (const std::exception & save_error) {
        std::cerr << save_error.what() << '\n';
      }
    }
    std::cerr << "Gazebo 地図作成に失敗しました: " << error.what() << '\n';
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
