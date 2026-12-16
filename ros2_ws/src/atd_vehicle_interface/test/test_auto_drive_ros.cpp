#include "../src/auto_drive_node.hpp"

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <thread>
#include <unistd.h>

#include "atd_interfaces/msg/planning_status.hpp"

namespace
{
using namespace std::chrono_literals;
using namespace atd_vehicle_interface;
namespace fs = std::filesystem;

void require(bool condition, const char * what)
{
  if (!condition) {throw std::runtime_error(what);}
}

struct MockBoard
{
  static inline bool host{}, armed{}, braking_used{};
  static inline int drives{}, disarms{}, brakes{};
  static inline double turn{}, throttle{};
  std::optional<BoardSample> sample;
  const std::string id{"1234567890abcdef"};

  MockBoard(double, double) {}
  int straight_us(int yaml_center) const {return yaml_center;}
  int forward_min_us() const {return 1000;}
  void open(const std::string &, const std::string &) {}
  void close() {disarm(); sample.reset();}
  const std::string & serial() const {return id;}
  bool braking() const {return braking_used;}
  const std::optional<BoardSample> & latest_report() const {return sample;}
  std::optional<BoardCommand> latest_command(int64_t, int64_t) const {return std::nullopt;}
  std::optional<BoardSample> poll()
  {
    sample = BoardSample{{1, 1500, 1500, host ? 1900U : 1100U, 1500, 1500, 6000,
      host ? 1U : 0U, host ? armed ? 2U : 0U : 1U, 0}, wall_ns(), host};
    return sample;
  }
  bool arm() {armed = true; return true;}
  bool drive(double s, double t) {++drives; turn = s; throttle = t; return true;}
  bool drive_manual(double s, double t) {return drive(s, t);}
  void disarm() {++disarms; armed = braking_used = false;}
  void stop_forward() {++brakes; braking_used = true;}
};

struct Assets
{
  fs::path root = fs::temp_directory_path() / ("atd-auto-drive-test-" + std::to_string(getpid()));

  Assets()
  {
    if (!fs::create_directory(root)) {throw std::runtime_error("auto drive test path already exists");}
    std::ofstream(root / "calibration.yaml") << R"(
schema: atd.auto_drive.v1
steering:
- {angle_deg: -28., servo_us: 1100}
- {angle_deg: 0., servo_us: 1500}
- {angle_deg: 28., servo_us: 1900}
forward_throttle:
- {ch2_raw: 1024, esc_us: 1500}
- {ch2_raw: 1400, esc_us: 1400}
brake_level: 0.1
brake_hold_s: 0.2
)";
    std::ofstream(root / "feedforward.json") << nlohmann::json{
      {"schema", "atd.throttle_feedforward.v1"}, {"input_unit", "m/s"},
      {"output_unit", "sbus_raw_ch2"}, {"usable", true}, {"direction", "increasing"},
      {"interpolation", "linear"}, {"extrapolation", "none"}, {"run_id", "test"},
      {"proposal_sha256", std::string(64, '1')}, {"speed_min_mps", .2}, {"speed_max_mps", .7},
      {"points", {{{"speed_mps", .2}, {"throttle_raw", 1100}}, {{"speed_mps", .7}, {"throttle_raw", 1300}}}}};
    fs::create_directories(root / "maps/test/hdmap");
    nlohmann::json line{{"points", {{0., 0.}, {1., 0.}}},
      {"profile", {{0., 0., 0., 0., 0., .6, 0.}, {1., 1., 0., 0., 0., .6, 0.}}}};
    std::ofstream(root / "maps/test/hdmap/map.json") << nlohmann::json{
      {"id", "test"}, {"frame", "map"}, {"closed", false},
      {"source", {{"kind", "nvidia_offline"}, {"metadata_sha256", std::string(64, 'c')},
        {"bag", "lap"}, {"mapping_options", {{"ground_constraint", true}}},
        {"inputs", {{"left_image", "/left/image"}, {"right_image", "/right/image"},
          {"left_info", "/left/info"}, {"right_info", "/right/info"}, {"base_frame", "base_link"},
          {"left_frame", "left"}, {"right_frame", "right"}}}}},
      {"lines", {{"raceline", line}, {"centerline", line}}}};
    std::ofstream(root / "maps/test/vgl.json") << nlohmann::json{
      {"status", "complete"}, {"bundle_sha256", std::string(64, 'd')},
      {"input_shape", {1, 3, 480, 640}}, {"cuvslam_sha256", {{"test.mdb", std::string(64, 'e')}}}};
  }

  ~Assets()
  {
    std::error_code error;
    fs::remove_all(root, error);
  }

  rclcpp::NodeOptions options(bool tuning = false) const
  {
    return rclcpp::NodeOptions().parameter_overrides({
      rclcpp::Parameter("map_id", "test"), rclcpp::Parameter("drive_tuning", tuning),
      rclcpp::Parameter("auto_calibration_path", (root / "calibration.yaml").string()),
      rclcpp::Parameter("feedforward_path", (root / "feedforward.json").string()),
      rclcpp::Parameter("results_root", root.string())});
  }
};

template<typename Message>
void fill(Message & msg)
{
  msg.header.frame_id = "map";
  msg.map_id = "test";
  msg.map_sha256 = std::string(64, 'a');
  msg.hdmap_sha256 = std::string(64, 'b');
  msg.session_id = "live";
  msg.epoch = 1;
}

void test_tracking_loss_and_source_change(const Assets & assets)
{
  auto driver = std::make_shared<AutoDrive<MockBoard>>(assets.options());
  auto localizer = std::make_shared<rclcpp::Node>("atd_localization_monitor");
  auto control = std::make_shared<rclcpp::Node>("atd_control");
  auto speed_control = std::make_shared<rclcpp::Node>("atd_speed_control");
  auto planner = std::make_shared<rclcpp::Node>("atd_planning");
  auto replay = std::make_shared<rclcpp::Node>("rosbag2_player");
  auto loc_pub = localizer->create_publisher<atd_interfaces::msg::LocalizationStatus>("/localization/status", 10);
  auto steer_pub = control->create_publisher<atd_interfaces::msg::ControlStatus>("/control/status", 10);
  auto speed_pub = speed_control->create_publisher<atd_interfaces::msg::SpeedControlStatus>("/control/speed_status", 10);
  auto plan_pub = planner->create_publisher<atd_interfaces::msg::PlanningStatus>("/planning/status", 10);
  nlohmann::json observed;
  auto output = localizer->create_subscription<std_msgs::msg::String>("/vehicle/auto_drive/status", 10,
    [&](std_msgs::msg::String::ConstSharedPtr msg) {observed = nlohmann::json::parse(msg->data);});
  atd_interfaces::msg::LocalizationStatus loc;
  atd_interfaces::msg::ControlStatus steering;
  atd_interfaces::msg::SpeedControlStatus speed;
  fill(loc);
  fill(steering);
  fill(speed);
  loc.state = "tracking";
  loc.speed_mps = .01;
  steering.valid = speed.valid = speed.has_speeds = steering.has_steering = true;
  steering.line = speed.line = "raceline";
  steering.validity_s = speed.validity_s = .25;
  steering.controller = "pure_pursuit";
  steering.steering_rad = .15;
  speed.target_speed_mps = .3;
  speed.estimated_speed_mps = .01;
  speed.feedforward_raw = 1140.;
  speed.calculated_raw = 1140.;
  speed.calibration_run_id = "test";
  speed.proposal_sha256 = std::string(64, '1');
  rclcpp::executors::SingleThreadedExecutor executor;
  for (const auto & node : {localizer, control, speed_control, planner, replay}) {executor.add_node(node);}
  executor.add_node(driver);

  const auto emit = [&]() {
    loc.header.stamp = steering.header.stamp = speed.header.stamp = driver->now();
    loc_pub->publish(loc);
    steer_pub->publish(steering);
    speed_pub->publish(speed);
  };
  const auto wait = [&](const auto & condition, bool samples = true) {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    auto next = std::chrono::steady_clock::now();
    while (!condition() && std::chrono::steady_clock::now() < deadline) {
      if (samples && std::chrono::steady_clock::now() >= next) {
        emit();
        next += 30ms;
      }
      executor.spin_some();
      std::this_thread::sleep_for(2ms);
    }
    require(condition(), "auto drive graph test timed out");
  };

  wait([&]() {return observed.is_object() && observed.at("state") == "propo" &&
      loc_pub->get_subscription_count() == 1 && steer_pub->get_subscription_count() == 1 &&
      speed_pub->get_subscription_count() == 1;});
  MockBoard::host = true;
  wait([&]() {return MockBoard::drives > 0 && observed.at("active") == true;});
  require(MockBoard::turn > 0. && MockBoard::throttle > 0., "invalid drive output");
  steering.steering_rad = .25;
  const auto earlier = MockBoard::turn;
  emit();
  wait([&]() {return MockBoard::turn > earlier;}, false);
  loc.speed_mps = speed.estimated_speed_mps = .2;
  wait([&]() {return observed.is_object() && observed.at("speed").is_object() &&
      observed.at("speed").at("estimated_mps") == .2;});
  loc.state = "lost";
  wait([&]() {return MockBoard::brakes == 1 && observed.at("active") == false;});
  const auto drives = MockBoard::drives;
  loc.state = "tracking";
  auto restart = std::chrono::steady_clock::now() + 250ms;
  wait([&]() {return std::chrono::steady_clock::now() >= restart;});
  require(MockBoard::drives == drives, "Auto drive recovered without CH3 rearming");
  MockBoard::host = MockBoard::armed = MockBoard::braking_used = false;
  loc.speed_mps = speed.estimated_speed_mps = .01;
  wait([&]() {return observed.at("state") == "propo";});
  MockBoard::host = true;
  wait([&]() {return observed.at("active") == true;});
  auto conflict = replay->create_publisher<atd_interfaces::msg::PlanningStatus>("/planning/status", 10);
  wait([&]() {return MockBoard::disarms > 0 && observed.at("active") == false;});
}

void test_atomic_tuning(const Assets & assets)
{
  auto driver = std::make_shared<AutoDrive<MockBoard>>(assets.options(true));
  const auto lines = driver->get_parameter("available_lines").as_string_array();
  require(lines == std::vector<std::string>({"raceline", "centerline"}), "available lines differ");
  require(driver->describe_parameter("launch_speed_cap_mps").read_only, "initial cap is mutable");
  require(driver->get_parameter("launch_speed_cap_mps").as_double() == .5, "initial cap differs");
  const rclcpp::Parameter line("line", "centerline");
  require(driver->describe_parameter("drive_session").read_only, "drive session is mutable");
  const auto bad_edit = driver->set_parameters_atomically({line, rclcpp::Parameter("live_line", "{}")});
  require(!bad_edit.successful && driver->get_parameter("line").as_string() == "raceline" &&
    driver->get_parameter("live_line").as_string().empty(), "invalid edit replaced the original line");
  const auto invalid = driver->set_parameters_atomically({line, rclcpp::Parameter("max_lookahead_m", 20.)});
  require(!invalid.successful && driver->get_parameter("line").as_string() == "raceline", "bad tuning was applied");
  const auto good = driver->set_parameters_atomically({line, rclcpp::Parameter("max_speed_mps", .4)});
  require(good.successful && driver->get_parameter("line").as_string() == "centerline" &&
    driver->get_parameter("max_speed_mps").as_double() == .4, "valid tuning was rejected");
}
}  // namespace

int main(int argc, char ** argv)
{
  const auto domain = std::to_string(65 + getpid() % 20);
  setenv("ROS_DOMAIN_ID", domain.c_str(), 1);
  rclcpp::init(argc, argv);
  const Assets assets;
  test_tracking_loss_and_source_change(assets);
  test_atomic_tuning(assets);
  rclcpp::shutdown();
}
