#pragma once

#include <chrono>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>

namespace atd_recording
{
inline std::string sensor_name(
  std::string name, const std::set<std::string> & topics,
  const std::map<std::string, std::string> & camera)
{
  const auto mode = [&](const std::string & key) {
      const auto item = camera.find(key);
      return item == camera.end() ? std::string{} : item->second;
    };
  const auto video = [&](const std::string & label, const std::string & key) {
      name += '_' + label;
      const auto value = mode(key);
      static const std::regex dimensions(
        R"(\s*([1-9][0-9]{0,4})\s*[,xX]\s*([1-9][0-9]{0,4})\s*[,xX]\s*([1-9][0-9]{0,3})\s*)");
      std::smatch match;
      if (std::regex_match(value, match, dimensions)) {
        name += '-' + match[1].str() + 'x' + match[2].str() + '-' + match[3].str() + "Hz";
      }
    };
  const auto motion = [&](const std::string & label, const std::string & key) {
      name += '_' + label;
      const auto value = mode(key);
      static const std::regex frequency(R"([1-9][0-9]{0,3})");
      if (std::regex_match(value, frequency)) {name += '-' + value + "Hz";}
    };
  const bool left = topics.contains("/camera/camera/infra1/image_rect_raw");
  const bool right = topics.contains("/camera/camera/infra2/image_rect_raw");
  if (left || right) {
    video(left && right ? "ir12" : left ? "ir1" : "ir2", "depth_module.infra_profile");
  }
  if (topics.contains("/camera/camera/color/image_raw")) {
    video("rgb", "rgb_camera.color_profile");
  }
  if (topics.contains("/camera/camera/depth/image_rect_raw")) {
    video("depth", "depth_module.depth_profile");
  }
  if (topics.contains("/camera/camera/accel/sample")) {motion("accel", "accel_fps");}
  if (topics.contains("/camera/camera/gyro/sample")) {motion("gyro", "gyro_fps");}
  if (topics.contains("/camera/camera/imu")) {motion("imu", "gyro_fps");}
  if (topics.contains("/vehicle/pico/telemetry")) {name += "_pico";}
  if (topics.contains("/localization/rpm_imu/odom")) {name += "_ekf";}
  return name;
}

// The system clock may start at the Unix epoch on each offline boot.
inline std::string january_group(const std::string & boot_id, const std::string & instance)
{
  static const std::regex uuid("[0-9a-f]{8}(-[0-9a-f]{4}){3}-[0-9a-f]{12}");
  if (std::regex_match(boot_id, uuid)) {return "boot-" + boot_id.substr(24);}
  // A restricted container may not expose the kernel boot ID.
  return "session-" + instance;
}

inline std::filesystem::path next_bag_path(
  const std::filesystem::path & root, std::chrono::system_clock::time_point start,
  const std::string & name, const std::string & january_id)
{
  // Use Japan time even when the Jetson container runs in UTC.
  const auto jst = std::chrono::system_clock::to_time_t(start + std::chrono::hours(9));
  std::tm calendar{};
  if (!::gmtime_r(&jst, &calendar)) {throw std::runtime_error("cannot format bag start time");}
  auto parent = root;
  std::ostringstream day, minute;
  day << std::put_time(&calendar, "%m-%d");
  minute << std::put_time(&calendar, "%H-%M");
  if (calendar.tm_mon == 0 && calendar.tm_mday == 1) {
    static const std::regex marker("boot-[0-9a-f]{12}|session-[0-9a-f_]+");
    if (!std::regex_match(january_id, marker)) {throw std::invalid_argument("invalid January recording group");}
    day << '_' << january_id;
  }
  for (const auto & level : {day.str(), minute.str()}) {
    parent /= level;
    std::filesystem::create_directory(parent);
    if (!std::filesystem::is_directory(std::filesystem::symlink_status(parent))) {
      throw std::runtime_error("bag parent must be a regular directory: " + parent.string());
    }
  }
  // RootLock serializes managers. rosbag2 must create the final directory itself.
  auto candidate = parent / name;
  for (uint64_t index = 2; std::filesystem::exists(std::filesystem::symlink_status(candidate)); ++index) {
    std::ostringstream suffix;
    suffix << name << '_' << std::setfill('0') << std::setw(2) << index;
    candidate = parent / suffix.str();
  }
  return candidate;
}
}  // namespace atd_recording
