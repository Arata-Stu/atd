#ifndef ATD_BRINGUP_GAZEBO_LOG_ROWS_HPP_
#define ATD_BRINGUP_GAZEBO_LOG_ROWS_HPP_

#include <cmath>
#include <cstdint>
#include <string>
#include "atd_interfaces/msg/localization_status.hpp"
#include "isaac_ros_visual_slam_interfaces/msg/visual_slam_status.hpp"
#include "nlohmann/json.hpp"

namespace atd_bringup::gazebo_log
{
using Json = nlohmann::json;
using Localization = atd_interfaces::msg::LocalizationStatus;
using Slam = isaac_ros_visual_slam_interfaces::msg::VisualSlamStatus;

inline int64_t stamp_ns(const builtin_interfaces::msg::Time & time)
{
  return int64_t{time.sec} * 1'000'000'000 + time.nanosec;
}

inline double norm(const geometry_msgs::msg::Quaternion & q)
{
  return std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
}

inline bool finite(const geometry_msgs::msg::Point & p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

inline Json duration(double value)
{
  return std::isfinite(value) && value >= 0. ? Json(value) : Json(nullptr);
}

inline Json vslam_row(const Slam & msg)
{
  return {{"image_stamp_ns", stamp_ns(msg.header.stamp)}, {"vo_state", msg.vo_state},
    {"track_execution_time_s", duration(msg.track_execution_time)},
    {"node_callback_execution_time_s", duration(msg.node_callback_execution_time)}};
}

inline Json localization_row(const Localization & msg, int64_t received, const Json & reference)
{
  const auto stamp = stamp_ns(msg.header.stamp);
  Json row = {
    {"header_stamp_ns", stamp}, {"received_sim_ns", received}, {"image_stamp_ns", nullptr},
    {"state", msg.state}, {"reason", msg.reason}, {"session_id", msg.session_id}, {"epoch", msg.epoch}};
  const auto & p = msg.pose.position;
  const auto & q = msg.pose.orientation;
  const auto qnorm = norm(q);
  std::string invalid;
  if (msg.header.frame_id != reference.at("frame").get_ref<const std::string &>() ||
    msg.session_id.empty() || msg.map_id != reference.at("map_id").get_ref<const std::string &>() ||
    msg.map_sha256 != reference.at("map_sha256").get_ref<const std::string &>() ||
    msg.hdmap_sha256 != reference.at("hdmap_sha256").get_ref<const std::string &>())
  {
    invalid = "自己位置の地図・座標系・セッションが一致しません";
  } else if (msg.state == "tracking") {
    if (!std::isfinite(qnorm)) {
      invalid = "車体姿勢に非有限値があります";
    } else if (std::abs(qnorm - 1.) > .01) {
      invalid = "車体姿勢のクォータニオンが正規化されていません";
    } else if (stamp <= 0 || !finite(p) || !std::isfinite(msg.speed_mps)) {
      invalid = "追跡中の観測時刻・姿勢・速度が不正です";
    } else {
      const auto x = q.x / qnorm, y = q.y / qnorm, z = q.z / qnorm, w = q.w / qnorm;
      row.update({
        {"image_stamp_ns", stamp}, {"x_m", p.x}, {"y_m", p.y}, {"z_m", p.z},
        {"orientation_xyzw", {q.x, q.y, q.z, q.w}},
        {"yaw_rad", std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))},
        {"estimated_speed_mps", msg.speed_mps}});
    }
  }
  if (!invalid.empty()) {
    row["state"] = "invalid";
    row["reason"] = invalid;
  }
  return row;
}

}  // namespace atd_bringup::gazebo_log
#endif
