#include <limits>
#include "../src/gazebo_log_rows.hpp"

int main()
{
  using namespace atd_bringup::gazebo_log;
  const Json reference = {
    {"frame", "map"}, {"map_id", "odaiba"}, {"map_sha256", "map-hash"}, {"hdmap_sha256", "hdmap-hash"}};
  Localization msg;
  msg.header.frame_id = "map";
  msg.header.stamp.sec = 15;
  msg.session_id = "localize";
  msg.epoch = 1;
  msg.state = "tracking";
  msg.map_id = "odaiba";
  msg.map_sha256 = "map-hash";
  msg.hdmap_sha256 = "hdmap-hash";
  msg.pose.position.y = 2.;
  msg.pose.orientation.w = 1.;
  const auto row = localization_row(msg, 15'050'000'000, reference);
  if (row.at("image_stamp_ns") != 15'000'000'000 || row.at("received_sim_ns") != 15'050'000'000 ||
    row.at("y_m") != 2. || row.at("orientation_xyzw") != Json::array({0., 0., 0., 1.}))
  {
    return 1;
  }
  auto wrong_map = reference;
  wrong_map["hdmap_sha256"] = "wrong";
  if (localization_row(msg, 15'000'000'000, wrong_map).at("state") != "invalid") {
    return 2;
  }
  msg.state = "lost";
  const auto lost = localization_row(msg, 15'050'000'000, reference);
  if (!lost.at("image_stamp_ns").is_null() || lost.contains("x_m") ||
    lost.at("header_stamp_ns") != 15'000'000'000)
  {
    return 3;
  }
  Slam slam;
  slam.header.stamp = msg.header.stamp;
  slam.vo_state = 2;
  slam.track_execution_time = .002;
  slam.node_callback_execution_time = std::numeric_limits<double>::quiet_NaN();
  const auto timing = vslam_row(slam);
  return timing.at("vo_state") == 2 && timing.at("node_callback_execution_time_s").is_null() &&
         timing.at("image_stamp_ns") == 15'000'000'000 ? 0 : 4;
}
