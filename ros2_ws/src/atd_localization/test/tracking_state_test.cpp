#include <array>
#include <iostream>
#include <stdexcept>

#include "../src/tracking_state.hpp"

namespace
{
using atd_localization::RigidPose;
using atd_localization::TrackingState;
constexpr int64_t start = 1000000000;
const RigidPose identity{{0., 0., 0.}, {0., 0., 0., 1.}};

void expect(bool condition, const char * message)
{
  if (!condition) {throw std::runtime_error(message);}
}

void coherent_observation(bool vgl)
{
  TrackingState state(1., false, vgl ? "vgl" : "cuvslam");
  state.clock(start);
  state.camera(0, start, 0., true);
  state.camera(1, start, 0., true);
  expect(state.next_status(0., false)->state == "waiting_hint", "initial hints");
  state.hint(start);
  expect(state.next_status(0., false)->state == "localizing", "await registration");
  const auto stamp = start + 1;
  const RigidPose map{{0., 3., 0.}, identity.xyzw};
  const RigidPose vo{{2., 0., 0.}, identity.xyzw};
  state.transform(vgl ? start : stamp, 0., map);
  state.odometry(stamp, 0., vo, -.5, .1);
  state.diagnostic(stamp, 0., vgl ? "No" : "Yes", true);
  const auto observed = state.next_status(.1, false);
  expect(observed && observed->state == "tracking" && observed->observation, "tracking sample");
  const auto & sample = *observed->observation;
  expect(sample.stamp == stamp && sample.pose.xyz == std::array<double, 3>{2., 3., 0.},
    "map transform and stamp");
  expect(sample.speed == -.5 && sample.yaw_rate == .1, "signed body velocity");
  expect(!state.next_status(.2, true), "do not repeat an observation on a heartbeat");
  state.diagnostic(stamp + 1, .2, "Yes", false);
  expect(state.next_status(.2, false)->state == "lost" && state.epoch() == 1, "loss increments epoch");
  state.clock(start - 1);
  expect(state.next_status(.3, true)->state == "waiting_hint" && state.epoch() == 2, "clock rewind");
}

void realsense_camera_info()
{
  using atd_localization::camera_info_frame_matches;
  const std::array<std::string, 2> topics{
    "/camera/camera/infra1/camera_info", "/camera/camera/infra2/camera_info"};
  const std::array<std::string, 2> frames{"left", "right"};
  expect(camera_info_frame_matches(0, topics, frames, "left", 0.), "left frame");
  expect(camera_info_frame_matches(1, topics, frames, "right", 0.), "explicit right frame");
  expect(camera_info_frame_matches(1, topics, frames, "left", -34.), "RealSense right projection");
  expect(!camera_info_frame_matches(1, topics, frames, "left", 0.), "left frame without stereo baseline");
  expect(!camera_info_frame_matches(1, topics, frames, "left", 34.), "reversed baseline");
  auto other = topics;
  other[1] = "/another/right/camera_info";
  expect(!camera_info_frame_matches(1, other, frames, "left", -34.), "camera convention applies only to RealSense topics");
}

void source_conflict()
{
  TrackingState state(1., false, "cuvslam");
  expect(state.source("VO", std::array<uint8_t, 2>{1, 0}), "initial publisher");
  expect(!state.source("VO", std::array<uint8_t, 2>{0, 1}), "conflicting publisher");
  expect(state.next_status(0., true)->state == "lost", "fail closed on publisher replacement");
}
}  // namespace

int main()
{
  try {
    coherent_observation(false);
    coherent_observation(true);
    source_conflict();
    realsense_camera_info();
  } catch (const std::exception & error) {
    std::cerr << error.what() << "\n";
    return 1;
  }
  return 0;
}
