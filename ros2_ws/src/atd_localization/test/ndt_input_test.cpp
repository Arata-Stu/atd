#include "../src/ndt_input.hpp"

#include <cmath>
#include <iostream>

namespace
{
using atd_localization::ndt::OdomIndex;
using atd_localization::ndt::project_depth;

void check(bool condition, const char * reason)
{
  if (!condition) {throw std::runtime_error(reason);}
}

template<typename F>
void rejected(F test, const char * reason)
{
  try {test();} catch (const std::invalid_argument &) {return;}
  throw std::runtime_error(reason);
}

nav_msgs::msg::Odometry odom(uint32_t ns, const char * frame, double x, double yaw)
{
  nav_msgs::msg::Odometry message;
  message.header.stamp.sec = 1;
  message.header.stamp.nanosec = ns;
  message.header.frame_id = frame;
  message.child_frame_id = "base_link";
  message.pose.pose.position.x = x;
  message.pose.pose.orientation.w = std::cos(yaw / 2.);
  message.pose.pose.orientation.z = std::sin(yaw / 2.);
  return message;
}

void test_depth()
{
  sensor_msgs::msg::Image depth;
  depth.header.frame_id = "camera_depth_optical_frame";
  depth.header.stamp.sec = 1;
  depth.width = 2;
  depth.height = 2;
  depth.step = 6;
  depth.encoding = "16UC1";
  depth.is_bigendian = true;
  const std::vector<uint8_t> contents{0x03, 0xe8, 0x00, 0x00, 0xff, 0xff,
                                       0x03, 0xe8, 0x07, 0xd0, 0xff, 0xff};
  depth.data.resize(contents.size());
  std::copy(contents.begin(), contents.end(), depth.data.data());
  sensor_msgs::msg::CameraInfo info;
  info.header = depth.header;
  info.width = 2;
  info.height = 2;
  info.p = {2., 0., 0., 0., 0., 2., 0., 0., 0., 0., 1., 0.};
  Eigen::Matrix4f tf = Eigen::Matrix4f::Identity();
  tf(0, 3) = 1.f;
  const auto projected = project_depth(depth, info, tf, .1, 3., .1, 100);
  check(projected.valid_pixels == 3 && projected.cloud->size() == 3, "padded Depth row or invalid zero pixel");
  check(std::any_of(projected.cloud->begin(), projected.cloud->end(), [](const auto & point) {
    return (point.getVector3fMap() - Eigen::Vector3f(2.f, 1.f, 2.f)).norm() < 1e-5f;
  }), "16UC1 scale, endianness or transform is wrong");
  const auto capped = project_depth(depth, info, tf, .1, 3., .1, 2);
  check(capped.valid_pixels == 3 && capped.cloud->size() == 2, "point cap must preserve input count");

  const uint8_t packed[] = {0x00, 0x00, 0xc0, 0x3f};
  check(atd_localization::ndt::read_depth_metres(packed, false, false) == 1.5f, "32FC1 endianness is wrong");
  info.header.stamp.sec = 2;
  rejected([&] {project_depth(depth, info, tf, .1, 3., .1, 2);}, "future calibration was accepted");
  info.header.stamp.sec = 1;
  depth.data.resize(contents.size() - 1);
  rejected([&] {project_depth(depth, info, tf, .1, 3., .1, 2);}, "truncated image was accepted");
}

void test_odom()
{
  OdomIndex poses;
  check(poses.add(odom(20, "rpm_1", 4., -3.1)), "valid odometry rejected");
  check(poses.add(odom(0, "rpm_1", 2., 3.1)), "valid odometry rejected");
  check(poses.add(odom(30, "rpm_2", 10., 0.)), "valid epoch rejected");
  check(poses.add(odom(30, "rpm_2", 10., 0.)), "valid duplicate rejected");
  poses.finish();
  const auto mid = poses.at(1'000'000'010, 20);
  check(mid && mid->frame == "rpm_1" && mid->odom_from_base(0, 3) == 3.f, "timestamp interpolation failed");
  check(mid->odom_from_base(0, 0) < -.999f, "rotation followed the long arc");
  check(!poses.at(1'000'000'010, 19), "interpolation crossed a gap");
  check(!poses.at(1'000'000'025, 20), "interpolation crossed an odometry reset");
  check(!poses.at(999'999'999, 20) && !poses.at(1'000'000'031, 20), "odometry was extrapolated");

  OdomIndex offline;
  check(offline.add(1'796'803'407'123'456'789, "offline_odom", Eigen::Vector3d(0., 0., .1),
    Eigen::Quaterniond::Identity()), "offline TUM pose rejected");
  check(offline.add(1'796'803'407'143'456'789, "offline_odom", Eigen::Vector3d(.2, 0., .2),
    Eigen::Quaterniond::Identity()), "offline TUM pose rejected");
  offline.finish();
  const auto prior = offline.at(1'796'803'407'133'456'789, 20'000'000);
  check(prior && std::abs(prior->odom_from_base(2, 3) - .15f) < 1e-6f,
    "offline prior lost height or nanosecond timing");

  OdomIndex conflicting;
  conflicting.add(odom(30, "rpm_2", 10., 0.));
  conflicting.add(odom(30, "rpm_2", 11., 0.));
  rejected([&] {conflicting.finish();}, "duplicate time with inconsistent pose was accepted");
}
}  // namespace

int main()
{
  try {
    test_depth();
    test_odom();
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
