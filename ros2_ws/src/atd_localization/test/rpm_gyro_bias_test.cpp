#include "../src/rpm_gyro_bias.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace
{
using atd_localization::StartupGyroBias;
using atd_localization::BodyGyro;

void require(bool ok, const char * message)
{
  if (!ok) {throw std::runtime_error(message);}
}

constexpr int64_t tick = 10'000'000;
constexpr double z = -.0037;
bool feed(StartupGyroBias & bias, int n, bool still = true, double rate = z,
          double vibration = 0., int samples = 4)
{
  const int64_t start = n * tick;
  // Include the two neighbouring samples. Never count outside [start,end).
  std::deque<BodyGyro> gyro{{start - 1, Eigen::Vector3d::Ones()}};
  for (int j = 0; j < samples; ++j) {
    gyro.push_back({start + j * tick / samples, {j % 2 ? vibration : -vibration, 0., rate}});
  }
  gyro.push_back({start + tick, Eigen::Vector3d::Ones()});
  return bias.observe(start, start + tick, still, gyro);
}
}  // namespace

int main()
{
  StartupGyroBias bias;
  for (int i = 1; i < 200; ++i) {
    require(!feed(bias, i, i != 100), "a wheel edge must restart the stationary window");
  }
  require(feed(bias, 200) && bias.value() && std::abs(*bias.value() - z) < 1e-12,
          "expected signed body Z mean after one second");
  bias.reset_window();
  for (int i = 201; i <= 310; ++i) {
    require(!feed(bias, i, true, .005) && std::abs(*bias.value() - z) < 1e-12,
            "calibration must remain frozen across stops and EKF segment resets");
  }
  StartupGyroBias rotating, noisy, sparse, peak, gap;
  for (int i = 1; i <= 100; ++i) {
    require(!feed(rotating, i, true, -.025), "steady rotation accepted");
    require(!feed(noisy, i, true, z, .012), "non-Z vibration accepted");
    require(!feed(sparse, i, true, z, 0., i % 2), "too few samples accepted");
    require(!feed(peak, i, true, i == 30 ? .055 : z), "isolated spike accepted");
    require(!feed(gap, i + (i > 50 ? 4 : 0)), "unobserved time counted");
  }
  StartupGyroBias zero;
  for (int i = 1; i <= 100; ++i) {feed(zero, i, true, 0.);}
  require(zero.value() && *zero.value() == 0., "zero is a valid bias");
  return 0;
}
