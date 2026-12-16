#include "../src/auto_calibration.hpp"

#include <cassert>
#include <cmath>

namespace
{
struct Board
{
  int center{}, forward{};
  int straight_us(int yaml) const {return center ? center : yaml;}
  int forward_min_us() const {return forward;}
};
struct Speed
{
  bool valid{true}, has_speeds{true}, normalized{};
  std::string calibration_run_id{"test"}, proposal_sha256 = std::string(64, 'a');
  double target_speed_mps{.5}, feedforward{900.}, calculated{850.}, estimated{};
};
void rejects(auto callable)
{
  try {
    callable();
    assert(false);
  } catch (const std::invalid_argument &) {}
}
}  // namespace

int main()
{
  using namespace atd_vehicle_interface;
  const auto defaults = throttle_minimum(YAML::Load("{}"));
  assert(defaults.filter(.030, 0.) == 0. && defaults.filter(.032, 0.) == .032);
  assert(defaults.filter(.030, .1) == 0. && defaults.filter(.032, .1) == .032);
  const auto split = throttle_minimum(YAML::Load(
    "throttle: {reference_forward_us: 1100, start_min: 0.04, sustain_min: 0.038}"));
  assert(split.filter(.038, .05) == 0. && split.filter(.038, .06) == .038);
  for (const auto * config : {"null", "{reference_forward_us: 1000, start_min: 0.03, sustain_min: 0.032}",
      "{reference_forward_us: 1000, start_min: 0.033, sustain_min: 0.032}"})
  {
    rejects([&]() {throttle_minimum(YAML::Load(std::string("throttle: ") + config));});
  }
  Speed msg;
  const auto steering = steering_calibration(YAML::Load(R"(
steering:
  - {angle_deg: -20, servo_us: 2000}
  - {angle_deg: 0, servo_us: 1510}
  - {angle_deg: 20, servo_us: 1210}
)"));
  AutoCalibration cal{steering, {{800., 1000.}, {1400., 1500.}},
    {msg.calibration_run_id, msg.proposal_sha256, {.3, .7}, {950., 850.}, -1, {}}, .1, .35};
  const Board legacy{0, 1000}, updated{1516, 1100};
  const auto [turn, throttle] = cal.commands(0., msg, .5, legacy);
  assert(std::abs(turn - .02) < 1e-10 && std::abs(throttle - .1) < 1e-10);
  const auto [corrected, shorter] = cal.commands(std::numbers::pi / 18., msg, .5, updated);
  assert(std::abs(corrected - (1366. - 1500.) / 500.) < 1e-10);
  assert(std::abs(shorter - .125) < 1e-10);
  rejects([&]() {cal.commands(steering.x.front(), msg, .5, updated);});
  rejects([&]() {cal.commands(0., msg, .5, Board{1516, 1460});});
  cal.minimum = {.12, .1};
  assert(cal.commands(0., msg, .5, legacy).second == 0.);
  msg.estimated = .1;
  assert(cal.commands(0., msg, .5, legacy).second == .1);
  cal.table.throttle = {.1, .3};
  cal.throttle = {};
  rejects([&]() {cal.commands(0., msg, .5, legacy);});
  msg.normalized = true;
  msg.feedforward = .2;
  msg.calculated = .3;
  for (const auto & board : {legacy, updated}) {
    assert(std::abs(cal.commands(0., msg, .5, board).second - .2) < 1e-10);
  }
  cal.minimum = {.22, .2};
  msg.estimated = 0.;
  assert(cal.commands(0., msg, .5, legacy).second == 0.);
  msg.feedforward = .21;
  rejects([&]() {cal.commands(0., msg, .5, updated);});
}
