#include "../src/ftg_speed.hpp"

#include <cassert>
#include <limits>

int main()
{
  atd_vehicle_interface::FtgSpeed speed(.3, .101);
  assert(speed.target(.5) == .3);
  assert(speed.target(.2) == .2);
  assert(speed.overspeed(.5));
  const auto first = speed.step(.3, 0., .02);
  assert(first == 0.);
  for (int tick = 1; tick < 6; ++tick) {assert(speed.step(.3, 0., .02) == 0.);}
  assert(speed.step(.3, 0., .02) == .032);
  try {
    atd_vehicle_interface::FtgSpeed invalid(.3, .03);
    assert(false);
  } catch (const std::invalid_argument &) {}
  atd_vehicle_interface::FtgSpeed split(.3, .04, {.04, .03});
  for (int tick = 0; tick < 6; ++tick) {assert(split.step(.3, 0., .02) == 0.);}
  assert(split.step(.3, .06, .02) == .03);
  assert(split.step(.3, .05, .02) == 0.);
  split.reset();
  assert(split.step(.3, .06, .02) == 0.);
  for (int tick = 0; tick < 500; ++tick) {
    const auto output = speed.step(.3, .05, .02);
    assert(output >= .032 && output <= .1);
  }
  assert(speed.step(.15, .3, .02) == 0.);
  assert(speed.step(.3, 0., .02) == first);
  assert(speed.step(0., .1, .02) == 0.);
  assert(speed.step(.3, std::numeric_limits<double>::quiet_NaN(), .02) == 0.);

  // Simulated first-order response with deadband. No FF calibration is supplied.
  atd_vehicle_interface::FtgSpeed tracking(.3, .2);
  double actual = 0.;
  for (int tick = 0; tick < 750; ++tick) {
    const auto output = tracking.step(.3, actual, .02);
    actual += .02 * (4. * std::max(0., output - .03) - actual) / .3;
  }
  assert(std::abs(actual - .3) < .02);
}
