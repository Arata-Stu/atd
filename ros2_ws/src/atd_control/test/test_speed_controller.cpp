#include <cmath>

#include "atd_control/speed_controller.hpp"

int main()
{
  using atd_control::SpeedPID;
  using atd_control::SpeedTable;
  const auto doc = nlohmann::json{
    {"schema", "atd.throttle_feedforward.v1"}, {"input_unit", "m/s"},
    {"output_unit", "sbus_raw_ch2"}, {"usable", true}, {"direction", "decreasing"},
    {"interpolation", "linear"}, {"extrapolation", "none"}, {"run_id", "low-speed"},
    {"proposal_sha256", std::string(64, 'a')}, {"speed_min_mps", .2}, {"speed_max_mps", .8},
    {"points", {{{"speed_mps", .2}, {"throttle_raw", 950}}, {{"speed_mps", .8}, {"throttle_raw", 830}}}}};
  const auto table = SpeedTable::from_json(doc);
  if (table.interpolate(1.) || table.bounds(.1)) {return 1;}
  auto normalized_doc = doc;
  normalized_doc["schema"] = "atd.throttle_feedforward.v2";
  normalized_doc["output_unit"] = "normalized_throttle";
  normalized_doc["points"][0]["throttle"] = .05;
  normalized_doc["points"][1]["throttle"] = .17;
  const auto normalized = SpeedTable::from_json(normalized_doc);
  SpeedPID normalized_pid;
  normalized_pid.limit = .65;
  const auto command = normalized_pid.update(normalized, 1, .5, .25);
  if (!normalized.normalized() || normalized == table || std::abs(command.feedforward - .11) > 1e-9 ||
    std::abs(command.p - .01) > 1e-9 || std::abs(command.output - .12) > 1e-9 ||
    std::abs(normalized.raw_for(command.output) - 880.) > 1e-9) {return 10;}
  const auto capped_cmd = normalized_pid.update(normalized, 100'000'001, .65, 0.);
  if (!capped_cmd.saturated || !capped_cmd.forward_output_limited || capped_cmd.i != 0. ||
    std::abs(capped_cmd.output - .14) > 1e-9) {return 11;}
  for (const auto invalid : {-.1, 0., .05, 1.01}) {
    normalized_doc["points"][1]["throttle"] = invalid;
    try {
      SpeedTable::from_json(normalized_doc);
      return 12;
    } catch (const std::invalid_argument &) {}
  }
  for (const int direction : {-1, 1}) {
    SpeedTable signed_table = table;
    signed_table.direction = direction;
    if (direction > 0) {std::reverse(signed_table.raw.begin(), signed_table.raw.end());}
    SpeedPID controller;
    controller.limit = .5;
    controller.gains = {40., 0., 0.};
    const auto capped = controller.update(signed_table, 1, .5, .3);
    const auto equal = controller.update(signed_table, 2, .5, .5);
    const auto low = controller.update(signed_table, 3, .2, .5);
    if (!capped.forward_output_limited || equal.saturated || equal.forward_output_limited ||
      !low.saturated || low.forward_output_limited) {return 9;}
  }
  SpeedPID pid;
  pid.limit = 10.;
  pid.validate();
  if (pid.limit_target(11.) != 10.) {return 7;}
  pid.limit = 10.01;
  try {
    pid.validate();
    return 8;
  } catch (const std::invalid_argument &) {}
  pid.limit = .5;
  const auto first = pid.update(table, 1'000'000'000, pid.limit_target(1.5), .25);
  if (std::abs(first.feedforward - 890.) > 1e-9 || first.p != -10. ||
    std::abs(first.output - 890.) > 1e-9 || !first.saturated)
  {
    return 2;
  }
  pid.previous.reset();
  const auto stopped = pid.update(table, 1'100'000'000, .3, -.005);
  if (stopped.p != -12.) {return 3;}
  const auto tracking = pid.update(table, 1'200'000'000, .3, .02);
  if (tracking.i == 0.) {return 4;}
  SpeedPID revised;
  revised.limit = .4;
  revised.gains[0] = 2.;
  pid = revised;
  const auto target = pid.limit_target(.5);
  const auto fresh = pid.update(table, 1'300'000'000, target, .25);
  if (target != .4 || fresh.i != 0. || fresh.d != 0. || std::abs(fresh.p + .3) > 1e-9) {
    return 5;
  }
  try {
    pid.update(table, 1'400'000'000, .3, -.06);
  } catch (const std::invalid_argument &) {return 0;}
  return 6;
}
