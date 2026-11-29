#include "atd_esc_trials/stop_evidence.hpp"

int main()
{
  atd_esc_trials::StopEvidence check;
  check.begin(10'000'000'000);
  auto push = [&](int tick, double speed = .01, std::uint64_t epoch = 1,
      const std::string & state = "tracking") {
      auto stamp = 10'000'000'000 + tick * std::int64_t{100'000'000};
      return check.observe(stamp, stamp, stamp, state, "s", epoch, "m", speed, .01);
    };
  if (push(0) || push(1) || push(2, .01, 1, "lost") || push(3) ||
    push(4, 1.) || push(5) || push(6, .01, 2) || push(7, .01, 2) || push(7, .01, 2))
  {
    return 1;
  }
  for (int tick = 12; tick < 17; ++tick) {
    if (push(tick, .01, 2)) {
      return 2;
    }
  }
  if (!push(17, .01, 2) ||
    check.observe(11'700'000'000, 20'000'000'000, 20'000'000'000, "tracking", "s", 2, "m", .01, .01))
  {
    return 3;
  }
  check.begin(20'000'000'000);
  return push(99) ? 4 : 0;
}
