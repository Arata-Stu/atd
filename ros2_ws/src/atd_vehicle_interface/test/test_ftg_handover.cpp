#include "../src/ftg_handover.hpp"
#include "../src/ftg_speed.hpp"

#include <cassert>

extern "C" {
void fixture_init(void);
void fixture_receiver(uint16_t, uint16_t);
void fixture_step(int, int, int);
int fixture_command(const char *);
const char * fixture_status(uint32_t);
}

using namespace atd_vehicle_interface;

namespace
{
constexpr int kRc = 172, kHost = 1811;
constexpr int64_t kMs = 1000000;

BoardSample report(int ms)
{
  std::string_view line(fixture_status(ms / 50));
  line.remove_suffix(1);
  const auto r = decode_control_report(line);
  return {r, ms * kMs, host_selected(r)};
}

void command(uint32_t seq, double throttle)
{
  auto frame = command_frame(seq, 0., throttle, true, false);
  frame.resize(frame.size() - 2);
  assert(fixture_command(frame.c_str()));
}

void check_switch(int offset)
{
  fixture_init();
  fixture_receiver(992, 992);
  FtgHandover gate;
  fixture_step(250 + offset, kRc, 1);
  const auto manual = report(250);
  assert(manual.report.path == 1);
  assert(!gate.update(manual, manual.stamp));

  // Status arrives every 50 ms. The switch pulse precedes the path change.
  fixture_step(50 - offset, kHost, 1);
  int ms = 300;
  int pending = 0;
  for (;; ms += 50) {
    assert(ms <= 450);
    const auto sample = report(ms);
    if (sample.host) {
      assert(sample.report.path == 0 && pending > 0);
      assert(gate.update(sample, sample.stamp));
      break;
    }
    if (sample.report.rc_mode >= 1700) {++pending;}
    assert(sample.report.path == 1 && !gate.update(sample, sample.stamp));
    fixture_step(50, kHost, 1);
  }

  command(1, 0.);
  fixture_step(50, kHost, 1);
  const auto neutral = report(ms + 50);
  assert(neutral.report.path == 2 && neutral.report.esc == 1500);
  assert(gate.update(neutral, neutral.stamp));
  FtgSpeed speed(1., .1);
  for (int i = 0; i < 20; ++i) {
    command(i + 2, speed.step(1., 0., .02));
    fixture_step(20, kHost, 1);
    if ((i + 1) % 5 == 0) {
      const auto active = report(ms + 50 + (i + 1) * 20);
      assert(gate.update(active, active.stamp) && active.report.path == 2);
      if (i == 19) {assert(active.report.esc == 1450);}
    }
  }
  fixture_step(20, kRc, 1);
  assert(!gate.update(report(ms + 470), (ms + 470) * kMs));
}

void check_invalidation()
{
  const BoardSample manual{{1, 1500, 1500, 1000, 1500, 1500, 6000, 0, 1, 0}, 0, false};
  auto pending = manual;
  pending.report.rc_mode = 2000;
  const BoardSample host{{3, 1500, 1500, 2000, 1500, 1500, 6000, 1, 0, 0}, 0, true};
  FtgHandover gate;
  assert(!gate.update(host, 0));
  auto begin = [&]() {
      assert(!gate.update(manual, 0));
      assert(!gate.update(pending, 50 * kMs));
    };
  begin();
  assert(!gate.update(pending, 100 * kMs));
  assert(!gate.update(host, 200 * kMs));
  auto reject = [&](std::optional<BoardSample> invalid) {
      begin();
      assert(!gate.update(invalid, 100 * kMs));
      assert(!gate.update(host, 150 * kMs));
    };
  reject(std::nullopt);
  auto invalid = pending;
  invalid.report.fault = 1;
  reject(invalid);
  invalid = pending;
  invalid.report.rc_mode = 1500;
  reject(invalid);
  invalid = pending;
  invalid.report.vbec_mv = 0;
  reject(invalid);
  invalid = host;
  invalid.report.path = 2;
  reject(invalid);
  begin();
  assert(gate.update(host, 150 * kMs));
  assert(!gate.update(pending, 200 * kMs));
  assert(!gate.update(host, 250 * kMs));
  begin();
  assert(gate.update(host, 150 * kMs));
  gate.reset();
  assert(!gate.update(host, 200 * kMs));
}
}  // namespace

int main()
{
  for (int offset = 0; offset < 50; ++offset) {check_switch(offset);}
  check_invalidation();
}
