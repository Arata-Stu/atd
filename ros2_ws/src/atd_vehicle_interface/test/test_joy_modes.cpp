#include "../src/joy_modes.hpp"

#include <cassert>

using namespace atd_vehicle_interface;

namespace
{
struct Calibration
{
  std::pair<double, double> commands(double steering, const auto &, double, const auto &) const
  {
    return {steering, .2};
  }
};

struct Board
{
  bool host{}, armed{};
  int automatic_drives{}, manual_drives{}, disarms{};
  double throttle{};
  bool braking() const {return false;}
  std::optional<BoardSample> sample(int64_t now) const
  {
    ControlReport report;
    report.selector = host ? 1 : 0;
    report.rc_mode = host ? 1900 : 1100;
    report.path = host ? armed ? 2 : 0 : 1;
    report.servo = report.esc = 1500;
    return BoardSample{report, now, host};
  }
  bool arm() {armed = true; return true;}
  void disarm() {armed = false; throttle = 0.; ++disarms;}
  void stop_forward() {disarm();}
  bool drive(double, double value) {throttle = value; ++automatic_drives; return armed;}
  bool drive_manual(double, double value) {throttle = value; ++manual_drives; return armed;}
};

struct Mode
{
  struct Command
  {
    struct Header
    {
      struct Stamp {int32_t sec; uint32_t nanosec;} stamp;
      std::string frame_id{"atd_gamepad"};
    } header;
    std::string source{"joy"};
    bool valid{true}, enable_requested{};
    float steering{}, throttle{};
  } command;
  bool autonomous_pressed{};
};

struct Fixture
{
  Calibration calibration;
  AutoGate<Calibration> automatic{"test", "raceline", .5, calibration};
  JoyModes<Board> modes;
  Board board;
  int64_t now = 1000000000;

  void tick(bool manual = false, bool autonomous = false, float throttle = 0., double speed = 0.,
    bool send_joy = true)
  {
    now += 10000000;
    Input input;
    input.stamp = now - 1;
    input.stamp_valid = input.valid = input.has_steering = input.has_speeds = true;
    input.frame = "map";
    input.map = "test";
    input.map_sha = input.hdmap_sha = std::string(64, 'a');
    input.session = "tracking";
    input.state = "tracking";
    input.line = "raceline";
    input.controller = "pure_pursuit";
    input.validity = .2;
    input.estimated = speed;
    input.target = .4;
    for (const auto kind : {localization, steering, atd_vehicle_interface::speed}) {
      automatic.receive(kind, input, now, now);
    }
    if (send_joy) {
      Mode msg;
      msg.command.header.stamp = {static_cast<int32_t>((now - 1) / 1000000000),
        static_cast<uint32_t>((now - 1) % 1000000000)};
      msg.command.enable_requested = manual;
      msg.command.throttle = throttle;
      msg.autonomous_pressed = autonomous;
      modes.receive(msg, now, now);
    }
    modes.step(automatic, board, board.sample(now), now, now);
  }
};
}  // namespace

int main()
{
  Fixture f;
  f.tick(false, true);
  f.board.host = true;
  for (int i = 0; i < 5; ++i) {f.tick(false, true);}
  assert(!f.board.armed);  // □ held before CH3 cannot authorize auto.
  f.tick();
  for (int i = 0; i < 5; ++i) {f.tick(false, true);}
  assert(f.automatic.active && f.board.automatic_drives > 0);
  const auto automatic_drives = f.board.automatic_drives;

  f.tick(true, false, .5);
  assert(!f.board.armed && !f.automatic.active && f.board.manual_drives == 0);
  f.tick(true);
  f.tick(true);
  f.tick(true, false, -.5);
  assert(f.modes.manual_active() && f.board.throttle == -.5);
  f.tick(true, true);
  f.tick(false, true);
  assert(!f.board.armed && !f.modes.manual_active());
  f.tick(false, true);
  assert(f.board.automatic_drives == automatic_drives);

  f.tick();
  for (int i = 0; i < 5; ++i) {f.tick(false, true, 0., i == 0 ? .1 : 0.);}
  assert(!f.board.armed);  // A rejected press does not queue an automatic restart.
  f.tick();
  for (int i = 0; i < 5; ++i) {f.tick(false, true);}
  assert(f.automatic.active);
  for (int i = 0; i < 26; ++i) {f.tick(false, false, 0., 0., false);}
  assert(!f.board.armed && !f.automatic.active);
  assert(!f.automatic.fault.empty());
  f.tick(false, true);
  assert(!f.board.armed);
  f.board.host = false;
  f.tick();
  assert(f.automatic.fault.empty());

  // A speed-limit fault while Joy has authorized auto must reach the same stop gate.
  f.board.host = true;
  f.tick();
  for (int i = 0; i < 5; ++i) {f.tick(false, true);}
  assert(f.automatic.active && f.board.armed);
  f.tick(false, false, 0., .5);
  assert(f.automatic.active);
  f.tick(false, false, 0., .51);
  assert(!f.board.armed && !f.automatic.active);
  assert(f.automatic.last_stop && f.automatic.last_stop->overspeed == .51);
}
