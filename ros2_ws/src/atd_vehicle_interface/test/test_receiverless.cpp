#include "atd_vehicle_interface/joy_gate.hpp"

#include <stdexcept>

using namespace atd_vehicle_interface;

namespace
{
void check(bool ok, const char * message)
{
  if (!ok) {throw std::runtime_error(message);}
}

struct Board
{
  bool armed{};
  double throttle{};
  bool arm() {armed = true; return true;}
  void disarm() {armed = false; throttle = 0.;}
  bool drive(double, double value) {throttle = value; return armed;}
};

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
};
}  // namespace

int main()
{
  ControlReport report{};
  report.selector = 1;
  report.servo = report.esc = 1500;
  check(host_selected(report, true) && !host_selected(report), "USB-only HOST must require opt-in");
  auto sbus = report;
  sbus.rc_mode = 1900;
  sbus.rc_steer = sbus.rc_throttle = 1500;
  check(host_selected(sbus) && !host_selected(sbus, true), "receiverless must not take over S.BUS");
  auto fault = report;
  fault.fault = 4;
  check(!host_selected(fault, true), "Pico faults must block USB-only");

  Board board;
  JoyGate gate(true);
  auto now = int64_t{1000000000};
  auto tick = [&](bool held, float throttle = 0., bool send = true) {
      now += 10000000;
      if (send) {
        Command cmd;
        cmd.header.stamp = {static_cast<int32_t>((now - 1) / 1000000000),
          static_cast<uint32_t>((now - 1) % 1000000000)};
        cmd.enable_requested = held;
        cmd.throttle = throttle;
        gate.receive(cmd, now, now);
      }
      report.path = board.armed ? 2 : 0;
      gate.step(board, BoardSample{report, now, host_selected(report, true)}, now, now);
    };
  tick(true);
  tick(true);
  check(!board.armed, "a button held when connecting must not arm");
  tick(false);
  tick(true, .5F);
  check(!board.armed, "arming requires neutral controls");
  tick(true);
  check(!board.armed, "an off-neutral press requires a new press");
  tick(false);
  tick(true);
  tick(true, .5F);
  check(gate.active() && board.throttle == .5, "neutral hold must enable manual output");
  tick(false, .5F);
  check(!board.armed && board.throttle == 0., "release must disable output");
  tick(true);
  tick(true, -.5F);
  check(gate.active() && board.throttle == -.5, "a new hold may drive again");
  for (int i = 0; i < 26; ++i) {tick(true, 0., false);}
  tick(true);
  check(!board.armed && board.throttle == 0., "stale input must not resume while held");
  tick(false);
  tick(true);
  tick(true, .5F);
  check(gate.active(), "a fresh hold after timeout may resume");
  report = sbus;
  tick(true);
  check(!board.armed && board.throttle == 0., "new S.BUS frames must revoke receiverless control");
}
