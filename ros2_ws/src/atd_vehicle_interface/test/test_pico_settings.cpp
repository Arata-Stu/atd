// Host-side contract test. Link the production C++ CDC1 codec directly to the Pico C implementation.
#include "atd_vehicle_interface/calibration.hpp"
#include <cassert>
#include <cstring>

extern "C" {
#include "jpbb_board.h"
#include "rev6_config.h"
#include "rev6_transport.h"

void jpbb_status_snapshot(jpbb_status_t * status) {*status = {};}
void jpbb_pwm_get(uint16_t * servo, uint16_t * esc) {*servo = *esc = 1500;}
}

namespace
{
using namespace atd_vehicle_interface;

uint8_t pages[2][REV6_CONFIG_PAGE_SIZE];
rev6_config_t config;
rev6_core_t core;
uint32_t transaction = UINT32_MAX - 2;

bool program(unsigned slot, const uint8_t * page)
{
  assert(slot < 2);
  std::memcpy(pages[slot], page, sizeof(pages[slot]));
  return true;
}

void boot()
{
  rev6_core_init(&core);
  rev6_config_init(&config, &core, pages[0], pages[1], program);
}

CalibrationReply exchange(
  std::string_view action, uint32_t revision = 0, const CalibrationValues & values = {}, bool off = true)
{
  const auto command = calibration_request(++transaction, action, revision, values);
  rev6_line_t line{};
  rev6_config_request_t request{};
  for (unsigned char c : command) {
    if (rev6_line_feed(&line, c) != REV6_LINE_READY) {continue;}
    const auto error = rev6_config_parse(line.text, &request);
    assert(!error && request.id == transaction);
    const auto result = rev6_config_execute(&config, &core, &request, off);
    char buffer[160]{};
    const size_t size = rev6_config_reply(buffer, sizeof(buffer), request.id, result, &config, &core);
    std::optional<CalibrationReply> reply;
    Lines lines;
    for (size_t i = 0; i < size; ++i) {
      lines.feed(buffer + i, 1, [&](std::string_view frame) {reply = parse_calibration_reply(frame);});
    }
    assert(reply && reply->id == transaction);
    return *reply;
  }
  throw std::runtime_error("Pico did not accept the CDC1 command");
}
}  // namespace

int main()
{
  const CalibrationValues custom{154, 1000, 1850, 153, 1002, 1840, 8, 12, 1050, 1516, 1930, 1101, 1850};
  std::memset(pages, 0xff, sizeof(pages));
  boot();
  const auto factory = exchange("get").state;
  assert(!factory.generation && !factory.dirty);
  assert(exchange("apply", factory.revision, custom, false).error == "POWER");
  const auto ram = exchange("apply", factory.revision, custom).state;
  assert(ram.dirty && ram.values == custom && ram == exchange("get").state);
  assert(exchange("save", factory.revision).error == "STALE");
  const auto saved = exchange("save", ram.revision).state;
  assert(!saved.dirty && saved.generation == 1 && saved.values == custom && saved == exchange("get").state);
  const auto reset = exchange("reset", saved.revision).state;
  assert(reset.dirty && reset.values == factory.values);
  const auto restored = exchange("restore", reset.revision).state;
  assert(!restored.dirty && restored.values == saved.values);
  assert(exchange("reset", restored.revision).state.dirty);
  boot();
  const auto rebooted = exchange("get").state;
  assert(!rebooted.dirty && rebooted.generation == saved.generation && rebooted.values == custom);
}
