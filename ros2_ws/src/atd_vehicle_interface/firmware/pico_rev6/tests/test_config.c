#include "jpbb_board.h"
#include "rev6_config.h"
#include "rev6_transport.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

void jpbb_status_snapshot(jpbb_status_t *status) { memset(status, 0, sizeof(*status)); }
void jpbb_pwm_get(uint16_t *servo, uint16_t *esc) { *servo = *esc = 1500U; }

#define VALUES "100,1000,1900,200,1020,1840,10,20,1110,1516,1870,1091,1777"
#define DEFAULTS "172,992,1811,172,992,1811,0,0,1000,1500,2000,1000,2000"

static rev6_config_t config;
static rev6_core_t core;
static uint8_t pages[2][REV6_CONFIG_PAGE_SIZE];
static unsigned writes, write_limit = REV6_CONFIG_PAGE_SIZE;

static bool program(unsigned slot, const uint8_t *page) {
  assert(slot < 2U && slot != config.active);
  assert(!core.power_high && !core.state.output_enabled && !core.state.host_armed);
  ++writes;
  memset(pages[slot], 0xff, REV6_CONFIG_PAGE_SIZE);
  memcpy(pages[slot], page, write_limit);
  return true; /* A successful driver return is not sufficient verification. */
}

static void boot(void) {
  rev6_core_init(&core);
  rev6_config_init(&config, &core, pages[0], pages[1], program);
}

static const char *parse(const char *payload, rev6_config_request_t *request) {
  char frame[REV6_CONFIG_LINE_CAPACITY];
  assert(strlen(payload) + 8U <= sizeof(frame));
  strcpy(frame, payload);
  const size_t length = rev6_frame_finish(frame, sizeof(frame));
  assert(length > 2U);
  rev6_line_t line = {0};
  for (size_t i = 0U; i < length - 2U; ++i) {
    assert(rev6_line_feed(&line, (uint8_t)frame[i]) == REV6_LINE_WAIT);
  }
  assert(rev6_line_feed(&line, '\r') == REV6_LINE_READY);
  return rev6_config_parse(line.text, request);
}

static void check(const char *payload, bool off, const char *response) {
  rev6_config_request_t request;
  const char *error = parse(payload, &request);
  if (!error) { error = rev6_config_execute(&config, &core, &request, off); }
  char actual[160], expected[160];
  assert(strlen(response) + 8U <= sizeof(expected));
  strcpy(expected, response);
  assert(rev6_frame_finish(expected, sizeof(expected)));
  assert(rev6_config_reply(actual, sizeof(actual), request.id, error, &config, &core));
  assert(!strcmp(actual, expected));
}

static void parser_and_validation(void) {
  rev6_config_request_t r;
  char bad_crc[] = "JPC1,252,SAVE,20,QQQQ";
  assert(!strcmp(rev6_config_parse(bad_crc, &r), "CRC") && r.id == 252U);
  const char *bad[] = {
    "JPC1,1,GET,", "JPC1,+1,SAVE,2", "JPC1,1,SAVE", "JPC1,2,SAVE,4294967296",
    "JPC1,1,SAVE,-1", "JPC1,1,RESTORE,1,0", "JPC1,1,RESET,", "JPC1,1,REBOOT,1",
    "JPC1,1,APPLY,0," VALUES ",1", "JPC1,1,APPLY,2,1,1", "JPC1,4294967296,GET",
    "JPC1,1,APPLY,0,1,,3,1,2,3,0,0,1100,1500,1900,1100,1900"
  };
  for (unsigned i = 0; i < sizeof(bad) / sizeof(*bad); ++i) {
    assert(!strcmp(parse(bad[i], &r), "FORMAT"));
  }
  assert(!parse("JPC1,4294967295,APPLY,4294967295,1000,1400,2047,1000,1600,2047,"
                "255,255,1000,1516,2000,1000,2000", &r));
  assert(r.id == UINT32_MAX && r.revision == UINT32_MAX);
  const char *range[] = {
    "0,1,2048,1,2,3,0,0,1000,1500,2000,1000,2000",
    "0,1,2,1,2,3,1,0,1000,1500,2000,1000,2000",
    "0,1,2,1,5,8,0,3,1000,1500,2000,1000,2000",
    "0,1,2,1,1,3,0,0,1000,1500,2000,1000,2000",
    "0,500,999,1,2,3,256,0,1000,1500,2000,1000,2000",
    "0,1,2,1,2,3,0,0,1000,1500,2001,1000,2000",
    "0,1,2,1,2,3,0,0,1500,1516,2000,1000,2000",
    "0,1,2,1,2,3,0,0,1000,1516,1516,1000,2000",
    "0,1,2,1,2,3,0,0,1000,1500,2000,1500,2000",
    "0,1,2,1,2,3,0,0,1000,1500,2000,1000,65536"
  };
  for (unsigned i = 0; i < sizeof(range) / sizeof(*range); ++i) {
    char line[128];
    snprintf(line, sizeof(line), "JPC1,3,APPLY,0,%s", range[i]);
    assert(!strcmp(parse(line, &r), "RANGE"));
  }
}

static void transactions(void) {
  memset(pages, 0xff, sizeof(pages));
  boot();
  assert(!strcmp(config.flash_status, "EMPTY"));
  check("JPC1,1,GET", false, "JPC1,1,OK,0,0,0," DEFAULTS);
  check("JPC1,2,APPLY,0," VALUES, false, "JPC1,2,ERR,POWER");
  rev6_core_tick(&core, 0, true, true);
  check("JPC1,3,SAVE,0", true, "JPC1,3,ERR,POWER");
  rev6_core_tick(&core, 100, true, true);
  check("JPC1,4,RESET,0", true, "JPC1,4,ERR,POWER");
  check("JPC1,5,RESTORE,0", true, "JPC1,5,ERR,POWER");
  check("JPC1,6,APPLY,0," VALUES, true, "JPC1,6,ERR,POWER");
  check("JPC1,7,GET", false, "JPC1,7,OK,0,0,0," DEFAULTS);
  rev6_core_tick(&core, 101, false, true);
  check("JPC1,8,APPLY,0," VALUES, true, "JPC1,8,OK,1,0,1," VALUES);
  check("JPC1,9,SAVE,0", true, "JPC1,9,ERR,STALE");
  assert(writes == 0);
  boot();
  check("JPC1,1,GET", false, "JPC1,1,OK,0,0,0," DEFAULTS);
  check("JPC1,2,APPLY,0," VALUES, true, "JPC1,2,OK,1,0,1," VALUES);
  check("JPC1,3,SAVE,1", true, "JPC1,3,OK,2,1,0," VALUES);
  check("JPC1,4,SAVE,2", true, "JPC1,4,OK,3,1,0," VALUES);
  check("JPC1,5,RESET,3", true, "JPC1,5,OK,4,1,1," DEFAULTS);
  check("JPC1,6,RESTORE,4", true, "JPC1,6,OK,5,1,0," VALUES);
  assert(writes == 1 && config.active == 0U);
  boot();
  assert(!strcmp(config.flash_status, "OK"));
  check("JPC1,7,GET", false, "JPC1,7,OK,1,1,0," VALUES);
}

static void interrupted_writes_and_corruption(void) {
  for (write_limit = 0U; write_limit < REV6_CONFIG_PAGE_SIZE; ++write_limit) {
    check("JPC1,8,RESET,1", true, "JPC1,8,OK,2,1,1," DEFAULTS);
    check("JPC1,9,SAVE,2", true, "JPC1,9,ERR,FLASH");
    boot();
    check("JPC1,10,GET", false, "JPC1,10,OK,1,1,0," VALUES);
  }
  assert(!strcmp(config.flash_status, "RECOVERED"));
  config.revision = UINT32_MAX;
  check("JPC1,11,RESET,4294967295", true, "JPC1,11,OK,0,1,1," DEFAULTS);
  check("JPC1,12,SAVE,0", true, "JPC1,12,OK,1,2,0," DEFAULTS);
  boot();
  assert(config.active == 1U && config.generation == 2U);
  pages[1][14] ^= 1U;
  boot();
  assert(!strcmp(config.flash_status, "RECOVERED"));
  check("JPC1,13,GET", false, "JPC1,13,OK,1,1,0," VALUES);
  pages[0][4] ^= 1U;
  boot();
  assert(!strcmp(config.flash_status, "CORRUPT"));
  check("JPC1,14,GET", false, "JPC1,14,OK,0,0,1," DEFAULTS);
  check("JPC1,15,RESTORE,0", true, "JPC1,15,ERR,FLASH");
  check("JPC1,16,APPLY,0," VALUES, true, "JPC1,16,OK,1,0,1," VALUES);
  rev6_core_tick(&core, 0, true, true);
  rev6_core_tick(&core, 100, true, true);
  assert(core.state.power_ready && !core.state.output_enabled);
  assert(core.state.fault_bits & REV6_FAULT_CALIBRATION);
  jpbb_command_t host = {.kind = JPBB_COMMAND_HOST_FRAME, .flags = 3U};
  assert(!rev6_core_command(&core, &host, 101));
  rev6_core_tick(&core, 102, false, true);
  check("JPC1,17,SAVE,1", true, "JPC1,17,OK,2,1,0," VALUES);
  assert(!core.calibration_fault && !strcmp(config.flash_status, "RECOVERED"));
  check("JPC1,18,SAVE,2", true, "JPC1,18,OK,3,2,0," VALUES);
  assert(!strcmp(config.flash_status, "OK"));
}

static void interrupted_first_save_and_repair(void) {
  memset(pages, 0xff, sizeof(pages));
  boot();
  write_limit = 32U;
  check("JPC1,1,SAVE,0", true, "JPC1,1,ERR,FLASH");
  boot();
  assert(core.calibration_fault && !strcmp(config.flash_status, "CORRUPT"));
  write_limit = 0U; /* power fails after the next erase */
  check("JPC1,2,SAVE,0", true, "JPC1,2,ERR,FLASH");
  boot();
  assert(core.calibration_fault && !strcmp(config.flash_status, "CORRUPT"));
  write_limit = REV6_CONFIG_PAGE_SIZE;
  check("JPC1,3,SAVE,0", true, "JPC1,3,OK,1,1,0," DEFAULTS);
  boot();
  assert(!core.calibration_fault && !strcmp(config.flash_status, "RECOVERED"));
}

int main(void) {
  parser_and_validation();
  transactions();
  interrupted_writes_and_corruption();
  interrupted_first_save_and_repair();
  puts("JPC1 / flash calibration tests: PASS");
  return 0;
}
