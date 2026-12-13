#include "rev6_config.h"
#include "rev6_transport.h"

#include <stdio.h>
#include <string.h>

/* JPC1 v1: magic, schema, generation, 13 little-endian uint16 fields, erased
 * padding, CRC32/IEEE over the first 252 bytes. Never serialize core state. */
#define FIELD_COUNT 13U
#define CRC_OFFSET (REV6_CONFIG_PAGE_SIZE - 4U)
_Static_assert(sizeof(rev6_calibration_t) == FIELD_COUNT * sizeof(uint16_t),
               "JPC1 requires 13 contiguous uint16_t fields");

static uint32_t crc32(const uint8_t *page) {
  uint32_t crc = UINT32_MAX;
  for (size_t i = 0; i < CRC_OFFSET; ++i) {
    crc ^= page[i];
    for (unsigned bit = 0; bit < 8U; ++bit) {
      crc = (crc >> 1) ^ ((crc & 1U) ? 0xedb88320U : 0U);
    }
  }
  return ~crc;
}

static uint32_t get32(const uint8_t *data) {
  return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
         ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static void put32(uint8_t *data, uint32_t value) {
  for (unsigned i = 0; i < 4U; ++i) { data[i] = (uint8_t)(value >> (8U * i)); }
}

static void encode(uint8_t *page, uint32_t generation, const rev6_calibration_t *cal) {
  memset(page, 0xff, REV6_CONFIG_PAGE_SIZE);
  memcpy(page, "JPC1", 4U);
  put32(page + 4, 1U);
  put32(page + 8, generation);
  uint16_t values[FIELD_COUNT];
  memcpy(values, cal, sizeof(values));
  for (unsigned i = 0U; i < FIELD_COUNT; ++i) {
    page[12U + 2U * i] = (uint8_t)values[i];
    page[13U + 2U * i] = (uint8_t)(values[i] >> 8);
  }
  put32(page + CRC_OFFSET, crc32(page));
}

static uint32_t decode(const uint8_t *page, rev6_calibration_t *cal) {
  if (memcmp(page, "JPC1", 4U) != 0 || get32(page + 4) != 1U ||
      crc32(page) != get32(page + CRC_OFFSET)) {
    return 0U;
  }
  uint16_t values[FIELD_COUNT];
  for (unsigned i = 0U; i < FIELD_COUNT; ++i) {
    values[i] = page[12U + 2U * i] | (uint16_t)(page[13U + 2U * i] << 8);
  }
  memcpy(cal, values, sizeof(values));
  return rev6_calibration_valid(cal) ? get32(page + 8) : 0U;
}

static bool erased(const uint8_t *page) {
  for (unsigned i = 0U; i < REV6_CONFIG_PAGE_SIZE; ++i) {
    if (page[i] != 0xffU) { return false; }
  }
  return true;
}

static bool corrupt(const rev6_config_t *config) {
  return config->generation == 0U && (!erased(config->pages[0]) || !erased(config->pages[1]));
}

static void load(rev6_config_t *config) {
  config->generation = 0U;
  config->saved = rev6_factory_calibration;
  config->active = 1U;
  bool damaged = false;
  for (unsigned slot = 0U; slot < 2U; ++slot) {
    rev6_calibration_t candidate;
    const uint32_t generation = decode(config->pages[slot], &candidate);
    if (!generation) {
      if (!erased(config->pages[slot])) {
        damaged = true;
        /* If recovery is interrupted during erase, keep the last damaged
         * record so the next boot cannot mistake it for a factory board. */
        if (!config->generation) { config->active = slot; }
      }
    } else if (!config->generation ||
               (uint32_t)(generation - config->generation) < 0x80000000U) {
      config->active = slot;
      config->saved = candidate;
      config->generation = generation;
    }
  }
  config->flash_status = config->generation ? (damaged ? "RECOVERED" : "OK")
                                            : (damaged ? "CORRUPT" : "EMPTY");
}

void rev6_config_init(rev6_config_t *config, rev6_core_t *core,
                      const uint8_t *page0, const uint8_t *page1, rev6_write_page_t write) {
  config->pages[0] = page0;
  config->pages[1] = page1;
  config->write = write;
  load(config);
  config->revision = config->generation;
  rev6_core_configure(core, &config->saved, corrupt(config));
}

static bool dirty(const rev6_config_t *config, const rev6_core_t *core) {
  return core->calibration_fault ||
         memcmp(&config->saved, &core->calibration, sizeof(config->saved)) != 0;
}

static bool save(rev6_config_t *config, const rev6_core_t *core) {
  if (!dirty(config, core) && config->generation && !strcmp(config->flash_status, "OK")) {
    return true;
  }
  const uint32_t next = config->generation == UINT32_MAX ? 1U : config->generation + 1U;
  const unsigned slot = 1U - config->active;
  uint8_t page[REV6_CONFIG_PAGE_SIZE];
  encode(page, next, &core->calibration);
  /* Only the inactive sector is erased. Verify the memory-mapped readback
   * and update the active slot using the same decoder as a cold boot. */
  const bool written = config->write(slot, page);
  load(config);
  return written && next == config->generation && config->active == slot &&
         memcmp(config->pages[slot], page, sizeof(page)) == 0;
}

static bool decimal(const char *text, uint32_t *number) {
  if (!text || !*text) { return false; }
  uint32_t n = 0U;
  for (; *text; ++text) {
    if (*text < '0' || *text > '9') { return false; }
    const unsigned digit = (unsigned)(*text - '0');
    if (n > (UINT32_MAX - digit) / 10U) { return false; }
    n = n * 10U + digit;
  }
  *number = n;
  return true;
}

static char *field(char **cursor) {
  char *text = *cursor;
  if (text) {
    *cursor = strchr(text, ',');
    if (*cursor) { *(*cursor)++ = '\0'; }
  }
  return text;
}

const char *rev6_config_parse(char *line, rev6_config_request_t *request) {
  *request = (rev6_config_request_t){0};
  char *end = strrchr(line, ',');
  if (!end || strlen(end + 1) != 4U) { return "FORMAT"; }
  const uint16_t crc = jpbb_protocol_crc16(line, (size_t)(end - line));
  *end++ = '\0';
  if (strcmp(field(&line), "JPC1") || !decimal(field(&line), &request->id)) { return "FORMAT"; }
  for (unsigned i = 0U; i < 4U; ++i) {
    const char c = end[i];
    const unsigned nibble = (crc >> (12U - 4U * i)) & 0xfU;
    if (c != "0123456789ABCDEF"[nibble] && c != "0123456789abcdef"[nibble]) { return "CRC"; }
  }
  const char *action = field(&line);
  if (!action) { return "FORMAT"; }
  if (!strcmp(action, "GET")) { return line ? "FORMAT" : NULL; }
  if (!decimal(field(&line), &request->revision)) { return "FORMAT"; }
  if (!strcmp(action, "APPLY")) {
    request->action = REV6_CONFIG_APPLY;
    uint16_t values[FIELD_COUNT];
    for (unsigned i = 0U; i < FIELD_COUNT; ++i) {
      uint32_t n;
      if (!decimal(field(&line), &n)) { return "FORMAT"; }
      if (n > UINT16_MAX) { return "RANGE"; }
      values[i] = (uint16_t)n;
    }
    memcpy(&request->calibration, values, sizeof(values));
    if (!rev6_calibration_valid(&request->calibration)) { return "RANGE"; }
  } else if (!strcmp(action, "SAVE")) { request->action = REV6_CONFIG_SAVE; }
  else if (!strcmp(action, "RESET")) { request->action = REV6_CONFIG_RESET; }
  else if (!strcmp(action, "RESTORE")) { request->action = REV6_CONFIG_RESTORE; }
  else { return "FORMAT"; }
  return line ? "FORMAT" : NULL;
}

const char *rev6_config_execute(rev6_config_t *config, rev6_core_t *core,
                               const rev6_config_request_t *request, bool bec_off) {
  if (request->action == REV6_CONFIG_GET) { return NULL; }
  if (request->revision != config->revision) { return "STALE"; }
  if (!bec_off || core->power_high || core->state.power_ready || core->state.output_enabled) {
    return "POWER";
  }
  const rev6_calibration_t *next;
  switch (request->action) {
    case REV6_CONFIG_APPLY:
      next = &request->calibration;
      break;
    case REV6_CONFIG_SAVE:
      if (!save(config, core)) {
        rev6_core_configure(core, &core->calibration, corrupt(config));
        return "FLASH";
      }
      next = &config->saved;
      break;
    case REV6_CONFIG_RESET:
      next = &rev6_factory_calibration;
      break;
    case REV6_CONFIG_RESTORE:
      load(config);
      if (corrupt(config)) {
        rev6_core_configure(core, &core->calibration, true);
        return "FLASH";
      }
      next = &config->saved;
      break;
    default:
      return "FORMAT";
  }
  if (!rev6_core_configure(core, next, corrupt(config))) { return "RANGE"; }
  ++config->revision;
  return NULL;
}

size_t rev6_config_reply(char *packet, size_t capacity, uint32_t id, const char *error,
                         const rev6_config_t *config, const rev6_core_t *core) {
  int count;
  if (error) {
    count = snprintf(packet, capacity, "JPC1,%lu,ERR,%s", (unsigned long)id, error);
  } else {
    const rev6_calibration_t *c = &core->calibration;
    count = snprintf(packet, capacity,
        "JPC1,%lu,OK,%lu,%lu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",
        (unsigned long)id, (unsigned long)config->revision, (unsigned long)config->generation,
        dirty(config, core) ? 1U : 0U, c->steering[0], c->steering[1], c->steering[2],
        c->throttle[0], c->throttle[1], c->throttle[2], c->steering_deadband, c->throttle_deadband,
        c->servo_min_us, c->servo_neutral_us, c->servo_max_us, c->esc_min_us, c->esc_max_us);
  }
  return count > 0 && (size_t)count < capacity ? rev6_frame_finish(packet, capacity) : 0U;
}
