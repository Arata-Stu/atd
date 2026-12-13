#ifndef REV6_CONFIG_H
#define REV6_CONFIG_H

#include "rev6_core.h"

#define REV6_CONFIG_PAGE_SIZE 256U

typedef enum {
  REV6_CONFIG_GET, REV6_CONFIG_APPLY, REV6_CONFIG_SAVE, REV6_CONFIG_RESET,
  REV6_CONFIG_RESTORE
} rev6_config_action_t;

typedef struct {
  uint32_t id;
  uint32_t revision;
  rev6_config_action_t action;
  rev6_calibration_t calibration;
} rev6_config_request_t;

typedef bool (*rev6_write_page_t)(unsigned slot, const uint8_t *page);

typedef struct {
  const uint8_t *pages[2];
  rev6_write_page_t write;
  rev6_calibration_t saved;
  uint32_t revision;
  uint32_t generation; /* 0 means no valid record */
  unsigned active;
  const char *flash_status;
} rev6_config_t;

/* Boot-time load. Both pointers refer to the first page of separate sectors. */
void rev6_config_init(rev6_config_t *config, rev6_core_t *core,
                      const uint8_t *page0, const uint8_t *page1, rev6_write_page_t write);
/* Parse in-place, outside the IRQ exclusion. Errors are short ASCII or NULL. */
const char *rev6_config_parse(char *line, rev6_config_request_t *request);
/* Caller excludes IRQs and verifies the physical BEC interlock. */
const char *rev6_config_execute(rev6_config_t *config, rev6_core_t *core,
                               const rev6_config_request_t *request, bool bec_off);
size_t rev6_config_reply(char *packet, size_t capacity, uint32_t id, const char *error,
                         const rev6_config_t *config, const rev6_core_t *core);

#endif
