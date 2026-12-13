#include "rev6_core.h"

#include <stddef.h>
#include <string.h>

_Static_assert(REV6_SBUS_STEERING_CHANNEL < REV6_SBUS_CHANNELS,
               "Steering SBUS channel must be 0..15");
_Static_assert(REV6_SBUS_THROTTLE_CHANNEL < REV6_SBUS_CHANNELS,
               "Throttle SBUS channel must be 0..15");
_Static_assert(REV6_SBUS_MODE_CHANNEL < REV6_SBUS_CHANNELS,
               "Mode SBUS channel must be 0..15");
_Static_assert(REV6_SBUS_MODE_CHANNEL != REV6_SBUS_STEERING_CHANNEL &&
                   REV6_SBUS_MODE_CHANNEL != REV6_SBUS_THROTTLE_CHANNEL,
               "Mode SBUS channel must be distinct from steering and throttle");
_Static_assert(REV6_MANUAL_SERVO_NEUTRAL_US > REV6_PWM_MIN_US &&
                   REV6_MANUAL_SERVO_NEUTRAL_US < REV6_PWM_MAX_US,
               "Manual servo neutral must be within PWM limits");
_Static_assert(REV6_SBUS_RAW_MIN < REV6_SBUS_RAW_MID &&
                   REV6_SBUS_RAW_MID < REV6_SBUS_RAW_MAX &&
                   REV6_SBUS_RAW_MAX <= 2047U,
               "SBUS calibration must satisfy 0 <= min < mid < max <= 2047");

_Static_assert(REV6_STEERING_RAW_MIN >= 0 && REV6_STEERING_RAW_MIN < REV6_STEERING_RAW_MID &&
               REV6_STEERING_RAW_MID < REV6_STEERING_RAW_MAX && REV6_STEERING_RAW_MAX <= 2047U,
               "Invalid steering raw calibration");
_Static_assert(REV6_THROTTLE_RAW_MIN >= 0 && REV6_THROTTLE_RAW_MIN < REV6_THROTTLE_RAW_MID &&
               REV6_THROTTLE_RAW_MID < REV6_THROTTLE_RAW_MAX && REV6_THROTTLE_RAW_MAX <= 2047U,
               "Invalid throttle raw calibration");

static bool fresh(uint32_t now, uint32_t then, uint32_t timeout) {
  return (uint32_t)(now - then) <= timeout;
}

const rev6_calibration_t rev6_factory_calibration = {
  { REV6_STEERING_RAW_MIN, REV6_STEERING_RAW_MID, REV6_STEERING_RAW_MAX },
  { REV6_THROTTLE_RAW_MIN, REV6_THROTTLE_RAW_MID, REV6_THROTTLE_RAW_MAX },
  0U, 0U, REV6_PWM_MIN_US, REV6_MANUAL_SERVO_NEUTRAL_US, REV6_PWM_MAX_US,
  REV6_PWM_MIN_US, REV6_PWM_MAX_US
};

static bool valid_axis(const uint16_t raw[3], uint16_t deadband) {
  return deadband <= 255U && raw[2] <= 2047U &&
         raw[0] + deadband < raw[1] && raw[1] + deadband < raw[2];
}

static bool valid_limits(uint16_t low, uint16_t high) {
  return REV6_PWM_MIN_US <= low && low < REV6_PWM_NEUTRAL_US &&
         REV6_PWM_NEUTRAL_US < high && high <= REV6_PWM_MAX_US;
}

bool rev6_calibration_valid(const rev6_calibration_t *cal) {
  return cal && valid_axis(cal->steering, cal->steering_deadband) &&
         valid_axis(cal->throttle, cal->throttle_deadband) &&
         valid_limits(cal->servo_min_us, cal->servo_max_us) &&
         cal->servo_min_us < cal->servo_neutral_us &&
         cal->servo_neutral_us < cal->servo_max_us &&
         valid_limits(cal->esc_min_us, cal->esc_max_us);
}

/* Round the progress from the lower raw endpoint, preserving the old tie
 * direction even on reversed channels. The authority channel stays fixed. */
static uint16_t channel_us(uint16_t raw, bool reversed, const uint16_t axis[3],
                           uint16_t deadband, uint16_t min_us, uint16_t max_us) {
  const uint16_t lower = reversed ? max_us : min_us;
  const uint16_t upper = reversed ? min_us : max_us;
  if (raw <= axis[0]) { return lower; }
  if (raw >= axis[2]) { return upper; }
  const uint16_t left = axis[1] - deadband, right = axis[1] + deadband;
  if (raw >= left && raw <= right) { return REV6_PWM_NEUTRAL_US; }
  const uint16_t start = raw < left ? lower : REV6_PWM_NEUTRAL_US;
  const uint16_t end = raw < left ? REV6_PWM_NEUTRAL_US : upper;
  const uint32_t span = raw < left ? left - axis[0] : axis[2] - right;
  const uint32_t delta = raw < left ? raw - axis[0] : raw - right;
  const uint32_t width = reversed ? start - end : end - start;
  const uint32_t step = (delta * width + span / 2U) / span;
  return (uint16_t)(reversed ? start - step : start + step);
}

static uint16_t servo_us(const rev6_calibration_t *cal, int pulse) {
  if (pulse < cal->servo_min_us) { return cal->servo_min_us; }
  if (pulse > cal->servo_max_us) { return cal->servo_max_us; }
  return (uint16_t)pulse;
}

static bool sbus_fresh(const rev6_core_t *core, uint32_t now_ms) {
  return core->good_sbus_received && !core->sbus_failsafe &&
         fresh(now_ms, core->last_good_sbus_ms, REV6_SBUS_FRESH_MS);
}

static void disarm(rev6_core_t *core, bool invalidate_command) {
  core->host_armed = false;
  if (invalidate_command) {
    core->command_received = false;
    core->heartbeat_received = false;
    core->cli_staged = false;
    core->desired_servo_us = REV6_PWM_NEUTRAL_US;
    core->desired_esc_us = REV6_PWM_NEUTRAL_US;
  }
}

static bool host_permitted(const rev6_core_t *core, uint32_t now_ms) {
  return !core->receiver_latched ||
         (sbus_fresh(core, now_ms) && core->mode == REV6_MODE_HOST);
}

static void update_mode(rev6_core_t *core, uint32_t now_ms, bool valid) {
  rev6_mode_t observed = REV6_MODE_UNKNOWN;
  if (valid) {
    if (core->rx_us[2] <= 1300U) {
      observed = REV6_MODE_RC;
    } else if (core->rx_us[2] >= 1700U) {
      observed = REV6_MODE_HOST;
    }
  }
  if (observed == core->mode) {
    core->mode_candidate = observed;
    core->mode_candidate_since_ms = now_ms;
    return;
  }
  if (observed != core->mode_candidate) {
    core->mode_candidate = observed;
    core->mode_candidate_since_ms = now_ms;
    return;
  }
  const uint32_t confirmation = observed == REV6_MODE_RC ? 40U : 100U;
  if ((uint32_t)(now_ms - core->mode_candidate_since_ms) >= confirmation) {
    core->mode = observed;
    core->mode_candidate_since_ms = now_ms;
  }
}

static void evaluate(rev6_core_t *core, uint32_t now_ms) {
  /* Once stale, a stored frame stays invalid until another good frame arrives.
   * The 1 ms caller observes expiry before the uint32_t ms clock can wrap back
   * into the old timestamp's freshness window after a full cycle of silence. */
  if (core->good_sbus_received &&
      !fresh(now_ms, core->last_good_sbus_ms, REV6_SBUS_FRESH_MS)) {
    core->good_sbus_received = false;
  }
  const bool rc_valid = sbus_fresh(core, now_ms);
  update_mode(core, now_ms, rc_valid);

  if (core->calibration_fault || !core->state.power_ready || !core->usb_ready ||
      (core->receiver_latched && !rc_valid) ||
      (core->receiver_latched && core->mode != REV6_MODE_HOST)) {
    if (core->host_armed && !core->usb_ready) {
      core->host_faults |= REV6_FAULT_USB;
    }
    disarm(core, true);
  } else if (core->host_armed) {
    uint32_t expired = 0U;
    if (!core->command_received ||
        !fresh(now_ms, core->last_command_ms, REV6_COMMAND_TIMEOUT_MS)) {
      expired |= REV6_FAULT_COMMAND_TIMEOUT;
    }
    if (!core->heartbeat_received ||
        !fresh(now_ms, core->last_heartbeat_ms, REV6_HEARTBEAT_TIMEOUT_MS)) {
      expired |= REV6_FAULT_HEARTBEAT_TIMEOUT;
    }
    if (expired != 0U) {
      core->host_faults |= expired;
      disarm(core, true);
    }
  }

  /* Ready RC operation must not inherit unrelated previous HOST faults. */
  if (core->state.power_ready && rc_valid && core->mode == REV6_MODE_RC) {
    core->host_faults = 0U;
  }
  uint32_t faults = core->host_faults;
  if (core->calibration_fault) {
    faults |= REV6_FAULT_CALIBRATION;
  }
  if (!core->state.power_ready) {
    faults |= REV6_FAULT_POWER;
  }
  if (core->receiver_latched) {
    if (!rc_valid) {
      faults |= REV6_FAULT_RECEIVER_LOSS;
    } else if (core->mode == REV6_MODE_UNKNOWN) {
      faults |= REV6_FAULT_MODE_UNKNOWN;
    }
    if (core->sbus_failsafe) {
      faults |= REV6_FAULT_RC_SIGNAL;
    }
  }

  rev6_core_output_t *out = &core->state;
  out->servo_us = REV6_PWM_NEUTRAL_US;
  out->esc_us = REV6_PWM_NEUTRAL_US;
  out->output_enabled = out->power_ready && !core->calibration_fault;
  out->selector = host_permitted(core, now_ms) ? 1U : 0U;
  out->active_path = faults == 0U ? 0U : 3U;
  if (out->output_enabled && rc_valid && core->mode == REV6_MODE_RC) {
    out->servo_us = servo_us(&core->calibration,
        core->rx_us[0] + core->calibration.servo_neutral_us - (int)REV6_PWM_NEUTRAL_US);
    out->esc_us = core->rx_us[1];
    out->active_path = 1U;
  } else if (out->output_enabled && core->host_armed) {
    out->servo_us = core->desired_servo_us;
    out->esc_us = core->desired_esc_us;
    out->active_path = 2U;
  }
  out->rx_us[0] = rc_valid ? core->rx_us[0] : 0U;
  out->rx_us[1] = rc_valid ? core->rx_us[1] : 0U;
  out->rx_us[2] = rc_valid ? core->rx_us[2] : 0U;
  out->fault_bits = faults;
  out->sbus_fresh = rc_valid;
  out->receiver_latched = core->receiver_latched;
  out->host_armed = core->host_armed;
}

void rev6_core_init(rev6_core_t *core) {
  if (core == NULL) {
    return;
  }
  memset(core, 0, sizeof(*core));
  core->calibration = rev6_factory_calibration;
  core->desired_servo_us = REV6_PWM_NEUTRAL_US;
  core->desired_esc_us = REV6_PWM_NEUTRAL_US;
  core->state.servo_us = REV6_PWM_NEUTRAL_US;
  core->state.esc_us = REV6_PWM_NEUTRAL_US;
  core->state.active_path = 3U;
  core->state.selector = 1U;
  core->state.fault_bits = REV6_FAULT_POWER;
}

bool rev6_core_configure(rev6_core_t *core, const rev6_calibration_t *cal,
                         bool calibration_fault) {
  if (!core || core->power_high || core->state.power_ready ||
      core->state.output_enabled || !rev6_calibration_valid(cal)) {
    return false;
  }
  disarm(core, true);
  core->calibration = *cal;
  core->calibration_fault = calibration_fault;
  /* Invalidate the old conversion, but NEVER drop the receiver requirement. */
  core->good_sbus_received = false;
  core->mode = core->mode_candidate = REV6_MODE_UNKNOWN;
  evaluate(core, 0U);
  return true;
}

void rev6_core_tick(rev6_core_t *core, uint32_t now_ms, bool power_good,
                     bool usb_ready) {
  if (core == NULL) {
    return;
  }
  core->usb_ready = usb_ready;
  if (!power_good) {
    core->power_high = false;
    core->state.power_ready = false;
    core->host_faults = 0U;
    disarm(core, true);
  } else {
    if (!core->power_high) {
      core->power_high = true;
      core->power_high_since_ms = now_ms;
    }
    if (!core->state.power_ready &&
        (uint32_t)(now_ms - core->power_high_since_ms) >= REV6_POWER_CONFIRM_MS) {
      core->state.power_ready = true;
    }
  }
  evaluate(core, now_ms);
}

void rev6_core_note_sbus(rev6_core_t *core, const rev6_sbus_frame_t *frame,
                          uint32_t now_ms) {
  if (core == NULL || frame == NULL) {
    return;
  }
  if (!core->receiver_latched) {
    /* A fault-flagged but structurally valid frame also forbids USB-only mode. */
    core->receiver_latched = true;
    disarm(core, true);
  }
  if (frame->failsafe) {
    core->sbus_failsafe = true;
    core->good_sbus_received = false;
    disarm(core, true);
  } else if (!frame->frame_lost) {
    core->sbus_failsafe = false;
    core->good_sbus_received = true;
    core->last_good_sbus_ms = now_ms;
    const rev6_calibration_t *cal = &core->calibration;
    static const uint16_t mode[3] = {REV6_SBUS_RAW_MIN, REV6_SBUS_RAW_MID, REV6_SBUS_RAW_MAX};
    core->rx_us[0] = channel_us(frame->channels[REV6_SBUS_STEERING_CHANNEL],
                                REV6_SBUS_STEERING_REVERSED != 0,
                                cal->steering, cal->steering_deadband,
                                REV6_PWM_MIN_US, REV6_PWM_MAX_US);
    core->rx_us[1] = channel_us(frame->channels[REV6_SBUS_THROTTLE_CHANNEL],
                                REV6_SBUS_THROTTLE_REVERSED != 0,
                                cal->throttle, cal->throttle_deadband,
                                cal->esc_min_us, cal->esc_max_us);
    core->rx_us[2] = channel_us(frame->channels[REV6_SBUS_MODE_CHANNEL],
                                REV6_SBUS_MODE_REVERSED != 0, mode, 0U,
                                REV6_PWM_MIN_US, REV6_PWM_MAX_US);
  }
  evaluate(core, now_ms);
}

static bool host_pwm(const rev6_calibration_t *cal, const jpbb_command_t *command,
                      uint16_t *servo, uint16_t *esc) {
  if (command->steering_milli < -1000 || command->steering_milli > 1000 ||
      command->throttle_milli > 1000U || command->reverse_milli > 1000U ||
      command->brake_milli > 1000U ||
      (command->throttle_milli != 0U && command->reverse_milli != 0U)) {
    return false;
  }
  /* HOST steering already includes the Jetson-side straight-ahead trim.
   * Keep arming at 1500 us, JPB1 polarity and brake priority. */
  *servo = servo_us(cal, 1500 + command->steering_milli / 2);
  const uint32_t brake = command->brake_milli ? command->brake_milli : command->reverse_milli;
  *esc = brake ? (uint16_t)(1500U + brake * (cal->esc_max_us - 1500U) / 1000U)
               : (uint16_t)(1500U - command->throttle_milli * (1500U - cal->esc_min_us) / 1000U);
  return true;
}

static bool neutral_frame(const jpbb_command_t *command) {
  /* A tiny nonzero value that rounds to 1500 us is not an arming request. */
  return command->steering_milli == 0 && command->throttle_milli == 0U &&
         command->reverse_milli == 0U && command->brake_milli == 0U;
}

bool rev6_core_command(rev6_core_t *core, const jpbb_command_t *command,
                        uint32_t now_ms) {
  if (core == NULL || command == NULL) {
    return false;
  }
  /* Check timeouts before a new frame can refresh the old armed session. */
  evaluate(core, now_ms);
  switch (command->kind) {
    case JPBB_COMMAND_NONE:
    case JPBB_COMMAND_STATUS:
    case JPBB_COMMAND_HELP:
      return true;
    case JPBB_COMMAND_MANUAL:
      disarm(core, true);
      evaluate(core, now_ms);
      return true;
    case JPBB_COMMAND_PING:
    case JPBB_COMMAND_HEARTBEAT:
      if (!core->usb_ready) {
        return false;
      }
      core->heartbeat_received = true;
      core->last_heartbeat_ms = now_ms;
      evaluate(core, now_ms);
      return true;
    case JPBB_COMMAND_SET:
    case JPBB_COMMAND_STREAM:
      if (command->servo_us < core->calibration.servo_min_us ||
          command->servo_us > core->calibration.servo_max_us ||
          command->esc_us < core->calibration.esc_min_us ||
          command->esc_us > core->calibration.esc_max_us) {
        core->host_faults |= REV6_FAULT_COMMAND_VALUE;
        disarm(core, true);
        evaluate(core, now_ms);
        return false;
      }
      if (!core->state.output_enabled || !core->usb_ready ||
          !host_permitted(core, now_ms)) {
        return false;
      }
      core->desired_servo_us = command->servo_us;
      core->desired_esc_us = command->esc_us;
      core->command_received = true;
      core->last_command_ms = now_ms;
      core->cli_staged = true;
      if (command->servo_us == 1500U && command->esc_us == 1500U) {
        core->host_faults = 0U;
      }
      evaluate(core, now_ms);
      return true;
    case JPBB_COMMAND_AUTO:
      if (!core->state.output_enabled || !core->usb_ready ||
          !host_permitted(core, now_ms) || !core->cli_staged ||
          !core->command_received ||
          !fresh(now_ms, core->last_command_ms, REV6_COMMAND_TIMEOUT_MS) ||
          core->desired_servo_us != 1500U || core->desired_esc_us != 1500U) {
        return false;
      }
      core->host_armed = true;
      core->heartbeat_received = true;
      core->last_heartbeat_ms = now_ms;
      core->host_faults = 0U;
      evaluate(core, now_ms);
      return core->host_armed;
    case JPBB_COMMAND_HOST_FRAME: {
      const uint16_t allowed = JPBB_HOST_FLAG_COMMAND_VALID |
                               JPBB_HOST_FLAG_HOST_REQUEST;
      uint16_t servo = 1500U;
      uint16_t esc = 1500U;
      const bool valid = (command->flags & JPBB_HOST_FLAG_COMMAND_VALID) != 0U;
      const bool request = (command->flags & JPBB_HOST_FLAG_HOST_REQUEST) != 0U;
      if ((command->flags & (uint16_t)~allowed) != 0U ||
          (valid && !host_pwm(&core->calibration, command, &servo, &esc))) {
        core->host_faults |= REV6_FAULT_COMMAND_VALUE;
        disarm(core, true);
        evaluate(core, now_ms);
        return false;
      }
      if (!core->state.output_enabled || !core->usb_ready) {
        disarm(core, true);
        evaluate(core, now_ms);
        return false;
      }
      core->heartbeat_received = true;
      core->last_heartbeat_ms = now_ms;
      core->cli_staged = false;
      if (!valid || !request) {
        disarm(core, true);
        if (valid && neutral_frame(command)) {
          core->host_faults = 0U;
        }
        evaluate(core, now_ms);
        return true;
      }
      if (!host_permitted(core, now_ms)) {
        disarm(core, true);
        evaluate(core, now_ms);
        return false;
      }
      if (!core->host_armed && !neutral_frame(command)) {
        /* Never stage motion for a later automatic arm. */
        return false;
      }
      core->host_armed = true;
      core->desired_servo_us = servo;
      core->desired_esc_us = esc;
      core->command_received = true;
      core->last_command_ms = now_ms;
      if (neutral_frame(command)) {
        core->host_faults = 0U;
      }
      evaluate(core, now_ms);
      return core->host_armed;
    }
    case JPBB_COMMAND_INVALID:
    default:
      return false;
  }
}

const rev6_core_output_t *rev6_core_output(const rev6_core_t *core) {
  return core == NULL ? NULL : &core->state;
}
