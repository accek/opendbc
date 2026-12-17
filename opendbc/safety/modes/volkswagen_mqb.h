#ifndef SAFETY_MODES_VOLKSWAGEN_MQB_H
#define SAFETY_MODES_VOLKSWAGEN_MQB_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/volkswagen_common.h"

// longitudinal limits
// acceleration in m/s2 * 1000 to avoid floating point math
static const LongitudinalLimits VOLKSWAGEN_MQB_LONG_LIMITS = {
  .max_accel = 2000,
  .min_accel = -3500,
  .inactive_accel = 3010,  // VW sends one increment above the max range when inactive
};

// acspilot: allow accel control for a short time after long is disabled. Rejecting even occasional
// messages ultimately causes the stock ACC module to fault. The grace timer is refreshed while
// controls_allowed (ignoring gas_pressed), which also keeps accel valid while the driver overrides
// with the gas pedal (the TSK requires a valid accel input when gas is pressed).
#define VOLKSWAGEN_MQB_ACC_CHECKS_GRACE_PERIOD_US 50000U  // 50ms

// acspilot: counters of ACC messages are tracked across forwarded-stock and openpilot-injected
// transmissions so that switching between the two never produces a duplicate or stale counter (which
// would fault the stock ACC module). The destination bus is used as the key.
//
// Gaps are tolerated. A frame can legitimately go missing: the harness relay opening at the safety
// mode switch corrupts whatever is on the wire, and the card skips a stock frame when it lags. The
// stock ECUs tolerate an isolated missing counter. Demanding exactly last+1 instead blocked the whole
// stream until the 4-bit counter wrapped (16 frames, 320 ms at 50 Hz): the radar then lost TSK_06 and
// faulted for 2 s, and when ACC_06/ACC_07 stalled too the ESP latched an ACC-message-consistency fault
// (ESP_08.ESP_Konsistenz_ACC_Botschaft) that kept the radar faulted until the next ignition cycle.
//
// The counters themselves live in SafetyState: every hook runs once per redundant copy, so shared
// state would make the second run see the first one's frame as a duplicate.
#define VOLKSWAGEN_MQB_COUNTER_MAX_GAP 8U

static bool volkswagen_mqb_longitudinal_accel_checks(int desired_accel) {
  bool violation = longitudinal_accel_checks(desired_accel, VOLKSWAGEN_MQB_LONG_LIMITS);
  // acspilot: within the grace period, still allow accel that stays inside the hard accel bounds
  if (safety_get_ts_elapsed(safety_ts, safety.volkswagen_mqb_long_allowed_last_ts) < VOLKSWAGEN_MQB_ACC_CHECKS_GRACE_PERIOD_US) {
    violation = violation && safety_max_limit_check(desired_accel, VOLKSWAGEN_MQB_LONG_LIMITS.max_accel, VOLKSWAGEN_MQB_LONG_LIMITS.min_accel);
  }
  return violation;
}

static bool volkswagen_mqb_long_counter_check_and_update(const CANPacket_t *msg, uint8_t tx_bus) {
  // NB: ACC_13 (cluster speed HUD) is intentionally absent -- it carries no counter signal, so the
  // check would read static data bits and spuriously block it after the first frame.
  static const struct {
    uint32_t addr;
    uint8_t bus;
  } VOLKSWAGEN_MQB_COUNTER_MSGS[VOLKSWAGEN_MQB_COUNTER_SLOTS] = {
    {MSG_ACC_02, 0U},
    {MSG_ACC_04, 0U},
    {MSG_ACC_06, 0U},
    {MSG_ACC_07, 0U},
    {MSG_TSK_06, 2U},
  };

  bool valid = true;
  for (int i = 0; i < VOLKSWAGEN_MQB_COUNTER_SLOTS; i++) {
    if ((msg->addr == VOLKSWAGEN_MQB_COUNTER_MSGS[i].addr) && (tx_bus == VOLKSWAGEN_MQB_COUNTER_MSGS[i].bus)) {
      MqbCounterState *state = &safety.volkswagen_mqb_counters[i];
      const uint8_t counter = volkswagen_mxb_get_counter(msg);
      // How far this frame is ahead of the last accepted counter, modulo 16. 0 is a duplicate and
      // 9..15 is a stale frame behind the slot (e.g. openpilot's late copy of a frame the stock ACC
      // just forwarded): both are rejected. Any other gap is accepted and resyncs the slot.
      const uint8_t delta = (counter - state->last_counter) & 0xFU;
      valid = !state->seen || ((delta != 0U) && (delta <= VOLKSWAGEN_MQB_COUNTER_MAX_GAP));
      if (valid) {
        state->seen = true;
        state->last_counter = counter;
      }
    }
  }
  return valid;
}

static safety_config volkswagen_mqb_init(uint16_t param) {
  // Transmit of GRA_ACC_01 is allowed on bus 0 and 2 to keep compatibility with gateway and camera integration
  // MSG_LH_EPS_03: openpilot needs to replace apparent driver steering input torque to pacify VW Emergency Assist
  // acspilot: messages replaced by the fwd hook use disable_static_blocking so that the hook stays
  // authoritative (it forwards everything until openpilot sends its first message, then blocks selectively).
  static const CanMsg VOLKSWAGEN_MQB_STOCK_TX_MSGS[] = {
    {MSG_HCA_01, 0, 8, .check_relay = true, .disable_static_blocking = true},
    {MSG_GRA_ACC_01, 0, 8, .check_relay = false},
    {MSG_GRA_ACC_01, 2, 8, .check_relay = false},
    {MSG_LDW_02, 0, 8, .check_relay = true, .disable_static_blocking = true},
    {MSG_LH_EPS_03, 2, 8, .check_relay = true, .disable_static_blocking = true},
  };

  static const CanMsg VOLKSWAGEN_MQB_LONG_TX_MSGS[] = {
    {MSG_HCA_01, 0, 8, .check_relay = true, .disable_static_blocking = true},
    {MSG_GRA_ACC_01, 2, 8, .check_relay = false},
    {MSG_LDW_02, 0, 8, .check_relay = false},
    {MSG_LH_EPS_03, 2, 8, .check_relay = false},
    {MSG_TSK_06, 2, 8, .check_relay = false},
    {MSG_ACC_02, 0, 8, .check_relay = false},
    {MSG_ACC_04, 0, 8, .check_relay = false},
    {MSG_ACC_06, 0, 8, .check_relay = false},
    {MSG_ACC_07, 0, 8, .check_relay = false},
    {MSG_ACC_13, 0, 8, .check_relay = false},
  };

#define VOLKSWAGEN_MQB_COMMON_RX_CHECKS \
    {.msg = {{MSG_ESP_19, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{MSG_LH_EPS_03, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{MSG_ESP_05, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{MSG_TSK_06, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{MSG_MOTOR_20, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{MSG_MOTOR_14, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{MSG_GRA_ACC_01, 0, 8, 33U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

  static const RxCheck volkswagen_mqb_rx_checks[] = {
    VOLKSWAGEN_MQB_COMMON_RX_CHECKS
  };

  // acspilot: with openpilot longitudinal the car has the stock ACC radar, whose messages on the camera
  // bus are monitored to track the stock-ACC-override handoff, so additionally require them. Cars without
  // openpilot long don't run the override and may not even have these messages.
  static const RxCheck volkswagen_mqb_long_rx_checks[] = {
    VOLKSWAGEN_MQB_COMMON_RX_CHECKS
    {.msg = {{MSG_ACC_02, 2, 8, 17U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_ACC_04, 2, 8, 17U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_ACC_06, 2, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MSG_ACC_07, 2, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  volkswagen_common_init();

  // the grace period starts expired
  safety.volkswagen_mqb_long_allowed_last_ts = safety_ts - VOLKSWAGEN_MQB_ACC_CHECKS_GRACE_PERIOD_US;

#ifdef ALLOW_DEBUG
  safety_setup.volkswagen_longitudinal = GET_FLAG(param, FLAG_VOLKSWAGEN_LONG_CONTROL);
#else
  SAFETY_UNUSED(param);
#endif

  return safety_setup.volkswagen_longitudinal ? BUILD_SAFETY_CFG(volkswagen_mqb_long_rx_checks, VOLKSWAGEN_MQB_LONG_TX_MSGS) : \
                                   BUILD_SAFETY_CFG(volkswagen_mqb_rx_checks, VOLKSWAGEN_MQB_STOCK_TX_MSGS);
}

static void volkswagen_mqb_rx_hook(const CANPacket_t *msg) {
  // Update in-motion state by sampling wheel speeds
  if (msg_matches(msg, MSG_ESP_19, 0U)) {
    // Check all wheel speeds for any movement
    // Signals: ESP_19.ESP_[HL|HR|VL|VR]_Radgeschw_02
    uint32_t hl = GET_BYTES_LE(msg, 0, 2);
    uint32_t hr = GET_BYTES_LE(msg, 2, 2);
    uint32_t vl = GET_BYTES_LE(msg, 4, 2);
    uint32_t vr = GET_BYTES_LE(msg, 6, 2);
    safety.vehicle_moving = (hl | hr | vl | vr) != 0U;
  }

  // Update driver input torque samples
  // Signal: LH_EPS_03.EPS_Lenkmoment (absolute torque)
  // Signal: LH_EPS_03.EPS_VZ_Lenkmoment (direction)
  if (msg_matches(msg, MSG_LH_EPS_03, 0U)) {
    update_sample(&safety.torque_driver, volkswagen_mlb_mqb_driver_input_torque(msg));
  }

  if (msg_matches(msg, MSG_TSK_06, 0U)) {
    uint8_t tsk_status = msg->data[3] & 0x7U;
    volkswagen_tsk_status_check((int)tsk_status, !safety_setup.volkswagen_longitudinal);
  }

  if (msg_matches(msg, MSG_GRA_ACC_01, 0U)) {
    // If using openpilot longitudinal, enter controls on falling edge of Set or Resume with main switch on
    // Signal: GRA_ACC_01.GRA_Tip_Setzen
    // Signal: GRA_ACC_01.GRA_Tip_Wiederaufnahme
    if (safety_setup.volkswagen_longitudinal) {
      volkswagen_set_resume_check(GET_BIT(msg, 16U), GET_BIT(msg, 19U));
    }
    // Always exit controls on rising edge of Cancel
    // Signal: GRA_ACC_01.GRA_Abbrechen
    if (GET_BIT(msg, 13U)) {
      exit_controls();
    }
  }

  // Signal: Motor_20.MO_Fahrpedalrohwert_01
  if (msg_matches(msg, MSG_MOTOR_20, 0U)) {
    safety.gas_pressed = ((GET_BYTES_LE(msg, 0, 4) >> 12) & 0xFFU) != 0U;
  }

  // Signal: Motor_14.MO_Fahrer_bremst (ECU detected brake pedal switch F63)
  if (msg_matches(msg, MSG_MOTOR_14, 0U)) {
    safety.volkswagen_brake_pedal_switch = GET_BIT(msg, 28U);
  }

  // Signal: ESP_05.ESP_Fahrer_bremst (ESP detected driver brake pressure above platform specified threshold)
  if (msg_matches(msg, MSG_ESP_05, 0U)) {
    safety.volkswagen_brake_pressure_detected = GET_BIT(msg, 26U);
  }

  safety.brake_pressed = safety.volkswagen_brake_pedal_switch || safety.volkswagen_brake_pressure_detected;

  // acspilot: track the last time longitudinal was allowed (with gas override) for the accel grace period
  if (safety.controls_allowed) {
    safety.volkswagen_mqb_long_allowed_last_ts = safety_ts;
  } else if (safety_get_ts_elapsed(safety_ts, safety.volkswagen_mqb_long_allowed_last_ts) > VOLKSWAGEN_MQB_ACC_CHECKS_GRACE_PERIOD_US) {
    // Keep the elapsed time pinned at the end of the grace period to prevent timer wraparound from re-enabling it
    safety.volkswagen_mqb_long_allowed_last_ts = safety_ts - VOLKSWAGEN_MQB_ACC_CHECKS_GRACE_PERIOD_US;
  } else {
    // still in the grace period
  }
}

static bool volkswagen_mqb_tx_hook(const CANPacket_t *msg) {
  // lateral limits
  const TorqueSteeringLimits VOLKSWAGEN_MQB_STEERING_LIMITS = {
    .max_torque = 300,             // 3.0 Nm (EPS side max of 3.0Nm with fault if violated)
    .max_rt_delta = 75,            // 4 max rate up * 50Hz send rate * 250000 RT interval / 1000000 = 50 ; 50 * 1.5 for safety pad = 75
    .max_rate_up = 4,              // 2.0 Nm/s RoC limit (EPS rack has own soft-limit of 5.0 Nm/s)
    .max_rate_down = 10,           // 5.0 Nm/s RoC limit (EPS rack has own soft-limit of 5.0 Nm/s)
    .driver_torque_allowance = 80,
    .driver_torque_multiplier = 3,
    .type = TorqueDriverLimited,
  };

  bool tx = true;

  // acspilot: once openpilot has attempted any transmission, stop blindly forwarding stock messages
  safety.volkswagen_mqb_tx_attempted = true;

  // Safety check for HCA_01 Heading Control Assist torque
  if (msg->addr == MSG_HCA_01) {
    int desired_torque = volkswagen_mlb_mqb_steering_control_torque(msg);
    bool steer_req = GET_BIT(msg, 30U);

    if (steer_torque_cmd_checks(desired_torque, steer_req, VOLKSWAGEN_MQB_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // Safety check for both ACC_06 and ACC_07 acceleration requests
  // To avoid floating point math, scale upward and compare to pre-scaled safety m/s2 boundaries
  if ((msg->addr == MSG_ACC_06) || (msg->addr == MSG_ACC_07)) {
    int desired_accel = 0;

    if (msg->addr == MSG_ACC_06) {
      // Signal: ACC_06.ACC_Sollbeschleunigung_02 (acceleration in m/s2, scale 0.005, offset -7.22)
      desired_accel = from_offset((GET_BYTES_LE(msg, 3, 2) & 0x7FFU) * 5U, 7220);
    } else {
      // acspilot: ACC_07.ACC_Folgebeschl carries the follow controller's demand, as the stock radar does, so it is
      // not enforced inactive
      // Signal: ACC_07.ACC_Sollbeschleunigung_02 (acceleration in m/s2, scale 0.005, offset -7.22)
      desired_accel = from_offset(((GET_BYTES_LE(msg, 6, 2) >> 5) & 0x7FFU) * 5U, 7220);
    }

    if (volkswagen_mqb_longitudinal_accel_checks(desired_accel)) {
      tx = false;
    }
  }

  // FORCE CANCEL: ensuring that only the cancel button press is sent when controls are off.
  // This avoids unintended engagements while still allowing resume spam
  // acspilot: with openpilot longitudinal, the buttons go to the stock ACC only, which the carcontroller drives
  // through them (set/resume/accel/decel) during a stock-ACC override.
  if ((msg->addr == MSG_GRA_ACC_01) && !safety.controls_allowed && !safety_setup.volkswagen_longitudinal) {
    // disallow resume and set: bits 16 and 19
    if ((msg->data[2] & 0x9U) != 0U) {
      tx = false;
    }
  }

  // acspilot: do not allow injecting ACC messages out of counter sequence with the forwarded stock ones
  if (safety_setup.volkswagen_longitudinal && tx) {
    tx = volkswagen_mqb_long_counter_check_and_update(msg, msg->bus);
  }

  return tx;
}

static bool volkswagen_mqb_fwd_hook(const CANPacket_t *msg) {
  const bool longitudinal = safety_setup.volkswagen_longitudinal;
  bool block_msg = false;

  // If we didn't attempt any tx yet, just forward everything until we send the first message.
  if (safety.volkswagen_mqb_tx_attempted) {
    if (msg->bus == 0U) {
      // openpilot needs to replace apparent driver steering input torque to pacify VW Emergency Assist
      const bool is_eps = msg->addr == MSG_LH_EPS_03;
      // openpilot needs to replace ACC control input to ensure that the stock ACC is never active, yet monitoring
      const bool is_buttons = longitudinal && (msg->addr == MSG_GRA_ACC_01);
      // openpilot needs to replace ACC feedback from TSK so that stock ACC would not fault
      const bool is_tsk = longitudinal && (msg->addr == MSG_TSK_06) && !safety.volkswagen_mqb_stock_acc_engaged;
      block_msg = is_eps || is_buttons || is_tsk;
    }

    if (msg->bus == 2U) {
      if (longitudinal && (msg->addr == MSG_ACC_06)) {
        // Signal: ACC_06.ACC_Status_ACC
        const uint8_t acc_status = (msg->data[7] >> 4) & 0x7U;
        // Signal: ACC_06.ACC_Sollbeschleunigung_02
        const int desired_accel = from_offset((GET_BYTES_LE(msg, 3, 2) & 0x7FFU) * 5U, 7220);
        const bool requesting = ((acc_status == 3U) || (acc_status == 4U)) && (desired_accel < VOLKSWAGEN_MQB_LONG_LIMITS.inactive_accel);
        safety.volkswagen_mqb_stock_acc_engaged = requesting || (acc_status >= 5U);
      }

      // openpilot takes over LKAS steering control and related HUD messages from the camera
      const bool is_lkas = (msg->addr == MSG_HCA_01) || (msg->addr == MSG_LDW_02);
      // openpilot takes over acceleration/braking control and related HUD messages from the stock ACC radar
      const bool is_acc = (msg->addr == MSG_ACC_02) || (msg->addr == MSG_ACC_04) || (msg->addr == MSG_ACC_06) ||
                          (msg->addr == MSG_ACC_07) || (msg->addr == MSG_ACC_13);
      block_msg = is_lkas || (longitudinal && is_acc && !safety.volkswagen_mqb_stock_acc_engaged);
    }
  }

  // Keep the shared counter slots in sync with the forwarded stock frames so that a later openpilot
  // injection never duplicates one, and block a forwarded frame only when it would itself duplicate
  // (or fall behind) what was just sent on the destination bus.
  if (longitudinal && !block_msg) {
    block_msg = !volkswagen_mqb_long_counter_check_and_update(msg, (msg->bus == 0U) ? 2U : 0U);
  }

  return block_msg;
}

static const safety_hooks volkswagen_mqb_hooks = {
  .init = volkswagen_mqb_init,
  .rx = volkswagen_mqb_rx_hook,
  .tx = volkswagen_mqb_tx_hook,
  .fwd = volkswagen_mqb_fwd_hook,
  .get_counter = volkswagen_mxb_get_counter,
  .get_checksum = volkswagen_mxb_get_checksum,
  .compute_checksum = volkswagen_mxb_compute_crc,
};

#endif  // SAFETY_MODES_VOLKSWAGEN_MQB_H
