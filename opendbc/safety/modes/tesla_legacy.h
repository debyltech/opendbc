#ifndef SAFETY_MODES_TESLA_LEGACY_H
#define SAFETY_MODES_TESLA_LEGACY_H

#include "opendbc/safety/declarations.h"

// Tesla Model S/X HW1, HW2 and HW3 (Tinkla legacy port). The RX checks and TX whitelist of the config picked in
// init decide which messages reach the hooks; tesla_legacy_external_panda and tesla_legacy_hw1 name that config.

// Party bus (2) -> chassis bus (0): every frame is sent on, as Tinkla did, except APS_eacMonitor, which openpilot
// sends itself on the internal HW2/HW3 panda
static void tesla_legacy_handle_forwarding(const CANPacket_t *msg) {
  const bool eac_monitor = (msg->addr == 0x27dU) && !safety_setup.tesla_legacy_external_panda && !safety_setup.tesla_legacy_hw1;
  if ((msg->bus == 2U) && !eac_monitor) {
    CANPacket_t pkt = {0};
    pkt.extended = msg->extended;
    pkt.bus = 0U;
    pkt.addr = msg->addr;
    pkt.data_len_code = msg->data_len_code;
    for (uint32_t i = 0U; i < GET_LEN(msg); i++) {
      pkt.data[i] = msg->data[i];
    }
    can_set_checksum(&pkt);
    can_send(&pkt, 0U, true);
  }
}

static void tesla_legacy_rx_hook(const CANPacket_t *msg) {
  // Steering angle: (0.1 * val) - 819.2 in deg. (HW1-3 internal)
  if (msg->addr == 0x370U) {
    // Store it 1/10 deg to match steering request
    const int angle_meas_new = from_offset(GET_BYTES_BE(msg, 4, 2) & 0x3FFFU, 8192);
    update_sample(&safety.angle_meas, angle_meas_new);

    const uint8_t hands_on_level = msg->data[4] >> 6;  // handsOnLevel
    const uint8_t eac_status = msg->data[6] >> 5;      // eacStatus
    const uint8_t eac_error_code = msg->data[2] >> 4;  // eacErrorCode

    // Disengage on normal user override, or if high angle rate fault from user overriding extremely quickly
    safety.steering_disengage = (hands_on_level >= 3U) || ((eac_status == 0U) && (eac_error_code == 9U));
  }

  // Vehicle speed (ESP_B: ESP_vehicleSpeed), on the chassis bus: (0.01 * val) in kph (HW1-3 internal)
  if (msg->addr == 0x155U) {
    const float speed = (float)GET_BYTES_BE(msg, 5, 2) * 0.01f * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED(speed);
  }

  // Gas pressed: DI_torque1, 0x106 on the external panda, 0x108 on HW1
  if ((msg->addr == 0x106U) || (msg->addr == 0x108U)) {
    safety.gas_pressed = msg->data[6] != 0U;
  }

  // Brake: 0x1f8 on the external panda, BrakeMessage (0x20a) otherwise
  if ((msg->addr == 0x1f8U) || (msg->addr == 0x20aU)) {
    safety.brake_pressed = ((msg->data[0] >> 2) & 0x03U) != 1U;
  }

  // Cruise state: DI_state, 0x256 on the external panda, 0x368 otherwise
  if ((msg->addr == 0x256U) || (msg->addr == 0x368U)) {
    const uint8_t cruise_state = (msg->data[1] >> 4) & 0x07U;
    const bool cruise_engaged = (cruise_state == 2U) ||  // ENABLED
                                (cruise_state == 3U) ||  // STANDSTILL
                                (cruise_state == 4U) ||  // OVERRIDE
                                (cruise_state == 6U) ||  // PRE_FAULT
                                (cruise_state == 7U);    // PRE_CANCEL
    safety.vehicle_moving = cruise_state != 3U;  // STANDSTILL
    pcm_cruise_check(cruise_engaged);
  }

  // DAS_control on bus 2 (0x2bf on the external panda, 0x2b9 on HW1): "AEB_ACTIVE"
  if ((msg->addr == 0x2bfU) || (msg->addr == 0x2b9U)) {
    safety.tesla_stock_aeb = (msg->data[2] & 0x03U) == 1U;
  }

  // DAS_steeringControl on bus 2 (HW1-3 internal)
  if (msg->addr == 0x488U) {
    const bool tesla_stock_lkas_now = (msg->data[2] >> 6) == 2U;  // "LANE_KEEP_ASSIST"
    tesla_latch_rising_edge(tesla_stock_lkas_now, &safety.tesla_stock_lkas_prev, &safety.tesla_stock_lkas, safety.controls_allowed);
  }
}

static bool tesla_legacy_tx_hook(const CANPacket_t *msg) {
  const AngleSteeringLimits TESLA_STEERING_LIMITS = {
    .max_angle = 3600,  // 360 deg, EPAS faults above this
    .angle_deg_to_can = 10.f,
    .frequency = 50U,
  };

  // NOTE: based off TESLA_MODEL_S_HW3 to match openpilot
  const AngleSteeringParams TESLA_LEGACY_STEERING_PARAMS = {
    .slip_factor = -0.0005666493436310427f,  // calc_slip_factor(VM)
    .steer_ratio = 15.f,
    .wheelbase = 2.96f,
  };

  const LongitudinalLimits TESLA_LONG_LIMITS = {
    .max_accel = 425,       // 2 m/s^2
    .min_accel = 288,       // -3.48 m/s^2
    .inactive_accel = 375,  // 0. m/s^2
  };

  bool violation = false;

  // Steering control: (0.1 * val) - 1638.35 in deg. (HW1-3 internal)
  if (msg->addr == 0x488U) {
    // We use 1/10 deg as a unit here
    const int desired_angle = from_offset(GET_BYTES_BE(msg, 0, 2) & 0x7FFFU, 16384);
    const uint8_t steer_control_type = msg->data[2] >> 6;
    const bool steer_control_enabled = steer_control_type == 1U;  // ANGLE_CONTROL
    const bool angle_violation = steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, TESLA_STEERING_LIMITS, TESLA_LEGACY_STEERING_PARAMS);

    // only NONE or ANGLE_CONTROL, and no steering while stock LKAS is active
    violation = angle_violation || (steer_control_type > 1U) || safety.tesla_stock_lkas;
  }

  // DAS_control: longitudinal control message (0x2bf on the external panda, 0x2b9 on HW1)
  if ((msg->addr == 0x2bfU) || (msg->addr == 0x2b9U)) {
    // No AEB events may be sent by openpilot, and no long/cancel messages while the stock AEB system is active
    violation = ((msg->data[2] & 0x03U) != 0U) || safety.tesla_stock_aeb;

    const uint32_t raw_accel_max_bits = (GET_BYTES_LE(msg, 5, 2) >> 4) & 0x1FFU;
    const uint32_t raw_accel_min_bits = (GET_BYTES_LE(msg, 4, 2) >> 3) & 0x1FFU;
    const int raw_accel_max = (int)raw_accel_max_bits;
    const int raw_accel_min = (int)raw_accel_min_bits;

    // Prevent both acceleration from being negative, as this could cause the car to reverse after coming to standstill
    if ((raw_accel_max < TESLA_LONG_LIMITS.inactive_accel) && (raw_accel_min < TESLA_LONG_LIMITS.inactive_accel)) {
      violation = true;
    }

    // Don't allow any acceleration limits above the safety limits
    const bool max_accel_violation = longitudinal_accel_checks(raw_accel_max, TESLA_LONG_LIMITS);
    const bool min_accel_violation = longitudinal_accel_checks(raw_accel_min, TESLA_LONG_LIMITS);
    violation = violation || max_accel_violation || min_accel_violation;
  }

  return !violation;
}

static bool tesla_legacy_fwd_hook(int bus_num, int addr) {
  // HW1/HW2/HW3: allow default bus 0<->2 forwarding for chassis<->party CAN
  // bridging. Selectively block forwarding of messages that openpilot TXs
  // (so stock doesn't overwrite OP's commands), unless stock is actively in
  // LKAS/AEB (which preserves safety-critical passthrough).
  //
  // Each hardware variant has different TX whitelist:
  //   HW1 internal:  0x488 (DAS_steer) + 0x2b9 (DAS_control)
  //   HW2/3 internal: 0x488 (DAS_steer) + 0x27d (APS_eacMonitor)
  //   HW2/3 external: 0x2bf (DAS_control only)
  const bool external = safety_setup.tesla_legacy_external_panda;
  const bool hw1 = safety_setup.tesla_legacy_hw1;
  bool block = false;
  if (bus_num == 2) {
    // DAS_steeringControl: OP TXs on all internal variants. Block unless stock LKAS is active (yield to stock LKAS).
    const bool das_steering = (addr == 0x488) && !external && !safety.tesla_stock_lkas;
    // APS_eacMonitor: OP TXs on HW2/HW3 internal only, and stock doesn't send it: always blocked.
    // Matches Lukas's original tesla_raven_fwd_hook (unconditional block).
    const bool eac_monitor = (addr == 0x27d) && !external && !hw1;
    // DAS_control: OP TXs on HW1 (0x2b9) or the external panda (0x2bf). Block unless stock AEB is active.
    const int das_control_addr = external ? 0x2bf : 0x2b9;
    const bool das_control = (external || hw1) && (addr == das_control_addr) && !safety.tesla_stock_aeb;
    block = das_steering || eac_monitor || das_control;
  }
  return block;
}

static safety_config tesla_legacy_init(uint16_t param) {
  const uint16_t TESLA_FLAG_EXTERNAL_PANDA = 2U;
  const uint16_t TESLA_FLAG_HW1 = 4U;
  const uint16_t TESLA_FLAG_HW2 = 8U;
  const uint16_t TESLA_FLAG_HW3 = 16U;

  // AP1+ message arrays
  static const CanMsg TESLA_TX_LEGACY_MSGS[] = {
    {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},  // DAS_steeringControl
    {0x27D, 0, 3, .check_relay = true, .disable_static_blocking = true},  // APS_eacMonitor
  };

  static const CanMsg TESLA_LEGACY_PT_MSGS[] = {
    {0x2bf, 0, 8, .check_relay = true, .disable_static_blocking = true},  // DAS_control
  };

  static const CanMsg TESLA_TX_LEGACY_HW1_MSGS[] = {
    {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},  // DAS_steeringControl
    {0x2b9, 0, 8, .check_relay = true, .disable_static_blocking = true},  // DAS_control
  };

  // AP1+ RX check arrays
  static const RxCheck tesla_legacy_pt_rx_checks[] = {
    {.msg = {{0x106, 0, 8, 100U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},  // DI_torque1
    {.msg = {{0x1f8, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // BrakeMessage
    {.msg = {{0x2bf, 2, 8, 25U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DAS_control
    {.msg = {{0x256, 0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DI_state
  };

  static const RxCheck tesla_legacy_hw1_rx_checks[] = {
    {.msg = {{0x108, 0, 8, 100U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},  // DI_torque1
    {.msg = {{0x2b9, 2, 8, 25U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DAS_control
    {.msg = {{0x370, 0, 8, 25U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // EPAS_sysStatus (25hz)
    {.msg = {{0x155, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // ESP_private1
    {.msg = {{0x20a, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // BrakeMessage
    {.msg = {{0x368, 0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DI_state
    {.msg = {{0x488, 2, 4, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DAS_steeringControl
  };

  static const RxCheck tesla_legacy_hw2_rx_checks[] = {
    {.msg = {{0x370, 0, 8, 25U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // EPAS_sysStatus (25hz)
    {.msg = {{0x155, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // ESP_private1
    {.msg = {{0x20a, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // BrakeMessage
    {.msg = {{0x368, 0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DI_state
    {.msg = {{0x488, 2, 4, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DAS_steeringControl
  };

  static const RxCheck tesla_legacy_hw3_rx_checks[] = {
    {.msg = {{0x370, 0, 8, 100U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // EPAS_sysStatus (100hz)
    {.msg = {{0x155, 1, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // ESP_private1
    {.msg = {{0x20a, 1, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // BrakeMessage
    {.msg = {{0x368, 1, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DI_state
    {.msg = {{0x488, 2, 4, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DAS_steeringControl
  };

  const bool hw3 = GET_FLAG(param, TESLA_FLAG_HW3);
  safety_setup.tesla_legacy_external_panda = GET_FLAG(param, TESLA_FLAG_EXTERNAL_PANDA) && (hw3 || GET_FLAG(param, TESLA_FLAG_HW2));
  safety_setup.tesla_legacy_hw1 = !safety_setup.tesla_legacy_external_panda && !hw3 && GET_FLAG(param, TESLA_FLAG_HW1);

  // Default: HW2
  safety_config ret = BUILD_SAFETY_CFG(tesla_legacy_hw2_rx_checks, TESLA_TX_LEGACY_MSGS);
  if (safety_setup.tesla_legacy_external_panda) {
    ret = BUILD_SAFETY_CFG(tesla_legacy_pt_rx_checks, TESLA_LEGACY_PT_MSGS);
  } else if (hw3) {
    ret = BUILD_SAFETY_CFG(tesla_legacy_hw3_rx_checks, TESLA_TX_LEGACY_MSGS);
  } else if (safety_setup.tesla_legacy_hw1) {
    ret = BUILD_SAFETY_CFG(tesla_legacy_hw1_rx_checks, TESLA_TX_LEGACY_HW1_MSGS);
  } else {
    // HW2
  }
  return ret;
}

const safety_hooks tesla_legacy_hooks = {
  .init = tesla_legacy_init,
  .rx = tesla_legacy_rx_hook,
  .rx_all = tesla_legacy_handle_forwarding,  // party bus frames are forwarded by hand
  .tx = tesla_legacy_tx_hook,
  .fwd = tesla_legacy_fwd_hook,
};

#endif  // SAFETY_MODES_TESLA_LEGACY_H
