#ifndef SAFETY_MODES_TESLA_PREAP_H
#define SAFETY_MODES_TESLA_PREAP_H

// ============================================
// SAFETY_TESLA_PREAP — Pre-Autopilot Tesla Model S (2012-2014)
// ============================================
//
// Standalone safety mode for Pre-AP Tesla Model S. These cars have NO
// Autopilot ECU, NO harness relay, and a different EPAS/CAN layout than
// HW1+ Teslas. This is the spiritual successor to Tinkla (Boggyver's
// Pre-AP openpilot fork, tesla_unity_betaC3 branch).
//
// WHY check_relay=false AND disable_static_blocking=true:
//
//   Pre-AP has no harness relay hardware. Standard openpilot uses a relay
//   on the harness to switch between stock AP ECU and openpilot — when
//   openpilot is not active, the relay routes CAN to the stock ECU. On
//   Pre-AP there is no AP ECU and no relay; the panda connects directly
//   to the car's CAN bus. Setting check_relay=true would cause the panda
//   to falsely detect a "relay malfunction" and block ALL TX permanently.
//   disable_static_blocking=true is required for the same reason — without
//   a relay, the panda's static blocking logic (which assumes relay state)
//   would incorrectly block messages.
//
//   Tinkla handled this identically via generic_rx_checks(false) in the
//   older panda API, with the comment "PreAP has no relay" (safety_tesla.h
//   line 1071, tesla_unity_betaC3 branch).
//
// WHY ignore_checksum=true AND ignore_counter=true on RX:
//
//   Pre-AP EPAS firmware uses a byte-sum checksum, but the exact algorithm
//   has not been fully verified against all firmware versions. A checksum
//   mismatch caused a silent 21-second steering dropout during testing.
//   Tinkla's RX checks also had no checksum/counter validation. Once the
//   checksum algorithm is verified across all Pre-AP EPAS firmware versions,
//   these can be re-enabled, with get_checksum/compute_checksum/get_counter hooks.
//
// ALL ACTUAL SAFETY CHECKS REMAIN FULLY ACTIVE:
//   - Steering angle + rate limits via steer_angle_cmd_checks_vm()
//   - controls_allowed gating on all actuation TX
//   - Disengage on hands-on override (level >= 2)
//   - Disengage on EPAS error codes 6-9
//   - Disengage on door open, gear out of Drive
//   - Disengage on stalk cancel (with 600ms echo filter)
//   - AEB events blocked from openpilot
//   - EPB_epasControl mode validation
//   - Pedal TX gated by PREAP_FLAG_ENABLE_PEDAL + get_longitudinal_allowed()
//
// All state is in SafetyState and SafetySetup (declarations.h), so both safety copies decide alike.

#include "opendbc/safety/declarations.h"

// ============================================
// Safety param flags
// ============================================

#define PREAP_FLAG_ENABLE_PEDAL         1U
#define PREAP_FLAG_RADAR_EMULATION      2U
// Bit 2 is a leftover (radar behind the nosecone): the position comes from host 0x560.
// Gas override "faster only": while the driver presses, ENABLE=1 is allowed only with GAS_COMMAND >= their pedal,
// so the output is the higher of the two and a light press can't slow the car
#define PREAP_FLAG_GAS_FASTER_ONLY      8U
#define PREAP_FLAG_PEDAL_BUS_ZERO       32U
#define PREAP_FLAG_PEDAL_CALIBRATION    64U
// Flexible co-op steering: an EPAS hands-on abort pauses steering (host side) instead of dropping controls
#define PREAP_FLAG_COOP_FLEXIBLE        128U

#define PREAP_GEAR_NEUTRAL 3U
#define PREAP_GEAR_DRIVE 4U

// Host->panda donor config. 0x560 never goes on the car; the tx hook consumes it.
// Layout matches Tinkla 0.6.6 create_radar_VIN_msg.
#define PREAP_RADAR_VIN_ADDR 0x560U
#define PREAP_RADAR_UDS_ADDR 0x641U
#define PREAP_RADAR_VIN_LEN 17

// ============================================
// Radar config from the host (0x560), and the radar's UDS reads
// ============================================

static bool preap_f190_tx_ok(const CANPacket_t *msg) {
  // Read-only F190 on the radar bus (bus and length from the TX whitelist). Never writes, routines, or security.
  static const uint8_t allowed[6][8] = {
    {0x02U, 0x3EU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U},  // tester present
    {0x02U, 0x10U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U},  // default session
    {0x02U, 0x10U, 0x03U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U},  // extended session
    {0x03U, 0x22U, 0xF1U, 0x90U, 0x00U, 0x00U, 0x00U, 0x00U},  // read F190 (VIN)
    {0x30U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U},  // flow control
    {0x02U, 0x3EU, 0x80U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U},  // cleanup marker
  };
  bool ok = false;
  for (int i = 0; i < 6; i++) {
    bool match = true;
    for (int b = 0; b < 8; b++) {
      match = match && (msg->data[b] == allowed[i][b]);
    }
    ok = ok || match;
  }
  return ok && safety_setup.preap_radar_emulation && !safety.controls_allowed;
}

// the VIN character at byte i (1-7) of VIN record rec (0-2), in the host's 0x560 and in the radar's 0x2B9 records;
// -1 for a byte without one
static int preap_radar_vin_index(int rec, int i) {
  const int index = ((7 * rec) - 5) + i;
  return (index >= 0) ? index : -1;
}

static void preap_apply_radar_vin_msg(const CANPacket_t *msg) {
  const int rec = (int)msg->data[0];
  if (rec <= 2) {
    for (int i = 1; i < 8; i++) {
      const int index = preap_radar_vin_index(rec, i);
      if (index != -1) {
        safety.preap_radar_vin[index] = msg->data[i];
      }
    }
    safety.preap_radar_vin_complete |= (uint8_t)(1U << (uint32_t)rec);
  }
  if (rec == 0) {
    safety.preap_radar_should_send = GET_BIT(msg, 16U);
    safety.preap_radar_position = (msg->data[2] >> 1) & 0x03U;
    safety.preap_radar_epas_type = (msg->data[2] >> 3) & 0x07U;
  }
}

static bool preap_radar_ready(void) {
  // Tinkla 0.6.6 sent no radar-bus GTW frames until the host 0x560
  // stream was complete and useRadar was set. Talking earlier lets the
  // radar hear this-car VIN/2WD/EPAS0, then a different contract a
  // second later.
  return (safety.preap_radar_vin_complete == 7U) && safety.preap_radar_should_send;
}

static bool preap_radar_donor_active(void) {
  // 0.6.6 default was 17 spaces. Treat that (or zeros) as "use this car."
  bool donor = false;
  for (int i = 0; i < PREAP_RADAR_VIN_LEN; i++) {
    const uint8_t c = safety.preap_radar_vin[i];
    donor = donor || ((c != 0U) && (c != (uint8_t)' '));
  }
  return donor;
}

// ============================================
// GTW emulation: chassis bus 0 -> radar bus 1, for the Bosch radar
// ============================================

static void preap_radar_send(uint32_t addr, unsigned char extended, unsigned char dlc, const unsigned char data[]) {
  CANPacket_t pkt = {0};
  pkt.extended = extended;
  pkt.bus = 1U;
  pkt.addr = addr;
  pkt.data_len_code = dlc;
  for (uint32_t i = 0U; i < GET_LEN(&pkt); i++) {
    pkt.data[i] = data[i];
  }
  can_set_checksum(&pkt);
  can_send(&pkt, 1U, true);
}

// GTW_carConfig (0x398) -> 0x2A9, bitfields patched
static void preap_radar_car_config(const CANPacket_t *msg, unsigned char out[]) {
  out[0] = (msg->data[0] & 0x3FU) | 0x40U;  // radar type Bosch
  out[1] = (msg->data[1] & 0xF3U) | 0x05U;  // country US
  out[4] = (msg->data[4] & 0x0FU) | (uint8_t)(safety.preap_radar_position << 4);
  out[5] = (msg->data[5] & 0x0FU) | (uint8_t)(safety.preap_radar_epas_type << 4);
  out[7] = (msg->data[7] & 0xCFU) | 0x10U;
  // Bosch xWD checks 0x2A9 against the VIN on 0x2B9, not chassis 0x398.
  // Tesla char 8 '2'/'4' is dual motor. This car VIN 5YJSA1E25FF106153 is
  // '2'; GTW still declares 2WD. Honest 2WD then latches xwdValidity and
  // freezes the object table (~12 s). Tinkla 0.6.6 ORed 4WD from that char.
  // Routes 8/9 with the OR kept a live table. Empty donor leaves 0x398 xWD
  // (old A, char 8 '1', 2WD, rock-solid).
  const uint8_t drive = safety.preap_radar_vin[7];
  if (preap_radar_donor_active() && ((drive == (uint8_t)'2') || (drive == (uint8_t)'4'))) {
    out[0] |= 0x08U;
  }
}

// GTW VIN records (0x405) -> 0x2B9, with the donor's VIN if the host sent one
static void preap_radar_vin_feed(const CANPacket_t *msg, unsigned char out[]) {
  const int rec = (int)msg->data[0] - 0x10;
  if (preap_radar_donor_active() && (rec >= 0) && (rec <= 2)) {
    for (int i = 1; i < 8; i++) {
      const int index = preap_radar_vin_index(rec, i);
      out[i] = (index != -1) ? safety.preap_radar_vin[index] : 0U;
    }
  }
}

// STW_ANGLHP_STAT (0x0E) -> 0x199, an SNA angle replaced
static void preap_radar_steering_angle(const CANPacket_t *msg, unsigned char out[]) {
  if (((msg->data[2] & 0x3FU) == 0x3FU) && (msg->data[3] == 0xFFU)) {
    out[2] = (msg->data[2] & 0xC0U) | 0x20U;
    out[3] = 0U;
    out[4] = (msg->data[4] & 0xF0U) | 0x04U;  // force DELPHI sensor ID
    uint8_t crc = 0xFFU;
    for (int i = 0; i < 7; i++) {
      crc = crc8_update(crc, out[i], 0x1DU);
    }
    out[7] = crc ^ 0xFFU;
  }
}

// DI_torque2 (0x118) -> synthetic ESP_wheelSpeeds (0x169): all four wheels at the DI vehicle speed
static void preap_radar_wheel_speeds(const CANPacket_t *msg, unsigned char out[]) {
  const uint32_t raw_speed = GET_BYTES_LE(msg, 2, 2) & 0xFFFU;  // DI_vehicleSpeed: 0.05 mph, -25 mph offset
  uint32_t speed = 0x1FFFU;  // SNA
  if (raw_speed != 0xFFFU) {
    const int mph_x100 = ((int)raw_speed * 5) - 2500;
    const int kph_x100 = (mph_x100 * 1609) / 1000;
    speed = (uint32_t)safety_max_int(kph_x100, 0) / 4U;  // 0.04 kph
  }
  const uint32_t lo = speed | (speed << 13) | (speed << 26);
  const uint32_t hi = (speed >> 6) | (speed << 7) | ((uint32_t)(msg->data[4] & 0x0FU) << 20);
  uint8_t checksum = 0x76U;
  for (int i = 0; i < 7; i++) {
    const uint32_t word = (i < 4) ? lo : hi;
    out[i] = (uint8_t)(word >> (8U * ((uint32_t)i % 4U)));
    checksum += out[i];
  }
  out[7] = checksum;
}

static void tesla_preap_gtw_emulation(const CANPacket_t *msg) {
  // chassis address -> radar address, sent with the same data
  static const uint16_t readdr[8][2] = {
    {0x045U, 0x219U},  // STW_ACTN_RQ
    {0x108U, 0x109U},  // DI_torque1
    {0x145U, 0x149U},  // ESP_145h
    {0x20AU, 0x159U},  // BrakeMessage -> ESP_C
    {0x308U, 0x209U},  // GTW_odo
    {0x30AU, 0x2D9U},  // BC_status
    {0x115U, 0x129U},  // ESP_115h
    {0x118U, 0x119U},  // DI_torque2
  };

  if ((msg->bus == 0U) && safety_setup.preap_radar_emulation && preap_radar_ready()) {
    for (int i = 0; i < 8; i++) {
      if (msg->addr == readdr[i][0]) {
        preap_radar_send(readdr[i][1], msg->extended, msg->data_len_code, msg->data);
      }
    }

    unsigned char out[8];
    for (int i = 0; i < 8; i++) {
      out[i] = msg->data[i];
    }
    if (msg->addr == 0x405U) {
      preap_radar_vin_feed(msg, out);
      preap_radar_send(0x2B9U, msg->extended, msg->data_len_code, out);
    }
    if (msg->addr == 0x398U) {
      preap_radar_car_config(msg, out);
      preap_radar_send(0x2A9U, msg->extended, msg->data_len_code, out);
    }
    if (msg->addr == 0x0EU) {
      preap_radar_steering_angle(msg, out);
      preap_radar_send(0x199U, msg->extended, msg->data_len_code, out);
    }
    // ESP_115h -> also a synthetic DI_espControl (0x1A9) with its counter
    if (msg->addr == 0x115U) {
      const uint8_t counter = msg->data[4] & 0xF0U;
      const unsigned char esp_control[5] = {0U, 0U, 0x0CU, counter, (uint8_t)(0x44U + counter)};
      preap_radar_send(0x1A9U, 0U, 5U, esp_control);
    }
    if (msg->addr == 0x118U) {
      preap_radar_wheel_speeds(msg, out);
      preap_radar_send(0x169U, 0U, 8U, out);
    }
  }
}

// ============================================
// RX Hook
// ============================================

static void tesla_preap_rx_hook(const CANPacket_t *msg) {
  // The RX checks whitelist every message here on bus 0, and the pedal interceptor (0x552, only with the pedal
  // enabled) on bus 0 or bus 2, depending on the wiring.

  // Gas-press threshold: 650 raw, chosen from real Pre-AP drive data:
  //   - At-rest noise (driver not pressing): raw range 424-633, mean 470 (p99.9=602)
  //   - Actual gas press: raw range 441-1246, mean 799 (p10=607, p50=802)
  // The original threshold of 450 was inside the resting noise distribution and
  // caused false gas_pressed readings that blocked pedal TX → pedal wouldn't engage.
  // Python-layer DI_pedalPos is the primary gas-override detection; this is a safety backstop.
  if (msg->addr == 0x552U) {
    safety.preap_pedal_gas_raw = (int)GET_BYTES_BE(msg, 0, 2);
    safety.gas_pressed = safety.preap_pedal_gas_raw > 650;
  }

  // EPAS (0x370): steering angle, hands-on level, disengage detection
  if (msg->addr == 0x370U) {
    const int angle_meas_new = from_offset(GET_BYTES_BE(msg, 4, 2) & 0x3FFFU, 8192);
    update_sample(&safety.angle_meas, angle_meas_new);

    const uint8_t hands_on_level = msg->data[4] >> 6;
    const uint8_t eac_status = msg->data[6] >> 5;
    const uint8_t eac_error_code = msg->data[2] >> 4;

    // Disengage on hands-on override OR EPAS actively rejecting steering commands.
    // Error codes 6/7/8 = EPAS request validators rejected angle/rate, 9 = safety layer.
    const bool epas_rejecting = (eac_status == 0U) && (eac_error_code >= 6U) && (eac_error_code <= 9U);
    const bool hands_on = !safety_setup.preap_coop_flexible && (hands_on_level >= 2U);
    safety.steering_disengage = hands_on || epas_rejecting;

    // Re-arm fix: reset cruise_engaged_prev on a steering disengage, so the next stalk pull is a clean rising edge
    if (safety.steering_disengage && !safety.steering_disengage_prev) {
      pcm_cruise_check(false);
    }
  }

  // Vehicle speed (ESP_B: 0x155)
  if (msg->addr == 0x155U) {
    const uint32_t speed_centi_kph = GET_BYTES_BE(msg, 5, 2);
    const float speed = (float)speed_centi_kph * 0.01f * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED(speed);
    safety.vehicle_moving = speed > (0.5f * KPH_TO_MS);
    safety.preap_esp_standstill = speed_centi_kph <= 180U;  // 0.5 m/s, for pedal calibration
    safety.preap_esp_seen = true;
    safety.preap_esp_ts = safety_ts;
  }

  // Gas pressed from DI_torque1 (0x108), when no pedal interceptor reports it
  if ((msg->addr == 0x108U) && !safety_setup.preap_enable_pedal) {
    safety.gas_pressed = msg->data[6] != 0U;
  }

  // BrakeMessage (0x20a): blocks the pedal; brake_pressed stays false, so generic_rx_checks keeps lateral
  if (msg->addr == 0x20aU) {
    safety.preap_brake_message_pressed = ((msg->data[0] >> 2) & 0x03U) == 2U;
    safety.preap_brake_message_seen = true;
    safety.preap_brake_message_ts = safety_ts;
  }

  // DI_state (0x368): standstill backs up vehicle_moving; engagement is by the stalk
  if ((msg->addr == 0x368U) && (((msg->data[1] >> 4) & 0x07U) == 3U)) {
    safety.vehicle_moving = false;
  }

  // DI_torque2 (0x118): the DI brake closes the interval before the slower BrakeMessage arrives,
  // and leaving Drive exits controls
  if (msg->addr == 0x118U) {
    const uint8_t gear = (msg->data[1] >> 4) & 0x07U;
    safety.preap_di_brake_pressed = GET_BIT(msg, 15U);
    if ((safety.preap_gear == PREAP_GEAR_DRIVE) && (gear != PREAP_GEAR_DRIVE)) {
      exit_controls();
    }
    safety.preap_gear = gear;
    safety.preap_di_torque2_seen = true;
    safety.preap_di_torque2_ts = safety_ts;
  }

  // Doors (GTW_carState: 0x318): any door, the frunk or the trunk open (state 1)
  if (msg->addr == 0x318U) {
    const uint8_t doors[6] = {
      (msg->data[1] >> 4) & 0x03U, msg->data[1] >> 6, msg->data[2] >> 6,
      (msg->data[3] >> 5) & 0x03U, (msg->data[6] >> 2) & 0x03U, msg->data[5] >> 6,
    };
    bool open = false;
    for (int i = 0; i < 6; i++) {
      open = open || (doors[i] == 1U);
    }
    safety.preap_doors_open = open;
    if (open) {
      exit_controls();
    }
  }

  // Stalk engagement (STW_ACTN_RQ: 0x45); a cancel within 600 ms of an engage is its echo, ignored
  if (msg->addr == 0x45U) {
    const uint8_t lever = msg->data[0] & 0x3FU;
    if ((lever == 2U) && (safety.preap_gear == PREAP_GEAR_DRIVE) && !safety.preap_doors_open) {  // pull: engage
      pcm_cruise_check(true);
      safety.preap_stalk_engage_ts = safety_ts;
    }
    if ((lever == 1U) && (safety_get_ts_elapsed(safety_ts, safety.preap_stalk_engage_ts) > 600000U)) {  // push: cancel
      pcm_cruise_check(false);
    }
  }

  if (safety_setup.preap_pedal_calibration) {
    exit_controls();
  }
}

// ============================================
// TX Hook
// ============================================

static bool preap_fresh(bool seen, uint32_t ts) {
  return seen && (safety_get_ts_elapsed(safety_ts, ts) <= 1000000U);
}

// GAS_COMMAND (0x551) in pedal calibration: never controls, a well-formed frame only, and ENABLE=1 only in Neutral,
// braking and at a standstill, each seen in the last second
static bool preap_pedal_calibration_tx_ok(const CANPacket_t *msg) {
  const uint32_t raw_gas_cmd = GET_BYTES_BE(msg, 0, 2);
  const uint32_t raw_gas_cmd2 = GET_BYTES_BE(msg, 2, 2);
  const uint8_t counter = msg->data[4] & 0x0FU;
  uint8_t checksum = 0x56U;  // address bytes of 0x551
  for (int i = 0; i < 5; i++) {
    checksum += msg->data[i];
  }
  const bool counter_ok = !safety.preap_pedal_tx_counter_seen || (counter == ((safety.preap_pedal_tx_counter + 1U) & 0x0FU));
  bool ok = !msg->fd && ((msg->data[4] & 0x70U) == 0U) && (checksum == msg->data[5]) &&
            (raw_gas_cmd < 0xFFFFU) && (raw_gas_cmd2 < 0xFFFFU) && counter_ok;
  if (GET_BIT(msg, 39U)) {  // ENABLE
    ok = ok && preap_fresh(safety.preap_di_torque2_seen, safety.preap_di_torque2_ts) &&
         preap_fresh(safety.preap_brake_message_seen, safety.preap_brake_message_ts) &&
         preap_fresh(safety.preap_esp_seen, safety.preap_esp_ts) &&
         (safety.preap_gear == PREAP_GEAR_NEUTRAL) &&
         (safety.preap_di_brake_pressed || safety.preap_brake_message_pressed) &&
         safety.preap_esp_standstill;
  } else {
    ok = ok && (raw_gas_cmd <= 500U) && (raw_gas_cmd2 <= 500U);
  }
  if (ok) {
    safety.preap_pedal_tx_counter_seen = true;
    safety.preap_pedal_tx_counter = counter;
  }
  return ok;
}

// GAS_COMMAND (0x551) while driving: ENABLE and GAS_COMMAND tell authoritative accel commands from releases.
//   DBC: SG_ ENABLE : 39|1@0+  →  bit 7 of data[4]
//   DBC: SG_ GAS_COMMAND : 7|16@0+  →  bytes 0-1 big-endian (physical 0 = raw 450)
//
//   ENABLE=0: openpilot is releasing control. Comma Pedal ignores GAS_COMMAND
//   and passes the driver's OEM pedal voltage through. The controller sends
//   one disabled-zero frame when relinquishing active authority or resetting
//   faulted firmware, then stays silent. Defense-in-depth: GAS_COMMAND must still be
//   at or below the zero point (raw <= 500, ~2.5% physical), against a pedal firmware bug.
//
//   ENABLE=1: authoritative actuation command. Gated by get_longitudinal_allowed()
//   (controls_allowed && !gas_pressed_prev) and no brake.
static bool preap_pedal_tx_ok(const CANPacket_t *msg) {
  const uint32_t raw_gas_cmd = GET_BYTES_BE(msg, 0, 2);
  bool ok = raw_gas_cmd <= 500U;
  if (GET_BIT(msg, 39U)) {  // ENABLE
    const bool driver_floor_ok = safety_setup.preap_gas_faster_only && safety.controls_allowed &&
                                 ((int)raw_gas_cmd >= safety.preap_pedal_gas_raw);
    ok = (get_longitudinal_allowed() || driver_floor_ok) && !safety.preap_di_brake_pressed && !safety.preap_brake_message_pressed;
  }
  return ok && safety_setup.preap_enable_pedal;
}

static bool tesla_preap_tx_hook(const CANPacket_t *msg) {
  const AngleSteeringLimits PREAP_STEERING_LIMITS = {
    .max_angle = 3600,  // 360 deg, EPAS faults above this
    .angle_deg_to_can = 10.f,
    .frequency = 50U,
  };

  // Pre-AP Model S is physically the same car as HW1/HW2/HW3 Model S.
  // These values MUST match VehicleModel(TESLA_MODEL_S_HW3) in carcontroller.py.
  // Verified: mass=2100+STD_CARGO_KG, wheelbase=2.960, steerRatio=15.0
  //           → slip_factor = -0.0005666 (calc_slip_factor)
  // Confirmed by Lukas (xnor-tech, former comma employee, Tesla port author).
  const AngleSteeringParams PREAP_STEERING_PARAMS = {
    .slip_factor = -0.0005666f,
    .steer_ratio = 15.f,
    .wheelbase = 2.96f,
  };

  bool tx = true;

  // Host→panda donor VIN/config: consumed here, never put on the car
  if (msg->addr == PREAP_RADAR_VIN_ADDR) {
    preap_apply_radar_vin_msg(msg);
    tx = false;
  }

  // Radar UDS on bus 1: only the F190 read sequence, while disengaged
  if (msg->addr == PREAP_RADAR_UDS_ADDR) {
    tx = preap_f190_tx_ok(msg);
  }

  // DAS_steeringControl (0x488)
  if (msg->addr == 0x488U) {
    const int desired_angle = from_offset(GET_BYTES_BE(msg, 0, 2) & 0x7FFFU, 16384);
    const uint8_t steer_control_type = msg->data[2] >> 6;
    const bool steer_control_enabled = steer_control_type == 1U;
    const bool violation = steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, PREAP_STEERING_LIMITS, PREAP_STEERING_PARAMS);
    tx = !violation && (steer_control_type <= 1U);
  }

  // EPB_epasControl (0x214): only valid EAC modes (0=disable, 1=enable)
  if (msg->addr == 0x214U) {
    tx = (msg->data[0] & 0x07U) <= 1U;  // EPB_epasEACAllow
  }

  // DAS_control (0x2B9): no AEB events from openpilot
  if (msg->addr == 0x2B9U) {
    tx = (msg->data[2] & 0x03U) == 0U;
  }

  if (msg->addr == 0x551U) {
    tx = safety_setup.preap_pedal_calibration ? preap_pedal_calibration_tx_ok(msg) : preap_pedal_tx_ok(msg);
  }

  // DAS_bodyControls (0x3E9): turn-signal actuation, only while engaged
  // (on disengage controlsd clears the blinker anyway; this is the backstop)
  if (msg->addr == 0x3E9U) {
    tx = safety.controls_allowed;
  }

  // STW_ACTN_RQ (0x45): stalk-button spoof. The stock-CC spoofer only sends IDLE, CANCEL (FWD),
  // MAIN (RWD), SET_ACCEL (UP_1ST) and DECEL_SET (DN_1ST). Undefined values and the second-detent
  // jumps (UP_2ND 4, DN_2ND 8) have no legitimate sender. Ported from Brennan Coslett's da3f4d3f.
  if (msg->addr == 0x45U) {
    const uint8_t lever = msg->data[0] & 0x3FU;  // SpdCtrlLvr_Stat
    tx = (lever <= 2U) || (lever == 16U) || (lever == 32U);
  }

  return tx;
}

// ============================================
// Init
// ============================================

static safety_config tesla_preap_init(uint16_t param) {
  // TX whitelist — no harness relay on Pre-AP
  static const CanMsg PREAP_TX_MSGS[] = {
    {0x488, 0, 4, .check_relay = false, .disable_static_blocking = true},  // DAS_steeringControl
    {0x2B9, 0, 8, .check_relay = false, .disable_static_blocking = true},  // DAS_control
    {0x214, 0, 3, .check_relay = false, .disable_static_blocking = true},  // EPB_epasControl
    {0x551, 0, 6, .check_relay = false, .disable_static_blocking = true},  // Pedal on bus 0
    {0x551, 2, 6, .check_relay = false, .disable_static_blocking = true},  // Pedal on bus 2
    {0x45,  0, 8, .check_relay = false, .disable_static_blocking = true},  // STW_ACTN_RQ (stalk spoof)
    {0x3E9, 0, 8, .check_relay = false, .disable_static_blocking = true},  // DAS_bodyControls (turn signal)
    {0x560, 0, 8, .check_relay = false, .disable_static_blocking = true},  // donor VIN/config to panda
    {0x641, 1, 8, .check_relay = false, .disable_static_blocking = true},  // radar F190 read
  };
  static const CanMsg PREAP_TX_MSGS_CAL_BUS0[] = {
    {0x551, 0, 6, .check_relay = false, .disable_static_blocking = true},
  };
  static const CanMsg PREAP_TX_MSGS_CAL_BUS2[] = {
    {0x551, 2, 6, .check_relay = false, .disable_static_blocking = true},
  };

  // RX checks — EPAS counter/checksum disabled until the Pre-AP EPAS checksum is verified (see top)
  static const RxCheck preap_rx_checks[] = {
    {.msg = {{0x370, 0, 8, 25U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // EPAS_sysStatus
    {.msg = {{0x108, 0, 8, 100U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},  // DI_torque1
    {.msg = {{0x118, 0, 6, 100U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},  // DI_torque2
    {.msg = {{0x20a, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // BrakeMessage
    {.msg = {{0x368, 0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DI_state
    {.msg = {{0x318, 0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // GTW_carState
    {.msg = {{0x45,  0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // STW_ACTN_RQ
    {.msg = {{0x155, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // ESP_B
  };

  // With the pedal: plus 0x552 (GAS_SENSOR). Its own array, so a car without a pedal never waits for it
  // (a check never received is lagging and invalidates the RX checks). 50Hz matches the Comma Pedal firmware.
  static const RxCheck preap_rx_checks_with_pedal[] = {
    {.msg = {{0x370, 0, 8, 25U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x108, 0, 8, 100U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x118, 0, 6, 100U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x20a, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x368, 0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x318, 0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x45,  0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x155, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{0x552, 0, 6, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true},
             {0x552, 2, 6, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }}},  // GAS_SENSOR
  };

  // Pedal calibration is its own restricted config: param 64 (pedal on bus 2) or 96 (bus 0). Calibration with any
  // other flag fails closed.
  const bool calibration_requested = GET_FLAG(param, PREAP_FLAG_PEDAL_CALIBRATION);
  safety_setup.preap_pedal_calibration = (param == PREAP_FLAG_PEDAL_CALIBRATION) ||
                                         (param == (PREAP_FLAG_PEDAL_CALIBRATION | PREAP_FLAG_PEDAL_BUS_ZERO));
  safety_setup.preap_enable_pedal = GET_FLAG(param, PREAP_FLAG_ENABLE_PEDAL) && !calibration_requested;
  safety_setup.preap_radar_emulation = GET_FLAG(param, PREAP_FLAG_RADAR_EMULATION) && !calibration_requested;
  safety_setup.preap_coop_flexible = GET_FLAG(param, PREAP_FLAG_COOP_FLEXIBLE);
  safety_setup.preap_gas_faster_only = GET_FLAG(param, PREAP_FLAG_GAS_FASTER_ONLY) && safety_setup.preap_enable_pedal;

  safety.preap_gear = PREAP_GEAR_DRIVE;  // no false disengage before the first DI_torque2
  for (int i = 0; i < PREAP_RADAR_VIN_LEN; i++) {
    safety.preap_radar_vin[i] = (uint8_t)' ';
  }

  safety_config ret = BUILD_SAFETY_CFG(preap_rx_checks, PREAP_TX_MSGS);
  if (safety_setup.preap_enable_pedal) {
    ret = BUILD_SAFETY_CFG(preap_rx_checks_with_pedal, PREAP_TX_MSGS);
  }
  if (calibration_requested) {
    ret = (safety_config){NULL, 0, NULL, 0, false};  // mixed calibration flags: nothing
  }
  if (safety_setup.preap_pedal_calibration) {
    if (GET_FLAG(param, PREAP_FLAG_PEDAL_BUS_ZERO)) {
      ret = BUILD_SAFETY_CFG(preap_rx_checks, PREAP_TX_MSGS_CAL_BUS0);
    } else {
      ret = BUILD_SAFETY_CFG(preap_rx_checks, PREAP_TX_MSGS_CAL_BUS2);
    }
  }
  // Pre-AP has no AP ECU on bus 2: no 0<->2 forwarding
  ret.disable_forwarding = true;
  return ret;
}

const safety_hooks tesla_preap_hooks = {
  .init = tesla_preap_init,
  .rx = tesla_preap_rx_hook,
  .rx_all = tesla_preap_gtw_emulation,  // radar GTW emulation sees every frame, not only the RX checks
  .tx = tesla_preap_tx_hook,
};

#endif  // SAFETY_MODES_TESLA_PREAP_H
