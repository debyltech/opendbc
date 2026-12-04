import copy
import math
import time

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import DBC, CANBUS, GEAR_MAP, STEER_THRESHOLD, CruiseButtons
from opendbc.car.tesla.preap.engagement import COOP_LAUNCH_MAX_SPEED
from opendbc.car.tesla.preap.nap_conf import nap_conf, PEDAL_DI_PRESSED

# Pre-AP door signal names from GTW_carState
_DOORS = ("DOOR_STATE_FL", "DOOR_STATE_FR", "DOOR_STATE_RL", "DOOR_STATE_RR", "DOOR_STATE_FrontTrunk", "BOOT_STATE")
HANDS_ON_DISENGAGE_LEVEL = 2
COOP_PAUSE_RELEASE_TORQUE = 1.0  # Nm
COOP_PAUSE_RELEASE_MS = 500


def _current_time_millis():
  return int(round(time.time() * 1000))


def update_preap(cs, can_parsers):
  cp_ap_party = can_parsers[Bus.ap_party]
  cp_pt = can_parsers[Bus.pt]
  cp_chassis = can_parsers[Bus.chassis]
  ret = structs.CarState()

  # Vehicle speed
  ret.vEgoRaw = cp_chassis.vl["ESP_B"]["ESP_vehicleSpeed"] * CV.KPH_TO_MS
  ret.vEgo, ret.aEgo = cs.update_speed_kf(ret.vEgoRaw)

  # Gas pedal — threshold avoids sticky overrides from DI_pedalPos noise
  ret.gasPressed = cp_pt.vl["DI_torque1"]["DI_pedalPos"] > PEDAL_DI_PRESSED

  # Brake pedal
  di_brake_pressed = cp_chassis.vl["DI_torque2"]["DI_brakePedal"] == 1
  brake_message_pressed = cp_chassis.vl["BrakeMessage"]["driverBrakeStatus"] == 2
  cs.real_brake_pressed = di_brake_pressed or brake_message_pressed
  ret.brakePressed = cs.real_brake_pressed

  # Steering wheel
  epas_status = cp_chassis.vl["EPAS_sysStatus"]
  cs.hands_on_level = epas_status["EPAS_handsOnLevel"]
  ret.steeringAngleDeg = -epas_status["EPAS_internalSAS"]
  ret.steeringRateDeg = -cp_chassis.vl["STW_ANGLHP_STAT"]["StW_AnglHP_Spd"]
  ret.steeringTorque = -epas_status["EPAS_torsionBarTorque"]
  ret.steeringPressed = cs.update_steering_pressed(abs(ret.steeringTorque) > STEER_THRESHOLD, 5)

  eac_status = cs.can_defines["EPAS_sysStatus"]["EPAS_eacStatus"].get(int(epas_status["EPAS_eacStatus"]), None)
  ret.steerFaultPermanent = eac_status == "EAC_FAULT"
  # EAC_INHIBITED is the normal Pre-AP idle state (no AP ECU), not a real fault.
  # Mapping it to steerFaultTemporary would deadlock: latActive stays False, so the EPS
  # never transitions to AVAILABLE/ACTIVE.
  ret.steerFaultTemporary = False

  eac_error_code = cs.can_defines["EPAS_sysStatus"]["EPAS_eacErrorCode"].get(int(epas_status["EPAS_eacErrorCode"]), None)
  # Disengage on hands-on override OR EPAS actively rejecting steering commands.
  # Error codes 6/7/8/9 = EPAS request validators rejected angle/rate/safety.
  # All indicate the EPAS stopped steering — driver must be notified immediately.
  epas_rejecting = eac_status == "EAC_INHIBITED" and eac_error_code in (
    "EAC_ERROR_HIGH_ANGLE_REQ", "EAC_ERROR_HIGH_ANGLE_RATE_REQ",
    "EAC_ERROR_HIGH_ANGLE_SAFETY", "EAC_ERROR_HIGH_ANGLE_RATE_SAFETY",
  )
  curr_time_ms = _current_time_millis()
  flexible = cs.coop_steer_mode == 1
  hands_on = cs.hands_on_level >= HANDS_ON_DISENGAGE_LEVEL
  # Flexible: the EPAS's own hands-on abort only pauses steering (it is EAC_AVAILABLE again ~0.25 s later);
  # it resumes once the driver has let go for COOP_PAUSE_RELEASE_MS.
  if hands_on or abs(ret.steeringTorque) >= COOP_PAUSE_RELEASE_TORQUE:
    cs.coop_steer_hands_ms = curr_time_ms
  cs.coop_steer_paused = flexible and (hands_on or (cs.coop_steer_paused and curr_time_ms - cs.coop_steer_hands_ms < COOP_PAUSE_RELEASE_MS))
  # Within a pause the carcontroller steers a light pull once the EPAS is ready again; a second abort in the
  # same hold leaves the wheel fully loose until the driver lets go.
  if not cs.coop_steer_paused:
    cs.coop_pause_aborts = 0
  elif hands_on and not cs.coop_hands_on_prev:
    cs.coop_pause_aborts += 1
  cs.coop_hands_on_prev = hands_on
  cs.coop_steer_loose = cs.coop_steer_paused and (hands_on or eac_status == "EAC_INHIBITED" or cs.coop_pause_aborts >= 2)
  ret.steeringDisengage = (hands_on and not flexible) or epas_rejecting
  cs.engagement.handle_steering_disengage(ret.steeringDisengage)

  # Cruise state
  cruise_state = cs.can_defines["DI_state"]["DI_cruiseState"].get(int(cp_chassis.vl["DI_state"]["DI_cruiseState"]), None)
  cs.di_cruise_state = cruise_state or "OFF"
  speed_units = cs.can_defines["DI_state"]["DI_speedUnits"].get(int(cp_chassis.vl["DI_state"]["DI_speedUnits"]), None)

  ret.cruiseState.available = True

  if speed_units is not None:
    cs.speed_units = speed_units

  digital_speed = cp_chassis.vl["DI_state"]["DI_digitalSpeed"]
  if speed_units == "KPH":
    ret.vEgoCluster = digital_speed * CV.KPH_TO_MS
  elif speed_units == "MPH":
    ret.vEgoCluster = digital_speed * CV.MPH_TO_MS

  # A co-op pause keeps showing (and planning to) the set speed it resumes to.
  if (cs.enableLongControl or cs.engagement.coop_brake_paused) and nap_conf.use_pedal:
    ret.cruiseState.speed = cs.pedal_speed_kph * CV.KPH_TO_MS
  elif speed_units is not None:
    ret.cruiseState.speed = max(ret.vEgoCluster, 1e-3)

  ret.cruiseState.standstill = False
  ret.standstill = cruise_state == "STANDSTILL"
  ret.accFaulted = cruise_state == "FAULT"

  # Gear
  ret.gearShifter = GEAR_MAP[cs.can_defines["DI_torque2"]["DI_gear"].get(int(cp_chassis.vl["DI_torque2"]["DI_gear"]), "DI_GEAR_INVALID")]

  # Doors
  ret.doorOpen = any((cs.can_defines["GTW_carState"][door].get(int(cp_chassis.vl["GTW_carState"][door]), "OPEN") == "OPEN") for door in _DOORS)

  # Blinkers
  ret.leftBlinker = cp_chassis.vl["GTW_carState"]["BC_indicatorLStatus"] == 1
  ret.rightBlinker = cp_chassis.vl["GTW_carState"]["BC_indicatorRStatus"] == 1

  # Seatbelt — SDM1 (0x201) collides with Comma Pedal, hardcode for now
  ret.seatbeltUnlatched = False

  # AEB/LKAS — Pre-AP has no DAS ECU
  ret.stockAeb = False
  ret.stockLkas = False

  # Buttons + engagement FSM
  cs.prev_cruise_buttons = cs.cruise_buttons
  cs.cruise_buttons = int(cp_chassis.vl["STW_ACTN_RQ"]["SpdCtrlLvr_Stat"])
  cs.msg_stw_actn_req = copy.copy(cp_chassis.vl["STW_ACTN_RQ"])

  use_pedal = nap_conf.use_pedal
  pedal_factor = float(nap_conf.pedal_factor)
  pedal_transform_valid = math.isfinite(pedal_factor) and abs(pedal_factor) > 1e-6
  pedal_long_allowed = use_pedal and pedal_transform_valid
  long_control_allowed = (not use_pedal) or pedal_transform_valid

  coop_brake = cs.real_brake_pressed and cs.engagement.enableLongControl and getattr(cs, 'coop_brake_window', False)
  coop_launch = (cs.real_brake_pressed and ret.vEgo < COOP_LAUNCH_MAX_SPEED
                 and cs.cruise_buttons == CruiseButtons.MAIN and cs.prev_cruise_buttons != CruiseButtons.MAIN)
  button_events = cs.engagement.process_buttons(
    cs.cruise_buttons, cs.prev_cruise_buttons, curr_time_ms,
    ret.vEgo, cs.speed_units, use_pedal, pedal_long_allowed,
    long_control_allowed, cs.real_brake_pressed, cs.di_cruise_state,
    coop_brake=coop_brake, a_ego=ret.aEgo, coop_launch=coop_launch, turn_signal=ret.leftBlinker != ret.rightBlinker,
    steering_angle=ret.steeringAngleDeg)
  # Suppress brakePressed so generic brake-disengage path doesn't kill lateral
  ret.brakePressed = False
  ret.buttonEvents = button_events

  # The lamp stays latched while openpilot drives it. Publish the physical
  # lever level so modeld can reliably detect new taps from conflated carState.
  turn_lever = int(cp_chassis.vl["STW_ACTN_RQ"]["TurnIndLvr_Stat"])
  ret.turnSignalStalkState = 0 if turn_lever == 3 else turn_lever

  can_engage = cs.engagement.check_can_engage(ret.doorOpen, ret.gearShifter, ret.seatbeltUnlatched)
  ret.cruiseState.enabled = cs.engagement.cruiseEnabled and can_engage

  # Bridge engagement state for carcontroller
  cs.cruiseEnabled = cs.engagement.cruiseEnabled
  cs.enableLongControl = cs.engagement.enableLongControl
  cs.enableJustCC = cs.engagement.enableJustCC
  cs.pedal_speed_kph = cs.engagement.pedal_speed_kph
  cs.longCtrlEvent = cs.engagement.longCtrlEvent
  cs.preap_cc_cancel_needed = cs.engagement.preap_cc_cancel_needed
  cs.preap_cc_engage_needed = cs.engagement.preap_cc_engage_needed

  # Comma Pedal parsing
  gas_sensor = cp_ap_party.vl.get("GAS_SENSOR", {})
  cs.pedal.update(gas_sensor, curr_time_ms)
  cs.pedal.update_torque(cp_pt.vl.get("DI_torque1", {}))

  cs.pedal_interceptor_value = cs.pedal.interceptor_value
  cs.pedal_timeout = cs.pedal.timeout

  if nap_conf.use_pedal:
    ret.gasPressed = cs.pedal.gas_pressed
    if cs.gas_faster_only and getattr(cs, 'pedal_authority_active', False):
      # faster only: while we hold the pedal, a press overrides only once it is past our command
      ret.gasPressed = ret.gasPressed and cs.pedal.interceptor_value > cs.pedal_command_di + PEDAL_DI_PRESSED

  cs.das_control = None
  cs.cruise_enabled_prev = ret.cruiseState.enabled

  # Level state from the longitudinal controller: regen is near its limit and
  # sustained measured deceleration is not meeting the shaped request.
  ret.pedalMaxRegen = bool(getattr(cs, 'pedal_brake_required', False))
  ret.teslaCCEngaged = cs.pccEvent == "teslaCCEngaged"
  ret.teslaCCDisengaged = cs.pccEvent == "teslaCCDisengaged"
  ret.teslaCCNotArmed = (
    not nap_conf.use_pedal
    and cs.cruiseEnabled
    and cs.enableLongControl
    and cs.di_cruise_state not in ("STANDBY", "ENABLED")
  )
  ret.enableLongControl = bool(cs.engagement.enableLongControl)
  ret.coopBrakePaused = bool(cs.engagement.coop_brake_paused)
  ret.pedalLongActive = bool(getattr(cs, 'pedal_authority_active', False)) and nap_conf.use_pedal
  ret.pedalAuthorityRequested = bool(getattr(cs, 'pedal_authority_requested', False))
  ret.pedalAuthorityState = int(getattr(cs, 'pedal_authority_state', 0)) & 0xFF
  ret.pedalAuthorityAction = int(getattr(cs, 'pedal_authority_action', 0)) & 0xFF
  ret.pedalCommandCounter = int(getattr(cs, 'pedal_command_counter', 0)) & 0xFF
  ret.pedalFeedbackState = int(cs.pedal.interceptor_state) & 0xFF
  ret.pedalFeedbackCounter = int(cs.pedal.idx) & 0xFF
  ret.pedalFirstEnabledMonoTime = max(0, int(getattr(cs, 'pedal_first_enabled_mono_time', 0)))
  ret.vdasLimitedAccel = float(getattr(cs, 'vdas_limited_accel', 0.0))
  ret.pedalCommandDi = float(getattr(cs, 'pedal_command_di', 0.0))
  ret.pedalAuthorityFailed = bool(cs.engagement.pedal_unavailable)

  # MCU nav map limit, in the car's display units: 0 off the map, 155 (all bits) unknown
  gps = cp_chassis.vl["UI_gpsVehicleSpeed"]
  map_limit = gps["UI_mppSpeedLimit"]
  if gps["UI_gpsNmeaMIA"] or not 0 < map_limit < 155:
    map_limit = 0
  ret.mapSpeedLimit = map_limit * (CV.KPH_TO_MS if gps["UI_mapSpeedLimitUnits"] else CV.MPH_TO_MS)

  # 0x238 is multiplexed on UI_roadSign and the parser decodes every signal from every frame: keep mux 4's
  road_sign = cp_chassis.vl_all["UI_driverAssistRoadSign"]
  for mux, fleet in zip(road_sign["UI_roadSign"], road_sign["UI_medianFleetSpeedMPS"], strict=True):
    if mux == 4:
      cs.map_fleet_speed = fleet
  ret.mapFleetSpeed = cs.map_fleet_speed

  return ret


def get_preap_can_parsers(CP):
  chassis_messages = [
    ("ESP_B", 0), ("BrakeMessage", 0), ("DI_state", 0), ("DI_torque2", 0),
    ("GTW_carState", 0), ("STW_ANGLHP_STAT", 0), ("EPAS_sysStatus", 0), ("STW_ACTN_RQ", 0),
    ("UI_gpsVehicleSpeed", math.nan),  # ~1 Hz from the MCU; absent while it reboots
    ("UI_driverAssistRoadSign", math.nan),  # 10 Hz from the MCU, multiplexed
  ]
  pt_messages = [("DI_torque1", 0), ("ESP_B", 0)]
  party_messages = [("ESP_B", 0)]

  pedal_bus = 0 if nap_conf.pedal_can_zero else 2
  # math.nan frequency = don't invalidate CAN health if pedal is absent
  pedal_messages = [("GAS_SENSOR", math.nan)]

  return {
    Bus.party: CANParser(DBC[CP.carFingerprint][Bus.party], party_messages, CANBUS.party),
    Bus.ap_party: CANParser(DBC[CP.carFingerprint][Bus.party], pedal_messages, pedal_bus),
    Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CANBUS.party),
    Bus.ap_pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CANBUS.party),
    Bus.chassis: CANParser(DBC[CP.carFingerprint][Bus.chassis], chassis_messages, CANBUS.party),
  }
