"""
NAP (NotAutopilot) Parameter Keys

Single source of truth for all NAP param key names used by
the UI settings panel and Tesla Pre-AP car code.

Storage: openpilot Params system (params_keys.h)
"""


class NAPParamKeys:
  # Longitudinal Control
  ADAPTIVE_ACCEL = "NAPAdaptiveAccel"
  PEDAL_ENABLED = "NAPPedalEnabled"
  FOLLOW_DISTANCE = "NAPFollowDistance"
  REGEN_PROFILE = "NAPRegenProfile"
  # Pedal Hardware
  PEDAL_PROFILE = "NAPPedalProfile"
  PEDAL_CAN_BUS = "NAPPedalCanBus"
  PEDAL_CALIB_DONE = "NAPPedalCalibDone"
  PEDAL_CALIB_MIN = "NAPPedalCalibMin"
  PEDAL_CALIB_MAX = "NAPPedalCalibMax"
  PEDAL_CALIB_FACTOR = "NAPPedalCalibFactor"
  PEDAL_CALIB_ZERO = "NAPPedalCalibZero"
  PEDAL_ZERO_TORQUE_DI = "NAPPedalZeroTorqueDI"  # learned by PedalZeroTorque, kept across drives

  # Radar
  RADAR_ENABLED = "NAPRadarEnabled"
  RADAR_HUD = "NAPRadarHud"
  RADAR_IGNORE_HW_FAIL = "NAPRadarIgnoreHwFail"
  RADAR_BEHIND_NOSECONE = "NAPRadarBehindNosecone"
  RADAR_OFFSET = "NAPRadarOffset"
  RADAR_UPSIDE_DOWN = "NAPRadarUpsideDown"
  RADAR_DONOR_VIN = "NAPRadarDonorVin"
  RADAR_EPAS_TYPE = "NAPRadarEpasType"
  RADAR_POSITION = "NAPRadarPosition"
  RADAR_READ_VIN = "NAPRadarReadVin"
  RADAR_VIN_READ_STATUS = "NAPRadarVinReadStatus"

  # iBooster / Braking
  IBOOSTER_ENABLED = "NAPiBoosterEnabled"
  COOP_BRAKING = "NAPCoopBraking"  # Experimental only: braking while openpilot slows pauses long, lifting off resumes

  # Steering
  COOP_STEERING = "NAPCoopSteering"
  # 0 strict: an EPAS hands-on abort disengages; 1 flexible: steering pauses and resumes once the driver lets go
  COOP_STEER_MODE = "NAPCoopSteerMode"
  LANE_CHANGE_BLINKER = "NAPLaneChangeBlinker"  # openpilot holds the turn signal through a lane change
  BRAKE_FACTOR = "NAPBrakeFactor"

  # Advanced
  FORCE_PRE_AP = "NAPForcePreAP"


# Default values matching params_keys.h declarations
DEFAULTS = {
  NAPParamKeys.ADAPTIVE_ACCEL: True,
  NAPParamKeys.PEDAL_ENABLED: False,
  NAPParamKeys.FOLLOW_DISTANCE: 4,
  NAPParamKeys.REGEN_PROFILE: 1,
  NAPParamKeys.PEDAL_PROFILE: 4,
  NAPParamKeys.PEDAL_CAN_BUS: 2,
  NAPParamKeys.PEDAL_CALIB_DONE: False,
  NAPParamKeys.PEDAL_CALIB_MIN: -3.0,
  NAPParamKeys.PEDAL_CALIB_MAX: 99.6,
  NAPParamKeys.PEDAL_CALIB_FACTOR: 1.0,
  NAPParamKeys.PEDAL_CALIB_ZERO: 0.0,
  NAPParamKeys.RADAR_ENABLED: False,
  NAPParamKeys.RADAR_HUD: False,
  NAPParamKeys.RADAR_IGNORE_HW_FAIL: False,
  NAPParamKeys.RADAR_BEHIND_NOSECONE: False,
  NAPParamKeys.RADAR_OFFSET: 0.0,
  NAPParamKeys.RADAR_UPSIDE_DOWN: False,
  NAPParamKeys.RADAR_DONOR_VIN: "",
  NAPParamKeys.RADAR_EPAS_TYPE: 0,
  NAPParamKeys.RADAR_POSITION: 0,
  NAPParamKeys.IBOOSTER_ENABLED: False,
  NAPParamKeys.COOP_BRAKING: False,
  NAPParamKeys.COOP_STEER_MODE: 0,
  NAPParamKeys.BRAKE_FACTOR: 1.0,
  NAPParamKeys.FORCE_PRE_AP: False,
}
