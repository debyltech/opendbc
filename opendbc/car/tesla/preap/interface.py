import numpy as np

from opendbc.car import get_safety_config, structs
from opendbc.car.carlog import carlog
from opendbc.car.tesla.preap.nap_conf import nap_conf

# Safety param flags matching tesla_preap.h (renumbered — LONG_CONTROL removed as dead code)
PREAP_FLAG_ENABLE_PEDAL = 1
PREAP_FLAG_RADAR_EMULATION = 2
PREAP_FLAG_GAS_FASTER_ONLY = 1 << 3
PREAP_FLAG_COOP_FLEXIBLE = 1 << 7
from opendbc.car.tesla.preap.constants import (
  ACCEL_PREAP_BP, ACCEL_PREAP_PROFILES,
  PEDAL_LONG_K_BP, PEDAL_LONG_KI_V,
  REGEN_PROFILES, REGEN_PROFILE_DEFAULT,
)

try:
  from openpilot.common.params import Params as _Params
  _params = _Params()
except ImportError:
  _params = None


def get_regen_profile() -> tuple[float, float]:
  """(full-lift regen floor m/s², overspeed gain) for NAPRegenProfile; standard on any bad value."""
  profile = REGEN_PROFILE_DEFAULT
  if _params is not None:
    try:
      profile = int(_params.get("NAPRegenProfile", return_default=True))
    except (TypeError, ValueError):
      pass
  return REGEN_PROFILES.get(profile, REGEN_PROFILES[REGEN_PROFILE_DEFAULT])


def get_preap_accel_limits(current_speed):
  personality = 1
  if _params is not None:
    try:
      personality = int(_params.get("LongitudinalPersonality", return_default=True))
    except (TypeError, ValueError):
      pass
  profile = ACCEL_PREAP_PROFILES.get(personality, ACCEL_PREAP_PROFILES[1])
  a_max = float(np.interp(current_speed, ACCEL_PREAP_BP, profile))
  return get_regen_profile()[0], a_max


def get_preap_params(ret, fingerprint):
  # Build safety param flags for the standalone Pre-AP safety mode
  flags = 0
  use_pedal = nap_conf.use_pedal
  radar_enabled = nap_conf.radar_enabled
  carlog.info("Pre-AP fingerprint: use_pedal=%s radar_enabled=%s", use_pedal, radar_enabled)

  if use_pedal:
    flags |= PREAP_FLAG_ENABLE_PEDAL
  if radar_enabled:
    flags |= PREAP_FLAG_RADAR_EMULATION
  if nap_conf.coop_steer_mode == 1:
    flags |= PREAP_FLAG_COOP_FLEXIBLE
  if use_pedal and nap_conf.gas_override == 0:
    flags |= PREAP_FLAG_GAS_FASTER_ONLY

  ret.safetyConfigs = [
    get_safety_config(structs.CarParams.SafetyModel.teslaPreap, int(flags)),
  ]
  ret.radarUnavailable = not radar_enabled
  ret.steerControlType = structs.CarParams.SteerControlType.angle
  # Only claim longitudinal control when a Comma Pedal is installed. Without
  # the pedal NAP can't actuate throttle — stock Tesla CC handles speed via
  # the stalk-spoof engage/cancel in carcontroller.py, so op-long would just
  # run a planner whose output is silently discarded.
  ret.openpilotLongitudinalControl = use_pedal
  ret.pcmCruise = not use_pedal

  if use_pedal:
    ret.longitudinalTuning.kiBP = PEDAL_LONG_K_BP
    ret.longitudinalTuning.kiV = PEDAL_LONG_KI_V
    # openpilot >= 0.11.2: the PID has kp fixed at 0 and passes a_target through as feedforward
    ret.longitudinalActuatorDelay = 0.4

  # Legacy Model S steering and physical params
  ret.steerLimitTimer = 0.4
  ret.steerActuatorDelay = 0.25  # EPAS lags the angle command 0.30-0.40 s (2026-11-26 drive); lagd starts at +0.2
  ret.steerAtStandstill = True
  ret.alphaLongitudinalAvailable = False

  # Pre-AP Model S is physically the same platform as HW1/HW2/HW3 Model S.
  # Vehicle params (mass=2100, wheelbase=2.960, steerRatio=15.0, and
  # centerToFrontRatio=0.54 for RWD) come from CarSpecs in values.py — do NOT
  # override them here. Mass would double-count STD_CARGO_KG (the framework adds
  # it automatically), and centerToFront is derived from centerToFrontRatio.
  # Confirmed by Lukas (xnor-tech): identical to HW3.

  return ret
