"""Software co-op steering for pre-AP angle control.

The 2012 rack has no co-op mode (DAS_steeringControlType 2 is RESERVED), so a light push is read from the torsion-bar
torque instead: once the driver holds it from a nearly still wheel, firmly holds back a wheel the model is turning, or
(under 25 mph) pushes harder the way the wheel is already turning, the angle target follows the wheel plus a lead in the
push direction (from the torque, and from the wheel's rate while it turns that way), and hands back to the model over
about a second after release. A hard push is unchanged: the rack drops angle control itself (EPAS_eacErrorCode 3,
observed at 3.2-5 Nm) and openpilot disengages. The result still goes through apply_steer_angle_limits_vm, so the
panda's angle limits are untouched.

Thresholds come from 80 min of logged EPAS frames: resting hands on a straight stay under 0.4-0.7 Nm (p99), but read
1.3-2 Nm (p95) while openpilot turns the wheel, so entry from a moving wheel needs a firmer push. Replayed over 2.1 h of
drives, 1.0 Nm for 0.1 s enters on every still-wheel push that peaked at 1.5 Nm or more and on none under 1.2 Nm.
"""
import numpy as np

from opendbc.car.common.filter_simple import FirstOrderFilter

DT = 0.02  # s; updated with the 50 Hz steering command
TORQUE_ON = 1.0  # Nm held to enter; same as STEER_THRESHOLD, so only while openpilot already sees the wheel pressed
TORQUE_FULL = 2.0  # Nm for a full follow, well under the rack's ~3.2 Nm abort
TORQUE_OFF = 0.5  # Nm; below it the blend decays back to the model
ENTRY_TIME = 0.1  # s held above TORQUE_ON (EPAS torque updates at 25 Hz)
STILL_RATE = 5.0  # deg/s; entry from a nearly still wheel
# 15 mph kept co-op out of every intersection turn: on 2026-11-28 13 of 32 pushes and 4 of 6 disengages were below it.
MIN_SPEED = 1.0  # m/s
# Turn assist: entry while the wheel is already turning the way the driver pushes. Above 1 Nm, half the hand torque during
# the model's own turns runs with the motion (2026-11-28), so this path needs a firmer, longer push and low speed.
HELP_TORQUE_ON = 1.5  # Nm
HELP_ENTRY_TIME = 0.2  # s
HELP_MAX_SPEED = 11.0  # m/s (25 mph)
# Follow target lead beyond TORQUE_ON, in the push direction. 0.5 deg/Nm (first drive, 2026-11-28) kept the rack about
# 1 deg ahead of the hands, so the driver still did the work and hit the ~3.2 Nm abort within 0.4-0.8 s in 10 of 20 drops.
LEAD_DEG_PER_NM = 2.0
RELEASE_TIME = 1.0  # s for a full blend to decay back to the model
BLEND_IN_TIME = 0.2  # s for a full blend in, so entry with the larger lead has no step
# Rate lead: while the wheel turns the way the driver pushes, lead by where it will be. Both co-op disengages on
# 2026-11-28 were fast turns (30-100 deg/s) with the rack only 2-3 deg ahead until the torque passed the ~3.2 Nm abort.
RATE_LEAD_TIME = 0.15  # s
RATE_LEAD_MAX = 8.0  # deg
# Blinker on below HELP_MAX_SPEED: the driver has said which way the turn goes, so a push that way enters as lightly
# as from a still wheel and leads further. At the intersection drops on 2026-11-29 the rack lagged the wheel 10-37 deg.
TURN_HELP_TORQUE_ON = 1.0  # Nm
TURN_HELP_ENTRY_TIME = 0.1  # s
TURN_RATE_LEAD_TIME = 0.25  # s
TURN_RATE_LEAD_MAX = 15.0  # deg
# Well into a turn below HELP_MAX_SPEED, a push either way is the driver steering it (unwinding the exit or tightening it),
# blinker or not: all 4 turn drops on 2026-11-29 were exits, the blinker already self-cancelled, the wheel unwinding at 100-300 deg/s.
TURN_WHEEL_ANGLE = 90.0  # deg
# Resist: holding back a wheel the model is turning (an oversteer, a lurch toward a side road). Across 1.0 h of drives to
# 2026-12-01, every rack abort from a push against the wheel's motion held 1.5 Nm for 0.1 s first, 0.16-2 s before the abort;
# only 6 other pushes did, so resting hands dragging on the model's turns stay under it.
RESIST_TORQUE_ON = 1.5  # Nm
RESIST_ENTRY_TIME = 0.1  # s
# While resisting, co-op only takes back what the model wants beyond the wheel, in proportion to the torque (all of it by
# TORQUE_FULL); it steers the driver's way only past TORQUE_FULL, or once the wheel turns the driver's way. A still-wheel
# entry is a resist too when the model sits this far the other way: 95% of nudges enter within 3 deg of it, resists 6-64.
RESIST_GAP = 5.0  # deg
# The lead and the "the driver pushes the model's way" check use a smoothed torque: in tight turns the raw torque flipped
# sign every ~0.1 s with the rack, the target jumped between the model and the wheel (30-40 deg apart) and the fight grew
# until the EPAS aborted (routes 78 t=161, 7a t=48). Entry and release still use the raw torque.
TORQUE_TAU = 0.15  # s
# Flexible mode (NAPCoopSteerMode=1): past this the rack gives way at once (no entry hold, no blend-in, lead even when
# holding back), to stay under the EPAS hands-on abort at ~3.5-4 Nm.
FLEX_YIELD_TORQUE = 2.5  # Nm
TORQUE_TO_ANGLE_SIGN = 1.0  # positive steeringTorque turns steeringAngleDeg up (both negated EPAS signals; confirmed 2026-11-28)
# Flexible pause: while the driver holds the wheel, steer to it plus this much toward the model. At speed a 3 deg gap
# costs the driver ~0.1-0.6 Nm, well under the EPAS hands-on abort at 2.7-5.8 Nm (routes 7d/7e).
LIGHT_PULL_DEG = 3.0


def light_pull_target(model_angle: float, measured_angle: float) -> float:
  return measured_angle + float(np.clip(model_angle - measured_angle, -LIGHT_PULL_DEG, LIGHT_PULL_DEG))


class CoopSteering:
  def __init__(self):
    self.blend = 0.0
    self._held = 0.0
    self._help_held = 0.0
    self._resist_held = 0.0
    self._resisting = False
    self._engaged = False
    self.turn_push = False
    self._angle_prev: float | None = None
    self._rate = FirstOrderFilter(0.0, 0.1, DT)
    self._torque = FirstOrderFilter(0.0, TORQUE_TAU, DT)
    self._push_sign = 0.0  # last firm push direction; held through light torque so a release eases back without a snap
    self.flexible = False

  def update(self, model_angle: float, measured_angle: float, driver_torque: float, v_ego: float,
             lat_active: bool, turn_dir: int = 0, flexible: bool = False) -> float:
    """turn_dir: +1/-1 for a blinker toward positive/negative steering angle below HELP_MAX_SPEED, else 0."""
    rate = 0.0 if self._angle_prev is None else (measured_angle - self._angle_prev) / DT
    self._angle_prev = measured_angle
    self._rate.update(rate)
    smooth_torque = self._torque.update(driver_torque)

    if not lat_active:
      self.blend, self._held, self._help_held, self._resist_held, self._engaged = 0.0, 0.0, 0.0, 0.0, False
      self.flexible = flexible
      self._push_sign = 0.0
      self._resisting = False
      return model_angle

    torque = abs(driver_torque)
    self._held = self._held + DT if torque >= TORQUE_ON else 0.0
    moving = abs(self._rate.x) >= STILL_RATE
    helping = moving and np.sign(self._rate.x) == TORQUE_TO_ANGLE_SIGN * np.sign(driver_torque)
    resisting = moving and np.sign(self._rate.x) == -TORQUE_TO_ANGLE_SIGN * np.sign(driver_torque)
    self._resist_held = self._resist_held + DT if (resisting and torque >= RESIST_TORQUE_ON) else 0.0
    in_turn = abs(measured_angle) > TURN_WHEEL_ANGLE and v_ego < HELP_MAX_SPEED
    self.turn_push = in_turn or (turn_dir != 0 and TORQUE_TO_ANGLE_SIGN * np.sign(driver_torque) == turn_dir)
    help_on, help_time = (TURN_HELP_TORQUE_ON, TURN_HELP_ENTRY_TIME) if self.turn_push else (HELP_TORQUE_ON, HELP_ENTRY_TIME)
    self._help_held = self._help_held + DT if (helping and torque >= help_on) else 0.0
    if not self._engaged and v_ego > MIN_SPEED:
      still_entry = self._held >= ENTRY_TIME and abs(self._rate.x) < STILL_RATE
      help_entry = self._help_held >= help_time and v_ego < HELP_MAX_SPEED
      resist_entry = self._resist_held >= RESIST_ENTRY_TIME
      self._engaged = still_entry or help_entry or resist_entry
      model_against = np.sign(driver_torque) * (model_angle - measured_angle) <= -RESIST_GAP
      self._resisting = resist_entry or (still_entry and not help_entry and model_against)
    yielding = self.flexible and torque >= FLEX_YIELD_TORQUE and v_ego > MIN_SPEED
    if yielding:
      self._engaged, self.blend = True, 1.0
    if helping or not self._engaged or yielding:
      self._resisting = False  # the wheel turning the driver's way is steering, not holding back

    if self._engaged and torque >= TORQUE_OFF:
      want = float(np.clip((torque - TORQUE_ON) / (TORQUE_FULL - TORQUE_ON), 0.0, 1.0))
      if want > self.blend:
        self.blend = min(want, self.blend + DT / BLEND_IN_TIME)
    else:
      self.blend = max(0.0, self.blend - DT / RELEASE_TIME)
      if self.blend == 0.0 and torque < TORQUE_OFF:
        self._engaged = False

    lead_from = TORQUE_FULL if self._resisting else TORQUE_ON
    lead_torque = driver_torque if yielding else smooth_torque  # a hard push is decisive: no smoothing delay
    lead = TORQUE_TO_ANGLE_SIGN * np.sign(lead_torque) * LEAD_DEG_PER_NM * max(0.0, abs(lead_torque) - lead_from)
    follow = measured_angle + lead
    if self._engaged and helping:
      lead_time, lead_max = (TURN_RATE_LEAD_TIME, TURN_RATE_LEAD_MAX) if self.turn_push else (RATE_LEAD_TIME, RATE_LEAD_MAX)
      follow += float(np.clip(self._rate.x * lead_time, -lead_max, lead_max))
    # pushing the way the model already steers further: never hold the rack back behind it (7 of 20 drops on 2026-11-28)
    if abs(smooth_torque) >= TORQUE_OFF:
      self._push_sign = float(np.sign(smooth_torque))
    if self._push_sign * (model_angle - follow) > 0:
      follow = model_angle
    return float((1.0 - self.blend) * model_angle + self.blend * follow)
