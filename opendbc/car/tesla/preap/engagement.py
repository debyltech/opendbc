from opendbc.car import structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CruiseButtons

ButtonType = structs.CarState.ButtonEvent.Type

# Echo filter windows: suppress auto-cancel echoes from spoofed stalk messages
CANCEL_ECHO_WINDOW_MS = 600
SPOOF_ECHO_WINDOW_MS = 300

# Co-op braking: a brake press while openpilot is already
# slowing pauses pedal long and keeps the set speed; lifting off resumes, standstill included.
COOP_BRAKE_PANIC_ACCEL = -4.5  # m/s^2; harder than this is a real override (logged co-op stops peak at -3.5)
COOP_BRAKE_MOVING_TIMEOUT_MS = 20000  # brake held this long while moving: a real override
COOP_BRAKE_MOVING_SPEED = 2.0  # m/s
# Launch from a stop: the stalk engage with the brake held at a standstill arms the same pause, at the
# last set speed this drive (or 25 mph); the stalk adjusts it before lifting off.
COOP_LAUNCH_MAX_SPEED = 0.3  # m/s
COOP_LAUNCH_DEFAULT_MPH = 25
# Lifting off at a stop sign or junction with the blinker on is pulling into a turn or onto a road: the set speed drops to
# this, and the driver raises it with the stalk. Slow and annoying beats launching at 25 mph into a sharp 90-degree turn.
COOP_TURN_LAUNCH_MPH = 5
# Lifting off while still moving after a likely turn or exit, pedal cruise doesn't guess a speed: it drops to steering-only
# with the chime and a double pull sets the current speed. Route 76 (2026-12-02): a 67 mph pause on a rest-area ramp would
# have lifted off at 45 mph with 72 set. Any one of these counts: a blinker within this long before or during the pause,
# the wheel past this angle during it, or the set speed this far above the lift-off speed.
COOP_EXIT_BLINKER_MS = 10000
COOP_EXIT_WHEEL_DEG = 45.0
COOP_EXIT_SPEED_DROP_MPH = 20
# Sign mode (the camera speed signs toggle): a double pull sets the camera's held sign plus the personality offset, and each
# newly accepted sign sets it again, except a repeat of the last sign applied once the driver has changed the set speed
# (drive 9c: a second 40 reset a 44 the driver chose). A sign may raise the set speed at most this far at once: a 35
# misread as 85 must not floor it.
# Once the driver has changed the set speed with the stalk under a sign, a double pull takes the current speed until another
# sign or road (drive c2: a 25 misread as 35 set 37 on a dirt road, and each double pull at 18 mph set it again).
SIGN_RAISE_MAX_MPH = 20
# a double pull ignores a held sign this far below the speed: a stale or misread 30 dropped 71 mph to 32 (drive b4)
SIGN_DROP_MAX_MPH = 20


class PreAPEngagement:
  """Pre-AP engagement FSM: double-pull detection, target speed, brake override, CC spoof flags."""

  def __init__(self, double_pull_enabled, double_pull_window_ms):
    self.enableDoublePull = double_pull_enabled
    self.double_pull_window_ms = double_pull_window_ms

    self.cruiseEnabled = False
    self.enableLongControl = False
    self.enableJustCC = False
    self.pending_enable = False

    self.stalk_pull_time_ms = 0
    self.prev_stalk_pull_time_ms = -1000

    self.pedal_speed_kph = 0.0
    self.longCtrlEvent = None
    self.pedal_unavailable = False

    self.preap_cc_cancel_needed = False
    self.preap_cc_engage_needed = False
    self.preap_last_cc_spoof_ms = 0
    self.pending_cancel_at_ms = 0

    self.preap_brake_pressed_prev = False
    self.last_stalk_non_cancel_ms = -10000
    self.prev_steering_disengage = False
    self.coop_brake_paused = False
    self.coop_brake_moving_ms = 0
    self.coop_pause_wheel_deg = 0.0
    self.last_turn_signal_ms = -COOP_EXIT_BLINKER_MS - 1
    self.prev_time_ms = 0
    self.last_set_kph = 0.0

    self.sign_mode = False
    self.sign_kph = 0.0
    self.sign_id = 0
    self.map_kph = 0.0
    self.sign_applied_kph = 0.0  # the last sign applied, 0 once the held sign ends
    self.sign_set_kph = 0.0  # the set speed it gave
    self.sign_overridden = False  # the driver changed the set speed with the stalk since
    # a turn launch (5 mph) waits for the driver: letting off the gas sets the speed reached
    self.turn_launch = False
    self.turn_capped = False  # this pause already dropped to the turn launch
    self.gas_prev = False
    self.speed_units = "MPH"

  def update_speed_sign(self, limit_ms, sign_id, sign_mode=False, map_ms=0.0):
    """Every frame: the camera's held sign plus the offset (m/s, 0 = none), its id, whether sign mode is on, and the map's
    limit plus the offset (m/s, 0 = none). In sign mode a new id sets the set speed, unless it repeats the last sign
    applied and the driver has changed the set speed since."""
    new = sign_id != self.sign_id
    self.sign_id, self.sign_kph, self.sign_mode, self.map_kph = sign_id, limit_ms * CV.MS_TO_KPH, sign_mode, map_ms * CV.MS_TO_KPH
    if not self.sign_kph:
      self.sign_applied_kph = 0.0  # the sign ended at a road change: the driver's override goes with it
      self.sign_overridden = False
    if (new and self.sign_kph > 0 and sign_mode and self.pedal_speed_kph > 0
        and (self.enableLongControl or self.coop_brake_paused)):
      if abs(self.sign_kph - self.sign_applied_kph) < 0.5 and abs(self.pedal_speed_kph - self.sign_set_kph) > 0.5:
        carlog.info("SIGN CRUISE repeat sign %.0f kph: keeping the driver's %.0f kph", self.sign_kph, self.pedal_speed_kph)
      else:
        prev = self.pedal_speed_kph
        self._apply_sign(prev)
        carlog.info("SIGN CRUISE new sign %.0f kph: set speed %.0f -> %.0f kph", self.sign_kph, prev, self.pedal_speed_kph)

  def _drivers_speed_holds(self):
    """The driver changed the set speed since the held sign was applied."""
    return self.sign_overridden and abs(self.sign_kph - self.sign_applied_kph) < 0.5

  def _apply_sign(self, base_kph):
    """Set the held sign in display units, at most SIGN_RAISE_MAX_MPH above base_kph."""
    uom = CV.MPH_TO_KPH if self.speed_units == "MPH" else 1.0
    raise_max = round(SIGN_RAISE_MAX_MPH * CV.MPH_TO_KPH / uom) * uom
    self.pedal_speed_kph = min(round(self.sign_kph / uom) * uom, base_kph + raise_max)
    self.sign_applied_kph, self.sign_set_kph = self.sign_kph, self.pedal_speed_kph
    self.sign_overridden = False
    self.turn_launch = False

  def update_gas(self, gas_pressed, v_ego):
    """After a turn launch, letting off the gas sets the speed reached, at most the map's limit and the held sign (both
    with the offset)."""
    if self.turn_launch and self.enableLongControl and self.gas_prev and not gas_pressed:
      uom = CV.MPH_TO_KPH if self.speed_units == "MPH" else 1.0
      caps = [c for c in (self.map_kph, self.sign_kph) if c > 0]
      kph = self._capture_target_speed(v_ego, self.speed_units)
      if caps:
        kph = min(kph, round(min(caps) / uom) * uom)
      if kph > self.pedal_speed_kph:
        carlog.info("SIGN CRUISE gas let off after a turn: set speed %.0f -> %.0f kph", self.pedal_speed_kph, kph)
        self.pedal_speed_kph, self.turn_launch = kph, False
    self.gas_prev = gas_pressed

  def _turn_launch_speed(self, speed_uom_kph):
    self.turn_launch = True
    self.sign_overridden = False  # likely another road
    return min(self.pedal_speed_kph, round(COOP_TURN_LAUNCH_MPH * CV.MPH_TO_KPH / speed_uom_kph) * speed_uom_kph)

  def _drop_longitudinal_keep_lateral(self):
    was_long_active = self.enableLongControl
    if self.cruiseEnabled:
      self.enableLongControl = False
      self.enableJustCC = True
      self.pending_enable = False
      self.pedal_speed_kph = 0.0
      if was_long_active:
        self.longCtrlEvent = "pccDisabled"

  def _clear_pedal_unavailable(self):
    self.pedal_unavailable = False

  def handle_pedal_unavailable(self):
    """Drop pedal longitudinal, keep lateral, and latch a publishable fault."""
    self.pedal_unavailable = True
    self._drop_longitudinal_keep_lateral()

  def handle_steering_disengage(self, steering_disengage):
    """Reset engagement on steering disengage rising edge."""
    if steering_disengage and not self.prev_steering_disengage:
      was_long_active = self.enableLongControl
      self.cruiseEnabled = False
      self.enableLongControl = False
      self.enableJustCC = False
      self.pending_enable = False
      self.pedal_speed_kph = 0.0
      self.stalk_pull_time_ms = 0
      self.prev_stalk_pull_time_ms = -1000
      self.pending_cancel_at_ms = 0
      self._clear_pedal_unavailable()
      if was_long_active:
        self.longCtrlEvent = "pccDisabled"
    self.prev_steering_disengage = steering_disengage

  def process_buttons(self, cruise_buttons, prev_cruise_buttons, curr_time_ms,
                      v_ego, speed_units, use_pedal, pedal_long_allowed,
                      long_control_allowed, real_brake_pressed, di_cruise_state="OFF",
                      coop_brake=False, a_ego=0.0, coop_launch=False, turn_signal=False, steering_angle=0.0):
    """coop_brake: the toggle is on, Experimental is on and openpilot was slowing; read on the press frame.
    coop_launch: the same toggle, with a stalk engage while braking at a standstill.
    turn_signal: exactly one blinker is on."""
    button_events = []
    self.speed_units = speed_units
    if turn_signal:
      self.last_turn_signal_ms = curr_time_ms
    if self.coop_brake_paused:
      self.coop_pause_wheel_deg = max(self.coop_pause_wheel_deg, abs(steering_angle))
    long_control_allowed = long_control_allowed and (not use_pedal or not real_brake_pressed)

    # Stalk-spoof intent flags are single-frame events. Clear at the top so
    # downstream consumers (StockCCSpoofer) see them only on the frame they
    # are produced.
    self.preap_cc_cancel_needed = False
    self.preap_cc_engage_needed = False

    # MAIN button: rising edge only
    if cruise_buttons == CruiseButtons.MAIN and prev_cruise_buttons != CruiseButtons.MAIN:
      if self.coop_brake_paused:
        # a pull ends the pause and then does what it always does; lifting off must not re-engage (route 76: it zeroed
        # the set speed and the lift-off resumed pedal cruise at 0)
        self.coop_brake_paused = False
        self.pedal_speed_kph = 0.0
      carlog.debug("STALK MAIN | cruiseEnabled=%s enableLong=%s pending=%s pedal=%s doublePull=%s",
                   self.cruiseEnabled, self.enableLongControl, self.pending_enable,
                   use_pedal, self.enableDoublePull)
      if self.enableDoublePull:
        self._handle_double_pull(curr_time_ms, v_ego, speed_units,
                                 use_pedal, pedal_long_allowed, long_control_allowed,
                                 di_cruise_state)
      else:
        carlog.debug("STALK single-pull engage — full control")
        self.cruiseEnabled = True
        self.pending_enable = False
        self.enableLongControl = long_control_allowed
        self.enableJustCC = not long_control_allowed
        if pedal_long_allowed and self.enableLongControl:
          self._clear_pedal_unavailable()
        if pedal_long_allowed and self.enableLongControl:
          self.pedal_speed_kph = self._capture_target_speed(v_ego, speed_units)
        else:
          self.pedal_speed_kph = 0.0
          if not use_pedal and di_cruise_state == "STANDBY":
            self.preap_cc_engage_needed = True
            self.preap_last_cc_spoof_ms = curr_time_ms

    # The engage above went lateral-only because the brake is held at a stop: arm the co-op pause.
    if (coop_launch and use_pedal and pedal_long_allowed and real_brake_pressed and self.cruiseEnabled
        and self.enableJustCC and not self.enableLongControl and not self.pending_enable and not self.pedal_unavailable):
      speed_uom_kph = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
      self.pedal_speed_kph = self.last_set_kph or round(COOP_LAUNCH_DEFAULT_MPH * CV.MPH_TO_KPH / speed_uom_kph) * speed_uom_kph
      if self.sign_mode and self.sign_kph > 0 and not self._drivers_speed_holds():  # drive 9d: the last set speed (64) came from a road two signs back
        self._apply_sign(self.pedal_speed_kph)
      self.coop_brake_paused = True
      self.turn_capped = False
      self.coop_brake_moving_ms = 0
      self.coop_pause_wheel_deg = abs(steering_angle)
      carlog.debug("STALK engage at a stop with the brake held — co-op launch armed at %.1f kph", self.pedal_speed_kph)

    if cruise_buttons != prev_cruise_buttons:
      be = self._make_button_event(cruise_buttons, prev_cruise_buttons, curr_time_ms,
                                   v_ego, speed_units, use_pedal)
      button_events.append(be)

    # Double-pull window expired
    if self.pending_enable:
      if curr_time_ms - self.stalk_pull_time_ms > self.double_pull_window_ms:
        self.pending_enable = False

    # Brake drops longitudinal while keeping lateral (pedal mode only).
    # Use the level so engagement cannot acquire pedal authority under a
    # brake that was already held before the stalk request.
    if use_pedal:
      if real_brake_pressed and self.cruiseEnabled and self.enableLongControl:
        if coop_brake:
          carlog.debug("BRAKE inside the co-op window — pausing longitudinal")
          self.enableLongControl = False
          self.enableJustCC = True
          self.pending_enable = False
          self.coop_brake_paused = True
          self.coop_brake_moving_ms = 0
          self.coop_pause_wheel_deg = abs(steering_angle)
          self.turn_capped = False
        else:
          carlog.debug("BRAKE held — dropping longitudinal")
          self._drop_longitudinal_keep_lateral()
      elif self.coop_brake_paused:
        self._update_coop_brake_pause(real_brake_pressed, curr_time_ms, v_ego, a_ego, pedal_long_allowed,
                                      turn_signal, speed_units)
    else:
      self.coop_brake_paused = False
    self.preap_brake_pressed_prev = real_brake_pressed
    self.prev_time_ms = curr_time_ms
    if self.enableLongControl and self.pedal_speed_kph > 0:
      self.last_set_kph = self.pedal_speed_kph

    return button_events

  def _update_coop_brake_pause(self, real_brake_pressed, curr_time_ms, v_ego, a_ego, pedal_long_allowed,
                               turn_signal=False, speed_units="MPH"):
    if not self.cruiseEnabled or self.enableLongControl or not self.enableJustCC:
      self.coop_brake_paused = False  # cancelled, re-engaged by the stalk, or disengaged meanwhile
    elif real_brake_pressed:
      if turn_signal and v_ego < COOP_BRAKE_MOVING_SPEED and not self.turn_capped:
        self.pedal_speed_kph = self._turn_launch_speed(CV.MPH_TO_KPH if speed_units == "MPH" else 1.0)
        self.turn_capped = True  # shown now, not at lift-off (drive 9d showed 64 at a left-turn light)
      if v_ego > COOP_BRAKE_MOVING_SPEED:
        self.coop_brake_moving_ms += curr_time_ms - self.prev_time_ms
      if a_ego < COOP_BRAKE_PANIC_ACCEL or self.coop_brake_moving_ms > COOP_BRAKE_MOVING_TIMEOUT_MS:
        carlog.debug("BRAKE co-op pause ended by a hard or long press — dropping longitudinal")
        self.coop_brake_paused = False
        self.pedal_speed_kph = 0.0
        self.longCtrlEvent = "pccDisabled"
    else:
      self.coop_brake_paused = False
      speed_uom_kph = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
      exit_like = v_ego >= COOP_BRAKE_MOVING_SPEED and (
        curr_time_ms - self.last_turn_signal_ms <= COOP_EXIT_BLINKER_MS or self.coop_pause_wheel_deg > COOP_EXIT_WHEEL_DEG or
        self.pedal_speed_kph - v_ego * CV.MS_TO_KPH > COOP_EXIT_SPEED_DROP_MPH * CV.MPH_TO_KPH)
      if exit_like:
        carlog.debug("BRAKE released moving after a turn or exit — dropping longitudinal")
        self.pedal_speed_kph = 0.0
        self.longCtrlEvent = "pccDisabled"
      elif pedal_long_allowed and not self.pedal_unavailable:
        if turn_signal and v_ego < COOP_BRAKE_MOVING_SPEED and not self.turn_capped:
          self.pedal_speed_kph = self._turn_launch_speed(speed_uom_kph)
        carlog.debug("BRAKE released — resuming co-op longitudinal at %.1f kph", self.pedal_speed_kph)
        self.enableLongControl = True
        self.enableJustCC = False
        self.longCtrlEvent = "pccEnabled"
      else:
        self.pedal_speed_kph = 0.0

  def check_can_engage(self, door_open, gear_shifter, seatbelt_unlatched):
    """Check engagement prerequisites. Resets state if blocked."""
    in_drive = gear_shifter == structs.CarState.GearShifter.drive
    can_engage = not door_open and in_drive and not seatbelt_unlatched
    if not can_engage and self.cruiseEnabled:
      carlog.debug("ENGAGE BLOCKED: door=%s gear=%s seatbelt=%s", door_open, gear_shifter, seatbelt_unlatched)
      self.cruiseEnabled = False
      self.enableLongControl = False
      self.enableJustCC = False
      self.pending_enable = False
      self._clear_pedal_unavailable()
    return can_engage

  def _handle_double_pull(self, curr_time_ms, v_ego, speed_units,
                          use_pedal, pedal_long_allowed, long_control_allowed,
                          di_cruise_state="OFF"):
    self.prev_stalk_pull_time_ms = self.stalk_pull_time_ms
    self.stalk_pull_time_ms = curr_time_ms
    double_pull = (self.stalk_pull_time_ms - self.prev_stalk_pull_time_ms) < self.double_pull_window_ms
    self.turn_launch = False

    if double_pull:
      self.pending_cancel_at_ms = 0
      carlog.debug("STALK double-pull (dt=%dms)", self.stalk_pull_time_ms - self.prev_stalk_pull_time_ms)
      self.cruiseEnabled = True
      self.pending_enable = False
      self.enableLongControl = long_control_allowed
      self.enableJustCC = not long_control_allowed
      if pedal_long_allowed and self.enableLongControl:
        self._clear_pedal_unavailable()
      if pedal_long_allowed and self.enableLongControl:
        self.longCtrlEvent = "pccEnabled"
        self.pedal_speed_kph = self._capture_target_speed(v_ego, speed_units)
        # sign mode: the held sign if there is one and the driver didn't change its speed, else the speed just captured
        if self.sign_mode and self.pedal_speed_kph > 0:
          if not self._drivers_speed_holds() and self.sign_kph > max(0.0, self.pedal_speed_kph - SIGN_DROP_MAX_MPH * CV.MPH_TO_KPH):
            self._apply_sign(self.pedal_speed_kph)
          carlog.info("SIGN CRUISE on: sign %.0f kph, set speed %.0f kph", self.sign_kph, self.pedal_speed_kph)
      else:
        self.pedal_speed_kph = 0.0
        # Always fire engage_needed on a no-pedal double-pull. The first pull
        # already fired an immediate cancel; even if di_cruise_state still
        # reads ENABLED at this frame (CAN lag — DI hasn't observed the cancel
        # yet), our cancel is in-flight and will land within ~100ms, dropping
        # DI to STANDBY. The spoofer's ENGAGING phase exits cleanly if DI is
        # observed ENABLED on any frame, so a no-op retry costs nothing.
        if not use_pedal:
          self.preap_cc_engage_needed = True
          self.preap_last_cc_spoof_ms = curr_time_ms
    else:
      carlog.debug("STALK first pull — lateral only (window=%dms)", self.double_pull_window_ms)
      was_long_active = self.enableLongControl
      self.cruiseEnabled = True
      self.enableLongControl = False
      self.enableJustCC = True
      self.pedal_speed_kph = 0.0
      self.pending_enable = True
      if was_long_active:
        self.longCtrlEvent = "pccDisabled"
      # No-pedal: the driver's physical MAIN pull engages stock CC at the DI
      # whenever it's armed (STANDBY → ENABLED on the same pull). Fire the
      # cancel immediately so unintended CC engagement is killed within ~100 ms
      # (CANCEL_DELAY_FRAMES + frame slot alignment in the spoofer). A
      # subsequent second pull within the window will set engage_needed and
      # the spoofer will re-engage via SET_ACCEL — visible briefly as a
      # cancel-then-engage flicker, which is the safety-favoring tradeoff.
      if not use_pedal:
        self.preap_cc_cancel_needed = True
        self.preap_last_cc_spoof_ms = curr_time_ms

  def _make_button_event(self, cruise_buttons, prev_cruise_buttons, curr_time_ms,
                         v_ego, speed_units, use_pedal):
    be = structs.CarState.ButtonEvent()
    be.pressed = cruise_buttons != CruiseButtons.IDLE
    state = cruise_buttons if be.pressed else prev_cruise_buttons

    if state == CruiseButtons.MAIN:
      be.type = ButtonType.setCruise
      if be.pressed:
        self.last_stalk_non_cancel_ms = curr_time_ms

    elif state == CruiseButtons.CANCEL:
      # Suppress auto-cancel echoes from our spoofed stalk messages
      is_echo = (
        (self.cruiseEnabled and (curr_time_ms - self.last_stalk_non_cancel_ms) < CANCEL_ECHO_WINDOW_MS)
        or ((curr_time_ms - self.preap_last_cc_spoof_ms) < SPOOF_ECHO_WINDOW_MS)
      )
      if not is_echo:
        carlog.debug("STALK CANCEL — disabling all control")
        be.type = ButtonType.cancel
        was_long_active = self.enableLongControl
        self.cruiseEnabled = False
        self.enableLongControl = False
        self.enableJustCC = False
        self.pending_enable = False
        self.pedal_speed_kph = 0.0
        self.stalk_pull_time_ms = 0
        self.prev_stalk_pull_time_ms = -1000
        self.pending_cancel_at_ms = 0
        self._clear_pedal_unavailable()
        if was_long_active:
          self.longCtrlEvent = "pccDisabled"
      else:
        be.type = ButtonType.unknown

    elif CruiseButtons.is_accel(state):
      be.type = ButtonType.accelCruise
      if be.pressed:
        self.last_stalk_non_cancel_ms = curr_time_ms
        # No-pedal: the DI handles speed adjust natively from the driver's
        # direct stalk message — NAP stays out. Only mutate our target when
        # we own longitudinal (pedal mode, long active).
        if use_pedal and (self.enableLongControl or self.coop_brake_paused):
          speed_uom_kph = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
          actual_kph = int(v_ego * CV.MS_TO_KPH / speed_uom_kph + 0.5) * speed_uom_kph
          if state == CruiseButtons.RES_ACCEL:
            self.pedal_speed_kph = max(self.pedal_speed_kph, actual_kph) + speed_uom_kph
          else:
            self.pedal_speed_kph = max(self.pedal_speed_kph, actual_kph) + 5 * speed_uom_kph
          self.pedal_speed_kph = min(self.pedal_speed_kph, 270.0)
          self.turn_launch, self.sign_overridden = False, self.sign_applied_kph > 0

    elif CruiseButtons.is_decel(state):
      be.type = ButtonType.decelCruise
      if be.pressed:
        self.last_stalk_non_cancel_ms = curr_time_ms
        if use_pedal and (self.enableLongControl or self.coop_brake_paused):
          speed_uom_kph = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
          if state == CruiseButtons.DECEL_SET:
            self.pedal_speed_kph -= speed_uom_kph
          else:
            self.pedal_speed_kph -= 5 * speed_uom_kph
          self.pedal_speed_kph = max(self.pedal_speed_kph, 0.0)
          self.turn_launch, self.sign_overridden = False, self.sign_applied_kph > 0

    else:
      be.type = ButtonType.unknown

    return be

  @staticmethod
  def _capture_target_speed(v_ego, speed_units):
    speed_uom_kph = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
    current_speed_kph = int(v_ego * CV.MS_TO_KPH / speed_uom_kph + 0.5) * speed_uom_kph
    return max(current_speed_kph, 0.0)
