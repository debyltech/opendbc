#!/usr/bin/env python3
"""Tests for Pre-AP engagement FSM, specifically the brake-to-disengage path.

The panda safety layer hardcodes brake_pressed=false for Pre-AP (tesla_preap.h:340).
Brake-to-disengage is handled here in the Python layer via the PreAPEngagement FSM.
This test verifies that the brake properly drops longitudinal while keeping lateral.
"""
import unittest

from opendbc.car.tesla.preap.engagement import COOP_EXIT_BLINKER_MS, PreAPEngagement


class TestPreAPBrakeDisengage(unittest.TestCase):
  """Verify the brake-to-disengage path that the panda safety tests reference."""

  def _make_engagement(self, double_pull=False):
    return PreAPEngagement(double_pull_enabled=double_pull, double_pull_window_ms=750)

  def _engage_single_pull(self, eng, use_pedal=True):
    """Simulate a single-pull engage with pedal mode."""
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,  # MAIN rising edge
      curr_time_ms=1000, v_ego=10.0, speed_units="KPH",
      use_pedal=use_pedal, pedal_long_allowed=use_pedal,
      long_control_allowed=True, real_brake_pressed=False)

  def test_brake_drops_longitudinal_keeps_lateral(self):
    # This is the core invariant: brake drops pedal but keeps steering.
    eng = self._make_engagement()
    self._engage_single_pull(eng, use_pedal=True)
    self.assertTrue(eng.cruiseEnabled)
    self.assertTrue(eng.enableLongControl)

    # Brake rising edge
    eng.process_buttons(
      cruise_buttons=0, prev_cruise_buttons=0,
      curr_time_ms=2000, v_ego=10.0, speed_units="KPH",
      use_pedal=True, pedal_long_allowed=True,
      long_control_allowed=True, real_brake_pressed=True)

    # Longitudinal dropped, lateral stays
    self.assertTrue(eng.cruiseEnabled, "Lateral should stay active after brake")
    self.assertFalse(eng.enableLongControl, "Longitudinal should drop on brake")
    self.assertTrue(eng.enableJustCC, "Should transition to CC-only mode")

  def test_brake_no_effect_without_pedal(self):
    # In non-pedal mode (stock CC only), brake doesn't trigger any action
    # in the engagement FSM — stock CC handles its own brake disengage.
    eng = self._make_engagement()
    self._engage_single_pull(eng, use_pedal=False)
    self.assertTrue(eng.cruiseEnabled)

    eng.process_buttons(
      cruise_buttons=0, prev_cruise_buttons=0,
      curr_time_ms=2000, v_ego=10.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=True)

    # No change — stock CC handles brake disengage independently
    self.assertTrue(eng.cruiseEnabled)

  def test_held_brake_cannot_retain_longitudinal(self):
    eng = self._make_engagement()
    self._engage_single_pull(eng, use_pedal=True)

    eng.preap_brake_pressed_prev = True
    eng.process_buttons(
      cruise_buttons=0, prev_cruise_buttons=0,
      curr_time_ms=2000, v_ego=10.0, speed_units="KPH",
      use_pedal=True, pedal_long_allowed=True,
      long_control_allowed=True, real_brake_pressed=True)

    self.assertTrue(eng.cruiseEnabled)
    self.assertFalse(eng.enableLongControl)
    self.assertTrue(eng.enableJustCC)

  def test_brake_disengage_then_reengage(self):
    # After brake drops longitudinal, a stalk pull should re-engage everything.
    eng = self._make_engagement()
    self._engage_single_pull(eng, use_pedal=True)

    # Brake drops longitudinal
    eng.process_buttons(
      cruise_buttons=0, prev_cruise_buttons=0,
      curr_time_ms=2000, v_ego=10.0, speed_units="KPH",
      use_pedal=True, pedal_long_allowed=True,
      long_control_allowed=True, real_brake_pressed=True)
    self.assertFalse(eng.enableLongControl)
    self.assertTrue(eng.cruiseEnabled)

    # Release brake
    eng.process_buttons(
      cruise_buttons=0, prev_cruise_buttons=0,
      curr_time_ms=3000, v_ego=10.0, speed_units="KPH",
      use_pedal=True, pedal_long_allowed=True,
      long_control_allowed=True, real_brake_pressed=False)

    # Stalk pull re-engages
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=4000, v_ego=10.0, speed_units="KPH",
      use_pedal=True, pedal_long_allowed=True,
      long_control_allowed=True, real_brake_pressed=False)
    self.assertTrue(eng.cruiseEnabled)
    self.assertTrue(eng.enableLongControl)


class TestNoPedalCCEngage(unittest.TestCase):
  """Tests for no-pedal stock CC engage: DI state gating, double-pull behavior."""

  def _make_engagement(self):
    return PreAPEngagement(double_pull_enabled=True, double_pull_window_ms=750)

  def _double_pull(self, eng, t1=1000, t2=1400, di_cruise_state="OFF"):
    """Simulate a double-pull in no-pedal mode."""
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=t1, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state=di_cruise_state)
    eng.process_buttons(
      cruise_buttons=0, prev_cruise_buttons=2,
      curr_time_ms=t1 + 50, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state=di_cruise_state)
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=t2, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state=di_cruise_state)
    return eng

  def test_double_pull_di_off_engage_needed_set_anyway(self):
    """Double-pull with DI OFF still sets engage_needed. SET_ACCEL spoofs to
    an unarmed DI are ignored — the spoofer's 500ms ENGAGING timeout exits
    cleanly, and teslaCCNotArmed surfaces the unarmed state to the user.
    Broader gate (was STANDBY-only) avoids missing the engage when DI is
    transitioning through PRE_FAULT/STANDSTILL/etc at the second-pull frame."""
    eng = self._make_engagement()
    self._double_pull(eng, di_cruise_state="OFF")
    self.assertTrue(eng.cruiseEnabled, "Lateral should be enabled")
    self.assertTrue(eng.preap_cc_engage_needed,
                    "engage_needed fires on any non-ENABLED DI state")

  def test_double_pull_di_standby_sets_engage(self):
    """Double-pull with DI STANDBY should set engage_needed for SET_ACCEL spoof."""
    eng = self._make_engagement()
    self._double_pull(eng, di_cruise_state="STANDBY")
    self.assertTrue(eng.cruiseEnabled)
    self.assertTrue(eng.preap_cc_engage_needed, "Should engage when DI is STANDBY")

  def test_single_pull_cc_running_cancels_immediately(self):
    """Single pull with DI ENABLED: cancel fires on the same frame for safety —
    no scheduled-window delay. The spoofer's CANCEL_DELAY_FRAMES (100ms) and
    frame-slot alignment still apply downstream."""
    eng = self._make_engagement()
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=1000, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="ENABLED")
    self.assertTrue(eng.preap_cc_cancel_needed,
                    "Cancel must fire immediately on first pull, not after window")

  def test_double_pull_cc_running_cancel_then_reengage(self):
    """Double-pull with DI ENABLED: first pull fires cancel immediately
    (visible briefly on the bus), second pull re-engages. The cancel-then-
    engage flicker is the accepted tradeoff for instant single-pull cancel."""
    eng = self._make_engagement()
    self._double_pull(eng, t1=1000, t2=1400, di_cruise_state="ENABLED")
    # After the double-pull, engage_needed is the live event from the second
    # pull (single-frame semantics — the first pull's cancel_needed was on
    # an earlier frame, already consumed by the spoofer).
    self.assertTrue(
      eng.preap_cc_engage_needed,
      "Second pull within window must set engage_needed even if first pull already canceled",
    )

  def test_single_pull_cc_standby_cancels_immediately(self):
    """Single pull with DI STANDBY: cancel must fire on the same frame so any
    DI auto-engage from the driver's physical MAIN pull is killed within ~100ms.
    Was previously gated on a 750/400ms window expiry; that left CC briefly
    engaged in normal driving — see drive d0cdc986 follow-up."""
    eng = self._make_engagement()
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=1000, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="STANDBY")
    self.assertTrue(eng.preap_cc_cancel_needed,
                    "Cancel must fire on the same frame regardless of DI state")
    self.assertTrue(eng.cruiseEnabled)
    self.assertFalse(eng.enableLongControl)

  def test_happy_path_armed_double_pull_engages(self):
    """Regression: user arms CC (STANDBY), double-pulls → engage fires, no cancel."""
    eng = self._make_engagement()
    self._double_pull(eng, di_cruise_state="STANDBY")
    self.assertTrue(eng.cruiseEnabled)
    self.assertTrue(eng.preap_cc_engage_needed)
    self.assertFalse(eng.preap_cc_cancel_needed, "Must not cancel the user's armed CC")

  def test_double_pull_di_off_then_arm_and_repull(self):
    """User double-pulls with DI OFF (lateral on, engage_needed fires futilely),
    later arms cruise, pulls again."""
    eng = self._make_engagement()
    self._double_pull(eng, t1=1000, t2=1400, di_cruise_state="OFF")
    self.assertTrue(eng.preap_cc_engage_needed,
                    "Broader gate fires engage_needed on OFF too; spoofer times out")
    self.assertTrue(eng.cruiseEnabled)

    # User presses end-stalk (MAIN) to arm — seen as a first pull (>750ms later)
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=3000, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="STANDBY")
    self.assertTrue(eng.pending_enable)

    # Second pull within window — double-pull with DI now STANDBY
    eng.process_buttons(
      cruise_buttons=0, prev_cruise_buttons=2,
      curr_time_ms=3050, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="STANDBY")
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=3500, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="STANDBY")
    self.assertTrue(eng.preap_cc_engage_needed, "Should engage after arming + re-pull")


class TestNoPedalUpDownPassthrough(unittest.TestCase):
  """In no-pedal mode, up/down stalk presses must not mutate NAP's FSM. Stock CC
  speed adjust is handled by the DI reading the driver's direct stalk messages;
  NAP has nothing to contribute. See the stalk-fsm-single-pull-cancel thread."""

  def _engage_lateral_only(self, eng):
    eng.process_buttons(
      cruise_buttons=2, prev_cruise_buttons=0,
      curr_time_ms=1000, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="STANDBY")

  def test_accel_press_leaves_enable_long_false(self):
    eng = PreAPEngagement(double_pull_enabled=True, double_pull_window_ms=750)
    self._engage_lateral_only(eng)
    self.assertFalse(eng.enableLongControl)
    self.assertEqual(eng.pedal_speed_kph, 0.0)

    # Driver presses stalk up (RES_ACCEL = 16)
    eng.process_buttons(
      cruise_buttons=16, prev_cruise_buttons=0,
      curr_time_ms=2000, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="ENABLED")

    self.assertFalse(eng.enableLongControl,
                     "Up press in no-pedal must not auto-promote enableLongControl")
    self.assertEqual(eng.pedal_speed_kph, 0.0,
                     "Up press in no-pedal must not mutate pedal_speed_kph")

  def test_decel_press_leaves_enable_long_false(self):
    eng = PreAPEngagement(double_pull_enabled=True, double_pull_window_ms=750)
    self._engage_lateral_only(eng)

    eng.process_buttons(
      cruise_buttons=32, prev_cruise_buttons=0,  # DECEL_SET
      curr_time_ms=2000, v_ego=15.0, speed_units="KPH",
      use_pedal=False, pedal_long_allowed=False,
      long_control_allowed=True, real_brake_pressed=False,
      di_cruise_state="ENABLED")

    self.assertFalse(eng.enableLongControl)
    self.assertEqual(eng.pedal_speed_kph, 0.0)


if __name__ == "__main__":
  unittest.main()


coop_exit_ms = COOP_EXIT_BLINKER_MS


class TestCoopBraking(unittest.TestCase):
  """A brake press inside the co-op window pauses pedal long; lifting off resumes at the same set speed."""

  def setUp(self):
    self.eng = PreAPEngagement(double_pull_enabled=False, double_pull_window_ms=750)
    self.t = 1000
    self.step(buttons=2)  # single-pull engage
    self.step()
    self.set_kph = self.eng.pedal_speed_kph
    self.assertTrue(self.eng.enableLongControl and self.set_kph > 0)

  def step(self, brake=False, coop=False, v=10.0, a=-1.0, buttons=0, dt=10, turn=False, wheel=0.0):
    self.t += dt
    prev = getattr(self, '_prev_buttons', 0)
    self._prev_buttons = buttons
    self.eng.process_buttons(cruise_buttons=buttons, prev_cruise_buttons=prev, curr_time_ms=self.t, v_ego=v,
                             speed_units="KPH", use_pedal=True, pedal_long_allowed=True, long_control_allowed=True,
                             real_brake_pressed=brake, coop_brake=coop, a_ego=a, turn_signal=turn, steering_angle=wheel)

  def test_lifting_off_at_a_stop_with_the_blinker_on_resumes_at_turn_speed(self):
    self.step(brake=True, coop=True)
    for _ in range(300):
      self.step(brake=True, v=0.0, a=0.0, turn=True)
    self.step(v=0.0, a=0.0, turn=True)
    self.assertTrue(self.eng.enableLongControl)
    self.assertEqual(self.eng.pedal_speed_kph, 8.0)  # 5 mph in whole km/h

  def test_no_blinker_at_a_stop_or_a_straight_slowdown_keeps_the_set_speed(self):
    for v in (0.0, 7.0):
      self.setUp()
      self.step(brake=True, coop=True)
      self.step(brake=True, v=v, a=0.0, wheel=20.0)
      self.step(v=v, a=0.0)
      self.assertTrue(self.eng.enableLongControl)
      self.assertEqual(self.eng.pedal_speed_kph, self.set_kph)

  def _lift_off_moving(self, v=5.0, **kw):
    self.step(brake=True, coop=True)
    self.step(brake=True, v=v, a=0.0, **kw)
    self.step(v=v, a=0.0)

  def assert_kicked_out(self):
    self.assertFalse(self.eng.enableLongControl or self.eng.coop_brake_paused)
    self.assertEqual(self.eng.pedal_speed_kph, 0.0)
    self.assertTrue(self.eng.cruiseEnabled)  # steering stays
    self.step(v=5.0, a=0.0)
    self.assertFalse(self.eng.enableLongControl)

  def test_lifting_off_while_rolling_with_the_blinker_on_drops_to_steering_only(self):
    self._lift_off_moving(turn=True)
    self.assert_kicked_out()

  def test_a_blinker_shortly_before_the_pause_counts_as_an_exit(self):
    self.step(turn=True)
    self.step(dt=coop_exit_ms - 500)
    self._lift_off_moving()
    self.assert_kicked_out()
    self.setUp()
    self.step(turn=True)
    self.step(dt=coop_exit_ms + 500)
    self._lift_off_moving()
    self.assertTrue(self.eng.enableLongControl)  # a lane change long before is not an exit

  def test_a_turned_wheel_during_the_pause_counts_as_a_turn(self):
    self._lift_off_moving(wheel=-60.0)
    self.assert_kicked_out()

  def test_lifting_off_far_below_the_set_speed_drops_to_steering_only(self):
    for lift_v, resumes in ((10.0, False), (20.0, True)):  # set 90 km/h: 36 km/h is 54 below, 72 is 18 below
      self.eng = PreAPEngagement(double_pull_enabled=False, double_pull_window_ms=750)
      self.step(buttons=2, v=25.0)
      self.step(v=25.0)
      self._lift_off_moving(v=lift_v)
      self.assertEqual(self.eng.enableLongControl, resumes)

  def test_a_stalk_pull_during_the_pause_ends_it_and_lifting_off_does_not_resume(self):
    self.step(brake=True, coop=True)
    self.step(brake=True, buttons=2, v=20.0)
    self.step(brake=True, v=20.0)
    self.assertFalse(self.eng.coop_brake_paused)
    self.step(v=20.0, a=0.0)
    self.step(v=20.0, a=0.0)
    self.assertFalse(self.eng.enableLongControl)

  def test_press_in_window_pauses_and_release_resumes_the_set_speed(self):
    self.step(brake=True, coop=True)
    self.assertTrue(self.eng.coop_brake_paused and self.eng.cruiseEnabled)
    self.assertFalse(self.eng.enableLongControl)
    for _ in range(100):
      self.step(brake=True)  # coop is only read on the press frame
    self.assertTrue(self.eng.coop_brake_paused)
    self.step()
    self.assertTrue(self.eng.enableLongControl)
    self.assertFalse(self.eng.coop_brake_paused)
    self.assertEqual(self.eng.pedal_speed_kph, self.set_kph)

  def test_release_at_a_standstill_resumes(self):
    self.step(brake=True, coop=True)
    for _ in range(3000):  # 30 s waiting at a light
      self.step(brake=True, v=0.0, a=0.0)
    self.step(v=0.0, a=0.0)
    self.assertTrue(self.eng.enableLongControl)

  def test_press_outside_the_window_drops_as_before(self):
    self.step(brake=True, coop=False)
    self.assertFalse(self.eng.coop_brake_paused or self.eng.enableLongControl)
    self.assertEqual(self.eng.pedal_speed_kph, 0.0)
    self.step()
    self.assertFalse(self.eng.enableLongControl)

  def test_a_panic_brake_drops_and_release_does_not_resume(self):
    self.step(brake=True, coop=True)
    self.step(brake=True, a=-5.0)
    self.assertFalse(self.eng.coop_brake_paused)
    self.step()
    self.assertFalse(self.eng.enableLongControl)
    self.assertTrue(self.eng.cruiseEnabled)  # lateral stays

  def test_a_long_press_while_moving_drops(self):
    self.step(brake=True, coop=True)
    for _ in range(2100):  # 21 s moving
      self.step(brake=True, v=5.0)
    self.step()
    self.assertFalse(self.eng.enableLongControl)

  def test_cancel_while_paused_does_not_resume(self):
    self.step(brake=True, coop=True)
    self.step(brake=True, buttons=1, dt=1000)  # CANCEL, past the echo window
    self.step(brake=True)
    self.step()
    self.assertFalse(self.eng.cruiseEnabled or self.eng.enableLongControl or self.eng.coop_brake_paused)


class TestCoopLaunch(unittest.TestCase):
  """Co-op braking from a stop: engage with the brake held at a standstill, lift off to go."""

  def make(self, double_pull=False):
    self.eng = PreAPEngagement(double_pull_enabled=double_pull, double_pull_window_ms=750)
    self.t, self._prev = 1000, 0

  def step(self, buttons=0, brake=True, v=0.0, launch=True, dt=10, units="MPH", turn=False):
    self.t += dt
    main_edge = buttons == 2 and self._prev != 2
    self.eng.process_buttons(cruise_buttons=buttons, prev_cruise_buttons=self._prev, curr_time_ms=self.t, v_ego=v,
                             speed_units=units, use_pedal=True, pedal_long_allowed=True, long_control_allowed=True,
                             real_brake_pressed=brake, a_ego=0.0, coop_launch=launch and main_edge and brake, turn_signal=turn)
    self._prev = buttons

  def pull(self, **kw):
    self.step(buttons=2, **kw)
    self.step(**kw)

  def test_engage_at_a_stop_arms_and_lifting_off_goes_at_25_mph(self):
    self.make()
    self.pull()
    self.assertTrue(self.eng.coop_brake_paused and self.eng.cruiseEnabled)
    self.assertFalse(self.eng.enableLongControl)  # no gas while the brake is held
    self.assertAlmostEqual(self.eng.pedal_speed_kph, 25 * 1.609344, places=3)
    self.step(brake=False)
    self.assertTrue(self.eng.enableLongControl)
    self.assertAlmostEqual(self.eng.pedal_speed_kph, 25 * 1.609344, places=3)

  def test_engage_at_a_stop_sign_with_the_blinker_on_lifts_off_at_5_mph(self):
    self.make()
    self.pull(turn=True)
    self.step(brake=False, turn=True)
    self.assertTrue(self.eng.enableLongControl)
    self.assertAlmostEqual(self.eng.pedal_speed_kph, 5 * 1.609344, places=3)
    self.step(buttons=4, brake=False, v=2.2, turn=True, dt=1000)  # second detent up once rolling: +5 mph
    self.step(brake=False, v=2.2, turn=True)
    self.assertAlmostEqual(self.eng.pedal_speed_kph, 10 * 1.609344, places=3)

  def test_the_last_set_speed_this_drive_is_reused(self):
    self.make()
    self.pull(brake=False, v=20.0, launch=False)  # engaged while moving at 45 mph
    self.assertTrue(self.eng.enableLongControl)
    set_kph = self.eng.pedal_speed_kph
    self.step(buttons=1, brake=False, v=20.0, dt=1000)  # cancel
    self.step(brake=False, v=0.0)
    self.pull(dt=1000)
    self.assertTrue(self.eng.coop_brake_paused)
    self.assertEqual(self.eng.pedal_speed_kph, set_kph)

  def test_the_stalk_sets_the_max_speed_before_lifting_off(self):
    self.make()
    self.pull()
    before = self.eng.pedal_speed_kph
    self.step(buttons=16, dt=1000)  # first detent up: +1 mph
    self.step()
    self.assertAlmostEqual(self.eng.pedal_speed_kph, before + 1.609344, places=3)

  def test_toggle_off_stays_lateral_only(self):
    self.make()
    self.pull(launch=False)
    self.assertFalse(self.eng.coop_brake_paused)
    self.step(brake=False)
    self.assertFalse(self.eng.enableLongControl)

  def test_double_pull_arms_only_on_the_second_pull(self):
    self.make(double_pull=True)
    self.pull()
    self.assertFalse(self.eng.coop_brake_paused)  # first pull: lateral only
    self.pull(dt=200)
    self.assertTrue(self.eng.coop_brake_paused)


class TestSignCruise(unittest.TestCase):
  """Sign mode: a double pull sets the held sign, and new signs set it again, except a repeat once the driver changed it."""
  MPH = 1.609344
  V30 = 30 * 0.44704  # m/s

  def setUp(self):
    self.eng = PreAPEngagement(double_pull_enabled=True, double_pull_window_ms=750)
    self.t, self._prev, self.mode = 1000, 0, True

  def step(self, buttons=0, dt=10, v=V30, brake=False, coop=False, launch=False, turn=False, gas=False):
    self.t += dt
    self.eng.process_buttons(cruise_buttons=buttons, prev_cruise_buttons=self._prev, curr_time_ms=self.t, v_ego=v,
                             speed_units="MPH", use_pedal=True, pedal_long_allowed=True, long_control_allowed=True,
                             real_brake_pressed=brake, coop_brake=coop, coop_launch=launch and buttons == 2 and self._prev != 2,
                             turn_signal=turn)
    self.eng.update_gas(gas, v)
    self._prev = buttons

  def pulls(self, n=2, dt=200, **kw):
    for _ in range(n):
      self.step(buttons=2, dt=dt, **kw)
      self.step(**kw)

  def stalk(self, buttons, **kw):  # 16: up 1 mph, 4: up 5 mph, 32: down 1 mph
    self.step(buttons=buttons, dt=1000, **kw)
    self.step(**kw)

  def sign(self, mph, sign_id, map_mph=0):
    self.eng.update_speed_sign(mph * 0.44704, sign_id, self.mode, map_mph * 0.44704)

  def set_mph(self):
    return round(self.eng.pedal_speed_kph / self.MPH, 3)

  def test_double_pull_sets_the_held_sign(self):
    self.sign(45, 1)
    self.pulls()
    self.assertTrue(self.eng.sign_mode and self.eng.enableLongControl)
    self.assertEqual(self.set_mph(), 45)

  def test_toggle_off_double_pull_ignores_signs(self):
    self.mode = False
    self.sign(45, 1)
    self.pulls()
    self.assertEqual(self.set_mph(), 30)
    self.sign(25, 2)
    self.assertEqual(self.set_mph(), 30)

  def test_no_sign_yet_holds_the_current_speed_until_the_first_sign(self):
    self.pulls()
    self.assertEqual(self.set_mph(), 30)
    self.sign(25, 1)
    self.assertEqual(self.set_mph(), 25)

  def test_a_sign_raises_at_most_20_mph_at_once(self):
    self.sign(85, 1)
    self.pulls()
    self.assertEqual(self.set_mph(), 50)
    self.sign(85, 2)
    self.assertEqual(self.set_mph(), 70)

  def test_a_double_pull_on_the_highway_ignores_a_held_sign_far_below(self):
    # drive b4: a misread 30 (32 with the offset) stayed held, and double pulls at 65-71 mph set 32
    self.sign(32, 1)
    self.pulls(v=71 * 0.44704)
    self.assertEqual(self.set_mph(), 71)

  def test_a_double_pull_still_takes_a_held_sign_less_than_20_mph_below(self):
    self.sign(55, 1)
    self.pulls(v=70 * 0.44704)
    self.assertEqual(self.set_mph(), 55)

  def test_a_repeat_sign_keeps_the_drivers_speed(self):
    # drive 9c, Route 103: a 40, the driver went to 43, and the next 40 put it back to 40
    self.sign(40, 1)
    self.pulls()
    for _ in range(3):
      self.stalk(16)
    self.assertEqual(self.set_mph(), 43)
    self.sign(40, 2)
    self.assertEqual(self.set_mph(), 43)
    self.sign(50, 3)  # a different sign applies
    self.assertEqual(self.set_mph(), 50)

  def test_a_repeat_sign_applies_when_the_driver_left_it(self):
    self.sign(40, 1)
    self.pulls()
    self.sign(40, 2)
    self.assertEqual(self.set_mph(), 40)

  def test_a_road_change_forgets_the_override(self):
    self.sign(40, 1)
    self.pulls()
    self.stalk(4)
    self.assertEqual(self.set_mph(), 45)
    self.sign(0, 1)  # plannerd dropped the sign after a turn
    self.sign(40, 2)  # a 40 on the new road
    self.assertEqual(self.set_mph(), 40)

  def test_a_double_pull_keeps_the_drivers_speed_under_a_sign(self):
    # drive c2, a dirt road: a 25 misread as 35 set 37, the driver went down to 20, and four double pulls set 37 again
    v = 18 * 0.44704
    self.pulls(v=v)
    self.sign(37, 1)
    self.assertEqual(self.set_mph(), 37)
    self.stalk(32, v=v)
    for _ in range(2):
      self.step(buttons=1, dt=1000, v=v)  # cancel
      self.step(v=v)
      self.pulls(v=v, dt=700)
      self.assertEqual(self.set_mph(), 18)
    self.sign(37, 2)  # the same limit again
    self.assertEqual(self.set_mph(), 18)
    self.sign(27, 3)  # another one
    self.assertEqual(self.set_mph(), 27)
    self.pulls(v=v, dt=700)
    self.assertEqual(self.set_mph(), 27)

  def test_a_turn_launch_is_not_the_drivers_speed(self):
    self.sign(35, 1)
    self.pulls()
    self.stalk(16)
    self.step(brake=True, coop=True, turn=True)
    self.step(brake=True, v=0.0, turn=True)
    self.step(v=0.0, turn=True)
    self.assertEqual(self.set_mph(), 5)
    self.pulls(dt=700)
    self.assertEqual(self.set_mph(), 35)

  def test_a_single_pull_ends_it(self):
    self.sign(45, 1)
    self.pulls()
    self.step(buttons=2, dt=2000)
    self.step()
    self.assertFalse(self.eng.enableLongControl)
    self.sign(25, 2)
    self.assertEqual(self.eng.pedal_speed_kph, 0.0)

  def test_left_turn_at_a_light_after_a_lower_sign(self):
    # drive 9d: 64 set on a 55 road, a 35 sign, stopped at a light with the left blinker, then stalk pulls at the light.
    # It showed 64 (the last set speed of the drive); now it shows the 5 mph turn launch and starts there.
    self.sign(55, 1)
    self.pulls(v=55 * 0.44704)
    for _ in range(9):
      self.stalk(16)
    self.assertEqual(self.set_mph(), 64)
    self.sign(35, 2)
    self.assertEqual(self.set_mph(), 35)
    self.step(brake=True, coop=True, turn=True)  # braking while openpilot slows: pause
    self.step(brake=True, v=0.0, turn=True)
    self.assertTrue(self.eng.coop_brake_paused)
    self.assertEqual(self.set_mph(), 5)
    self.pulls(v=0.0, brake=True, launch=True, turn=True)  # a double pull at the light re-arms the launch
    self.assertTrue(self.eng.coop_brake_paused)
    self.assertEqual(self.set_mph(), 5)
    self.step(v=0.0, turn=True)  # lift off
    self.assertTrue(self.eng.enableLongControl)
    self.assertEqual(self.set_mph(), 5)

  def test_a_launch_at_a_stop_uses_the_held_sign_not_the_drives_last_speed(self):
    self.sign(55, 1)
    self.pulls(v=55 * 0.44704)
    self.stalk(4)  # 60
    self.sign(35, 2)
    self.step(buttons=1, dt=1000)  # cancel
    self.step(v=0.0, brake=True)
    self.pulls(1, v=0.0, brake=True, launch=True, dt=1000)
    self.pulls(1, v=0.0, brake=True, launch=True)
    self.assertTrue(self.eng.coop_brake_paused)
    self.assertEqual(self.set_mph(), 35)

  def turned(self):
    """Stopped with the blinker, lifted off at 5 mph onto a road mapd says is 40."""
    self.pulls()
    self.step(brake=True, coop=True, turn=True)
    self.step(brake=True, v=0.0, turn=True)
    self.step(v=0.0, turn=True)
    self.sign(0, 0, map_mph=40)
    self.assertEqual(self.set_mph(), 5)

  def test_after_a_turn_letting_off_the_gas_sets_the_speed(self):
    self.turned()
    self.step(v=33 * 0.44704, gas=True)
    self.step(v=33 * 0.44704)
    self.assertEqual(self.set_mph(), 33)
    self.step(v=38 * 0.44704, gas=True)  # only once: later presses are ordinary overrides
    self.step(v=38 * 0.44704)
    self.assertEqual(self.set_mph(), 33)

  def test_after_a_turn_the_speed_taken_is_at_most_the_map_limit(self):
    self.turned()
    self.step(v=52 * 0.44704, gas=True)
    self.step(v=52 * 0.44704)
    self.assertEqual(self.set_mph(), 40)

  def test_after_a_turn_the_stalk_ends_the_gas_capture(self):
    self.turned()
    self.stalk(4, v=2.2)  # 5 mph -> 10 mph while rolling out of the turn
    self.step(v=30 * 0.44704, gas=True)
    self.step(v=30 * 0.44704)
    self.assertEqual(self.set_mph(), 10)
