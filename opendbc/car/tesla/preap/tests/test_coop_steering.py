import pytest

from opendbc.car.tesla.preap import coop_steering
from opendbc.car.tesla.preap.coop_steering import (BLEND_IN_TIME, DT, ENTRY_TIME, HELP_ENTRY_TIME, HELP_MAX_SPEED, RATE_LEAD_MAX,
                                                     RATE_LEAD_TIME, RELEASE_TIME, TORQUE_FULL, CoopSteering)

SPEED = 15.0  # m/s


def engaged_coop(toggle=True):
  coop = CoopSteering()
  coop.update(0.0, 0.0, 0.0, SPEED, False, toggle)  # the toggle latches while steering is inactive
  return coop


def run(coop, frames, model=0.0, angle=0.0, torque=0.0, rate=0.0, speed=SPEED):
  out = model
  for _ in range(frames):
    out = coop.update(model, angle, torque, speed, True, True)
    angle += rate * DT
  return out, angle


def test_off_is_the_model_angle_whatever_the_torque():
  coop = engaged_coop(toggle=False)
  out, _ = run(coop, 100, model=3.0, angle=1.0, torque=1.8)
  assert out == 3.0


def test_toggle_waits_for_the_next_engage():
  coop = engaged_coop(toggle=False)
  for _ in range(10):
    assert coop.update(3.0, 1.0, 1.8, SPEED, True, True) == 3.0  # turned on mid-drive: still off
  coop.update(0.0, 0.0, 0.0, SPEED, False, True)
  run(coop, 20, model=3.0, angle=1.0, torque=1.8)
  assert coop.blend > 0.0


def test_light_hands_dragging_on_an_openpilot_turn_do_not_enter():
  for speed in (5.0, SPEED):
    coop = engaged_coop()
    out, _ = run(coop, 200, model=10.0, torque=-1.3, rate=20.0, speed=speed)  # wheel turning +20 deg/s, resting hands
    assert out == 10.0 and coop.blend == 0.0


def test_holding_back_an_oversteering_turn_limits_the_model_without_steering_the_other_way():
  for speed in (5.0, SPEED):
    coop = engaged_coop()
    run(coop, int(coop_steering.RESIST_ENTRY_TIME / DT) - 1, model=30.0, angle=20.0, torque=-1.5, rate=20.0, speed=speed)
    assert coop.blend == 0.0  # a brief jab is not a hold
    out, angle = run(coop, int(BLEND_IN_TIME / DT) + 2, model=30.0, angle=20.0, torque=-1.5, rate=20.0, speed=speed)
    assert angle < out < 30.0  # part of the model's extra turn taken back, never past the hands
    out, angle = run(coop, 20, model=30.0, angle=angle, torque=-2.0)
    assert out == pytest.approx(angle)  # a full hold stops the rack where the hands are
    out, angle = run(coop, 20, model=30.0, angle=angle, torque=-2.6)
    assert out < angle - 1.0  # past TORQUE_FULL it helps the driver's way
    out, _ = run(coop, int((RELEASE_TIME + 0.1) / DT), model=30.0, angle=angle)
    assert out == 30.0  # let go: back to the model


def test_steering_against_the_model_assists_once_the_wheel_turns_the_drivers_way():
  coop = engaged_coop()
  _, angle = run(coop, 15, model=30.0, angle=20.0, torque=-1.8, rate=20.0)
  held, angle = run(coop, 10, model=30.0, angle=angle, torque=-1.8)
  turning, angle = run(coop, 10, model=30.0, angle=angle, torque=-1.8, rate=-20.0)
  assert held >= angle - 1e-6 and turning < angle  # holding: no lead; turning the other way: led


def test_a_still_wheel_push_with_the_model_far_the_other_way_is_a_resist():
  coop = engaged_coop()
  out, angle = run(coop, 30, model=30.0, angle=20.0, torque=-1.8)
  assert angle - 1e-6 <= out < 30.0
  nudge = engaged_coop()
  out, angle = run(nudge, 30, model=2.0, angle=0.0, torque=-1.8)
  assert out < angle  # a nudge still leads the hands


def test_pushing_with_a_turning_wheel_enters_only_at_low_speed_after_a_firm_push():
  coop = engaged_coop()
  run(coop, int(HELP_ENTRY_TIME / DT) - 2, model=10.0, torque=1.8, rate=20.0, speed=5.0)
  assert coop.blend == 0.0  # not yet: the turn-assist entry needs the push held longer
  run(coop, 20, model=10.0, torque=1.8, rate=20.0, speed=5.0)
  assert coop.blend > 0.0
  fast = engaged_coop()
  run(fast, 200, model=10.0, torque=1.8, rate=20.0, speed=HELP_MAX_SPEED + 1.0)
  assert fast.blend == 0.0  # at speed the model's own turns stay the model's
  light = engaged_coop()
  run(light, 200, model=10.0, torque=1.2, rate=20.0, speed=5.0)
  assert light.blend == 0.0  # light hands riding along with the model's turn are not a push


def test_a_spike_shorter_than_the_entry_time_is_ignored():
  coop = engaged_coop()
  run(coop, int(ENTRY_TIME / DT) - 2, torque=1.8)
  out, _ = run(coop, 50, model=2.0, angle=2.0, torque=0.0)
  assert out == 2.0 and coop.blend == 0.0


def test_no_entry_below_the_minimum_speed():
  coop = engaged_coop()
  out, _ = run(coop, 50, model=2.0, angle=0.0, torque=1.8, speed=0.5)
  assert out == 2.0


def test_a_still_wheel_push_enters_at_intersection_speed():
  coop = engaged_coop()
  run(coop, 20, model=0.0, angle=0.0, torque=1.8, speed=4.0)
  assert coop.blend > 0.0


def test_a_fast_turn_leads_by_the_wheel_rate():
  coop = engaged_coop()
  run(coop, 60, torque=TORQUE_FULL)  # engaged from a still wheel, full blend
  angle = 0.0
  for _ in range(30):  # driver keeps turning at 40 deg/s with a full push
    out = coop.update(-50.0, angle, TORQUE_FULL, SPEED, True, True)
    ahead = out - angle
    angle += 40.0 * DT
  torque_lead = coop_steering.LEAD_DEG_PER_NM * (TORQUE_FULL - coop_steering.TORQUE_ON)
  assert ahead == pytest.approx(torque_lead + min(40.0 * RATE_LEAD_TIME, RATE_LEAD_MAX), abs=0.5)


def test_a_nudge_on_a_straight_follows_the_wheel_without_a_step():
  coop = engaged_coop()
  prev, _ = run(coop, 25)  # straight, hands resting
  out = prev
  for _ in range(60):  # 1.5 Nm push, wheel held where the driver puts it
    out = coop.update(0.0, 0.0, 1.5, SPEED, True, True)
    assert abs(out - prev) < 0.5  # no jump: the rack is already at the model angle
    prev = out
  assert coop.blend == pytest.approx((1.5 - coop_steering.TORQUE_ON) / (TORQUE_FULL - coop_steering.TORQUE_ON))
  # with a full push the target is the wheel plus a lead in the push direction
  for _ in range(int(BLEND_IN_TIME / DT) + 1):
    full = coop.update(0.0, 5.0, TORQUE_FULL, SPEED, True, True)
  assert full > 5.0
  for _ in range(25):  # the lead follows the push direction once the reversed push holds (torque is smoothed)
    out = coop.update(0.0, -5.0, -TORQUE_FULL, SPEED, True, True)
  assert out < -5.0


def test_release_hands_back_to_the_model_within_the_release_time():
  coop = engaged_coop()
  run(coop, 60, torque=TORQUE_FULL)
  assert coop.blend == 1.0
  outs = [coop.update(4.0, 2.0, 0.0, SPEED, True, True) for _ in range(int(RELEASE_TIME / DT) + 1)]
  assert outs[-1] == pytest.approx(4.0)
  steps = [b - a for a, b in zip(outs, outs[1:], strict=False)]
  assert max(abs(s) for s in steps) <= 2.0 * DT / RELEASE_TIME + 1e-9  # eases back, no snap


def test_disengaging_clears_the_blend():
  coop = engaged_coop()
  run(coop, 60, torque=TORQUE_FULL)
  coop.update(0.0, 0.0, 0.0, SPEED, False, True)
  assert coop.blend == 0.0


def test_pushing_the_way_the_model_already_steers_never_holds_it_back():
  coop = engaged_coop()
  run(coop, 60, model=10.0, angle=5.0, torque=TORQUE_FULL)
  assert coop.blend == 1.0
  assert coop.update(10.0, 5.0, TORQUE_FULL, SPEED, True, True) == 10.0  # model is ahead in the push direction
  for _ in range(25):  # pushing against it (held, as the torque is smoothed) still follows the hands
    out = coop.update(10.0, 5.0, -TORQUE_FULL, SPEED, True, True)
  assert out < 5.0


def test_a_torque_flip_for_one_sample_does_not_flip_the_target():
  # tight turns: the raw torque flipped sign every ~0.1 s with the rack and the target jumped 30-40 deg (route 78)
  coop = engaged_coop()
  run(coop, 60, model=40.0, angle=10.0, torque=TORQUE_FULL)
  steady = coop.update(40.0, 10.0, TORQUE_FULL, SPEED, True, True)
  flipped = [coop.update(40.0, 10.0, -TORQUE_FULL, SPEED, True, True) for _ in range(2)]
  assert all(abs(f - steady) < 2.0 for f in flipped)


def test_a_light_push_toward_the_blinker_enters_a_turn_quickly():
  def push(turn_dir, frames):
    coop, angle = engaged_coop(), 0.0
    for _ in range(frames):  # wheel already turning +20 deg/s, 1.1 Nm pushing the same way
      coop.update(10.0, angle, 1.1, 5.0, True, True, turn_dir)
      angle += 20.0 * DT
    return coop
  quick = int((coop_steering.TURN_HELP_ENTRY_TIME + 0.1) / DT)  # entry time plus the wheel-rate filter settling
  assert push(1, quick)._engaged  # blinker left, pushing left
  assert not push(0, 200)._engaged  # no blinker: 1.1 Nm riding a turning wheel is not a push
  assert not push(-1, 200)._engaged  # blinker right, pushing left: today's rules


def test_a_turn_toward_the_blinker_leads_further():
  def lead(turn_dir):
    coop = engaged_coop()
    run(coop, 60, torque=TORQUE_FULL, speed=5.0)
    angle = 0.0
    for _ in range(30):
      ahead = coop.update(-50.0, angle, TORQUE_FULL, 5.0, True, True, turn_dir) - angle
      angle += 100.0 * DT
    return ahead
  torque_lead = coop_steering.LEAD_DEG_PER_NM * (TORQUE_FULL - coop_steering.TORQUE_ON)
  assert lead(0) == pytest.approx(torque_lead + RATE_LEAD_MAX, abs=0.5)
  assert lead(1) == pytest.approx(torque_lead + coop_steering.TURN_RATE_LEAD_MAX, abs=0.5)


def test_the_faster_rack_only_raises_the_low_speed_rate_cap():
  from opendbc.car.lateral import apply_steer_angle_limits_vm
  from opendbc.car.tesla.interface import CarInterface
  from opendbc.car.tesla.values import CarControllerParams, CoopTurnParams
  from opendbc.car.vehicle_model import VehicleModel
  VM = VehicleModel(CarInterface.get_non_essential_params("TESLA_MODEL_S_HW3"))

  def step(params, v):
    return apply_steer_angle_limits_vm(200.0, 0.0, v, 0.0, True, params, VM)

  assert step(CarControllerParams, 3.0) == pytest.approx(CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE)
  assert step(CoopTurnParams, 3.0) == pytest.approx(CoopTurnParams.ANGLE_LIMITS.MAX_ANGLE_RATE)
  assert CoopTurnParams.ANGLE_LIMITS.MAX_ANGLE_RATE < 12  # EPAS faults at 12 deg/frame at a standstill
  assert CoopTurnParams.ANGLE_LIMITS.STEER_ANGLE_MAX == CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX


def test_unwinding_a_turn_after_the_blinker_cancels_still_enters_quickly_and_leads():
  def unwind(start, torque=-1.1, speed=3.0, frames=int((coop_steering.TURN_HELP_ENTRY_TIME + 0.1) / DT)):
    coop, angle, ahead = CoopSteering(), start, 0.0
    coop.update(start, start, 0.0, speed, False, True)  # engaged mid-turn
    for _ in range(frames):  # no blinker, the wheel (and the model) unwinding toward centre at 150 deg/s
      ahead = coop.update(angle, angle, torque, speed, True, True, 0) - angle
      angle -= 150.0 * DT
    return coop, ahead
  assert unwind(250.0)[0]._engaged
  assert not unwind(60.0)[0]._engaged  # a small angle is not a turn: a light push riding the wheel stays the model's
  assert not unwind(250.0, speed=HELP_MAX_SPEED + 1.0)[0]._engaged
  coop, ahead = unwind(250.0, torque=-TORQUE_FULL, frames=40)
  assert coop.turn_push and ahead < -RATE_LEAD_MAX - 1.0  # leads the unwind further than outside a turn


def _hard_yank(flexible):
  # route 7a t=105: a sudden 4.4 Nm yank at 29 mph; strict waits out entry and blend-in, flexible gives way at once
  coop = coop_steering.CoopSteering()
  coop.update(0.0, 0.0, 0.0, SPEED, False, True, flexible=flexible)
  run(coop, 25)
  return coop.update(0.0, 0.0, 3.0, SPEED, True, True), coop.blend


def test_flexible_gives_way_at_once_to_a_hard_push():
  out, blend = _hard_yank(flexible=True)
  assert blend == 1.0 and out > 0.0
  _, blend = _hard_yank(flexible=False)
  assert blend == 0.0
