import math
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import messaging
from openpilot.common.params import Params
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.controllers.coast import (CoastOwner, CoastRuntime, ClusterRatioFilter, FEATHER_ACCEL, FEATHER_MAX_SPEED_MPS,
                                                  GLIDE_FLOOR_MARGIN, PULSE_START_LAG_S, TRANSITION_JERK, DT, carry_mps, cluster_ratio,
                                                  glide_accel, pulse_accel, regen_glide_accel)
from openpilot.starpilot.controllers.wheel_actions import WheelPublisher
from openpilot.starpilot.controllers.tests.test_wheel_actions import Publisher, DRIVE, NOW
from openpilot.starpilot.longitudinal.tests.test_cruise_ceiling import messages


def sample(owner, **changes):
  values = {'admitted': True, 'active': True, 'gas': False, 'brake': False, 'speed_mps': 20.0,
                'target_mps': 20.0, 'delta_mps': 2.0, 'pitch': 0.0, 'lead_relevant': False, 'stop_context': False}
  values.update(changes)
  return owner.sample(**values)


def test_pulse_glide_hysteresis_grade_pause_and_band():
  owner = CoastOwner()
  assert owner.toggle(14, long_active=True)
  # At the set speed it glides; the band runs the full set speed down to set - delta (18 m/s).
  assert sample(owner).pulse_coasting
  assert sample(owner, speed_mps=18.05).pulse_coasting
  assert not sample(owner, speed_mps=18.0).pulse_coasting    # glide runs to the bottom (less the speed it still loses)
  assert sample(owner, speed_mps=19.89).pulsing             # pulse until the set speed is reached
  assert sample(owner, speed_mps=19.9).pulse_coasting
  assert not sample(owner, pitch=math.radians(3)).pulse_coasting
  assert not sample(owner, pitch=None).pulse_coasting
  assert not sample(owner, pitch=math.radians(2.51)).pulse_coasting
  assert sample(owner, pitch=math.radians(2.5)).pulse_coasting
  assert sample(owner, target_mps=15.0, speed_mps=15.0).speed_ceiling_mps is None


def test_pulse_glide_survives_the_speed_dip_below_zero_at_a_stop():
  # 11-13 drive: stopped at a light, vEgo filtered to -0.00014 m/s (vEgoRaw 0) and Pulse and Glide switched itself off.
  owner = CoastOwner()
  assert owner.toggle(14, long_active=True)
  for speed in (0.0002, -2.8e-07, -0.00014, -0.00026, 0.0):
    sample(owner, speed_mps=speed, brake=True)
    assert owner.pulse_glide
  assert sample(owner).pulse_coasting  # and it carries on once moving again
  sample(owner, speed_mps=-2.0)  # real reversing is still not a speed Pulse and Glide accepts
  assert not owner.pulse_glide
  owner.toggle(14, long_active=True)
  sample(owner, speed_mps=math.nan)
  assert not owner.pulse_glide


@pytest.mark.parametrize('speed', [12.0, 20.0, 27.0, 29.0, 35.0])
def test_glide_feathers_in_ev_below_the_cutoff_and_keeps_the_regen_glide_above(speed):
  owner = CoastOwner()
  owner.toggle(14, long_active=True)
  plan = sample(owner, speed_mps=speed, target_mps=speed, delta_mps=2.2)
  assert plan.pulse_coasting and not plan.pulsing
  assert plan.accel_target == pytest.approx(glide_accel(speed, 0.0))
  assert plan.brake_floor == pytest.approx(plan.accel_target - GLIDE_FLOOR_MARGIN)
  if speed < FEATHER_MAX_SPEED_MPS:
    # Just enough request to cancel regen: the Elantra stays electric with the battery about neutral.
    assert plan.accel_target == pytest.approx(FEATHER_ACCEL)
  else:
    # Above ~63 mph a lighter request starts the engine, so the natural-coast glide is kept.
    assert plan.accel_target == pytest.approx(regen_glide_accel(speed)) and plan.accel_target < -0.25


def test_glide_follows_grade_but_never_exceeds_the_set_speed():
  owner = CoastOwner()
  owner.toggle(14, long_active=True)
  assert sample(owner).pulse_coasting          # enter the glide at the set speed
  flat = sample(owner, speed_mps=19.5).accel_target
  uphill = sample(owner, speed_mps=19.5, pitch=math.radians(2.0)).accel_target
  assert uphill < flat
  # Downhill, natural coasting would speed the car up; at the set speed it holds instead.
  downhill = sample(owner, speed_mps=20.0, pitch=math.radians(-2.0)).accel_target
  assert downhill <= 0.0
  assert sample(owner, speed_mps=19.5, pitch=math.radians(-2.0)).accel_target <= 0.5


def test_pulse_is_steady_and_eases_only_just_below_the_set_speed():
  owner = CoastOwner()
  owner.toggle(14, long_active=True)
  sample(owner, speed_mps=17.95)           # below the bottom of the band: pulsing
  low = sample(owner, speed_mps=18.3)
  mid = sample(owner, speed_mps=19.0)
  assert low.pulsing and mid.pulsing and not low.pulse_coasting
  assert low.accel_target == pytest.approx(pulse_accel(18.3))
  assert mid.accel_target == pytest.approx(pulse_accel(19.0))
  # A pulse at full strength hands over to the glide early; entered gently near the top, it eases instead.
  gentle = CoastOwner()
  gentle.toggle(14, long_active=True)
  near = sample(gentle, speed_mps=19.75)
  assert near.pulsing and 0.0 < near.accel_target < pulse_accel(19.75)
  assert near.brake_floor is None
  assert pulse_accel(12.0) > pulse_accel(30.0) > 0.3


def test_far_below_the_band_ordinary_cruise_returns():
  owner = CoastOwner()
  owner.toggle(14, long_active=True)
  plan = sample(owner, speed_mps=15.0)     # band bottom is 18 m/s
  assert plan.accel_target is None and not plan.pulsing and not plan.pulse_coasting


@pytest.mark.parametrize('restriction', [{'lead_relevant': True}, {'stop_context': True}, {'target_mps': 5.0},
                                         {'target_mps': 4.0}, {'delta_mps': 0.0}])
def test_pulse_cannot_coast_into_lead_stop_or_low_target(restriction):
  owner = CoastOwner()
  owner.toggle(14, long_active=True)
  assert not sample(owner, **restriction).pulse_coasting


def test_force_coast_driver_reset_inactive_freeze_and_source_loss():
  owner = CoastOwner()
  owner.toggle(2, long_active=True)
  owner.toggle(14, long_active=True)
  assert sample(owner).force_decel
  assert sample(owner, active=False).brake_floor is None
  assert owner.force_coast and owner.pulse_glide
  assert not sample(owner, gas=True).force_decel
  assert owner.pulse_glide
  sample(owner, admitted=False)
  assert not owner.pulse_glide and not owner.force_coast


def run_planner(params, cp, *, action=0, lead=False, v_ego=None, v_cluster=None):
  class Services(dict):
    pass
  runtime, publisher = CoastRuntime(), WheelPublisher()
  sender = Publisher()
  planner = LongitudinalPlanner(cp, init_v=20.0)
  for frame in range(65):
    now = NOW + frame * 50_000_000
    data, _ = messages(lead=lead)
    sm = Services(data)
    sm['deviceState'] = NS(started=True, startedMonoTime=DRIVE)
    sm['carState'].canValid = True
    sm['carState'].vCruise = 100.0
    if v_ego is not None:
      sm['carState'].vEgo = v_ego
    if v_cluster is not None:
      sm['carState'].vEgoCluster = v_cluster
    sm['carControl'].enabled = sm['carControl'].longActive = True
    sm.logMonoTime = dict.fromkeys(sm, now)
    sm.recv_time = dict.fromkeys(sm, now / 1e9)
    sm.seen = sm.valid = sm.alive = dict.fromkeys(sm, True)
    if frame == 0 and action:
      params.put('DistanceButtonControl', action, block=True)
      command = (('DistanceButtonControl', action),)
    else:
      command = (('', 0),)
    publisher.publish(command, cp, sender, now_ns=now, drive_id=DRIVE, source_car_ns=now, source_control_ns=now)
    runtime.receive(messaging.log_from_bytes(sender.events[-1][1]), params, cp, sm, now_ns=now)
    planner.update(sm, now_ns=now, drive_id=DRIVE, wheel_coast=(runtime, params))
  return planner, runtime


def test_actual_wheel_receipt_changes_cruise_but_preserves_native_mpc_lead_braking(tmp_path):
  params = Params(str(tmp_path))
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  ordinary, _ = run_planner(params, cp)
  coast, owner = run_planner(params, cp, action=2)
  assert owner.owner.force_coast
  assert coast.a_cruise < ordinary.a_cruise
  assert coast.mpc.params[0, 4] == ordinary.mpc.params[0, 4]
  lead, _ = run_planner(params, cp, action=14, lead=True)
  native_lead, _ = run_planner(params, cp, lead=True)
  assert lead.output_a_target == pytest.approx(native_lead.output_a_target)
  assert lead.output_a_target < lead.a_cruise


def test_planner_glides_at_natural_coast_at_highway_speed(tmp_path):
  # Above the EV cut-off a lighter request starts the engine, so the cruise targets natural coast.
  params = Params(str(tmp_path))
  params.put('PulseGlideSpeedDelta', 5.0, block=True)
  params.put('IsMetric', False, block=True)
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  planner, runtime = run_planner(params, cp, action=14, v_ego=100 / 3.6)  # 62 mph: EV feather
  assert runtime.owner.pulse_glide and runtime.owner.coasting
  assert planner.a_cruise == pytest.approx(FEATHER_ACCEL, abs=0.02)


def test_band_follows_the_dash_speedometer(tmp_path):
  # Hyundai's dash reads ~2.7% above wheel speed. At a wheel speed whose dash reading has reached the
  # 100 km/h set speed, the pulse is done and the glide starts; without a dash speed it would still pulse.
  params = Params(str(tmp_path))
  params.put('PulseGlideSpeedDelta', 5.0, block=True)
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  wheel = 27.2  # m/s; the 100 km/h set speed is 27.78 m/s
  _, with_dash = run_planner(params, cp, action=14, v_ego=wheel, v_cluster=wheel * 1.027)
  _, wheel_only = run_planner(params, cp, action=14, v_ego=wheel)
  assert with_dash.owner.coasting
  assert not wheel_only.owner.coasting


@pytest.mark.parametrize('v,dash,expected', [(28.0, 28.0 * 1.027, 1.027), (28.0, 0.0, 1.0), (3.0, 3.1, 1.0),
                                             (28.0, 28.0 * 1.3, 1.0), (float('nan'), 28.0, 1.0)])
def test_cluster_ratio_accepts_only_plausible_dash_readings(v, dash, expected):
  assert cluster_ratio(NS(vEgo=v, vEgoCluster=dash)) == pytest.approx(expected)


def test_log_fields_report_phase_band_and_target():
  from openpilot.starpilot.controllers.coast import plan_log_fields
  owner = CoastOwner()
  owner.toggle(14, long_active=True)
  runtime = NS(owner=owner, cluster_ratio=1.027)
  glide = plan_log_fields(sample(owner), runtime)
  assert glide['pulseGlideEnabled'] and glide['pulseGlidePhase'] == 'glide'
  assert glide['pulseGlideBandTop'] == 20.0 and glide['pulseGlideBandBottom'] == 18.0
  assert glide['pulseGlideAccelTarget'] < 0 and glide['pulseGlideClusterRatio'] == pytest.approx(1.027)
  fresh = CoastOwner()
  fresh.toggle(14, long_active=True)
  pulse = plan_log_fields(sample(fresh, speed_mps=17.95), runtime)  # pulse targets are eased after a glide
  assert pulse['pulseGlidePhase'] == 'pulse' and pulse['pulseGlideAccelTarget'] > 0
  assert plan_log_fields(sample(owner, lead_relevant=True), runtime)['pulseGlidePhase'] == 'off'
  assert plan_log_fields(None, None) == {'pulseGlideEnabled': False, 'pulseGlidePhase': 'off'}


def test_the_published_plan_carries_the_pulse_glide_fields(tmp_path):
  from openpilot.cereal import messaging as msg
  params = Params(str(tmp_path))
  params.put('PulseGlideSpeedDelta', 5.0, block=True)
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  planner, _ = run_planner(params, cp, action=14, v_ego=100 / 3.6)

  class PublishSM(dict):
    def all_checks(self, names):
      return True
  data, _ = messages()
  sm = PublishSM(data)
  sm.logMonoTime = dict.fromkeys(sm, NOW)
  sent = {}
  planner.publish(sm, NS(send=lambda name, message: sent.__setitem__(name, message)))
  plan = msg.log_from_bytes(sent['starpilotLongitudinalPlan'].to_bytes()).starpilotLongitudinalPlan
  assert plan.pulseGlideEnabled and str(plan.pulseGlidePhase) == 'glide'
  assert plan.pulseGlideBandTop == pytest.approx(100 / 3.6, abs=0.01)
  assert plan.pulseGlideBandBottom == pytest.approx(100 / 3.6 - 5 * 0.44704, abs=0.01)
  assert plan.pulseGlideAccelTarget == pytest.approx(FEATHER_ACCEL, abs=0.02)  # 62 mph: EV feather


def test_glide_entry_and_pulse_entry_are_eased_not_stepped():
  owner = CoastOwner()
  owner.toggle(14, long_active=True)
  pulse = sample(owner, speed_mps=17.9)            # below the band: pulsing hard
  assert pulse.pulsing and pulse.accel_target > 0.5
  first = sample(owner, speed_mps=19.95)           # reaches the set speed: glide starts
  assert first.pulse_coasting
  assert first.accel_target == pytest.approx(pulse.accel_target - TRANSITION_JERK * DT)  # one eased step, no jump
  steps = [sample(owner, speed_mps=19.9).accel_target for _ in range(40)]
  assert all(b <= a + 1e-9 and a - b <= TRANSITION_JERK * DT + 1e-9 for a, b in zip([first.accel_target] + steps[:-1], steps, strict=True))
  assert steps[-1] == pytest.approx(glide_accel(19.9, 0.0))  # settles on the feather target


def test_the_ease_restarts_fresh_after_a_pause():
  owner = CoastOwner()
  owner.toggle(14, long_active=True)
  sample(owner, speed_mps=17.9)
  sample(owner, active=False)
  plan = sample(owner, speed_mps=20.0)             # resumes straight into a glide
  assert plan.accel_target == pytest.approx(glide_accel(20.0, 0.0))


def test_regen_glide_above_the_cutoff_blends_into_the_feather_below_it():
  owner = CoastOwner()
  owner.toggle(14, long_active=True)
  top = FEATHER_MAX_SPEED_MPS + 1.0
  above = sample(owner, speed_mps=top, target_mps=top, delta_mps=4.0)
  assert above.accel_target == pytest.approx(regen_glide_accel(top))
  below = sample(owner, speed_mps=FEATHER_MAX_SPEED_MPS - 0.1, target_mps=top, delta_mps=4.0)
  assert below.accel_target == pytest.approx(above.accel_target + TRANSITION_JERK * DT)  # eased toward the feather


def test_glide_hands_over_to_the_pulse_early_by_the_speed_it_still_loses():
  # A 40 mph drive dipped 0.4 mph under the band after each switch (dash 34 for a 35 bottom).
  owner = CoastOwner()
  owner.toggle(14, long_active=True)
  for _ in range(5):
    sample(owner, speed_mps=34.0, target_mps=34.0, delta_mps=4.0)   # gliding above the feather speed: regen glide
  for _ in range(10):
    assert sample(owner, speed_mps=30.5, target_mps=34.0, delta_mps=4.0).pulse_coasting
  carry = carry_mps(owner.last_target, PULSE_START_LAG_S)
  assert owner.last_target < -0.25 and carry > 0.15
  assert sample(owner, speed_mps=30.0 + carry + 0.01, target_mps=34.0, delta_mps=4.0).pulse_coasting
  carry = carry_mps(owner.last_target, PULSE_START_LAG_S)
  plan = sample(owner, speed_mps=30.0 + carry - 0.005, target_mps=34.0, delta_mps=4.0)
  assert plan.pulsing and not plan.pulse_coasting                    # before the bottom, not after it


def test_pulse_hands_over_to_the_glide_early_by_the_speed_it_still_gains():
  # The same drive overshot the set speed by 0.75 mph after each pulse (dash 41 for a 40 set speed).
  owner = CoastOwner()
  owner.toggle(14, long_active=True)
  for speed in (17.9, 18.5, 19.0, 19.2):
    assert sample(owner, speed_mps=speed).pulsing
  carry = carry_mps(owner.last_target)
  assert carry > 0.1
  assert sample(owner, speed_mps=19.9 - carry - 0.02).pulsing
  carry = carry_mps(owner.last_target)
  assert sample(owner, speed_mps=19.9 - carry + 0.01).pulse_coasting  # before the set speed, not past it


def test_carry_is_zero_for_no_or_bad_acceleration():
  assert carry_mps(0.0) == 0.0 and carry_mps(None) == 0.0 and carry_mps(float('nan')) == 0.0
  assert carry_mps(-0.3, 0.35) == pytest.approx(0.09 / (2 * TRANSITION_JERK) + 0.105)


def test_cluster_ratio_filter_averages_out_whole_mph_dash_readings():
  f = ClusterRatioFilter()
  assert f.update(NS(vEgo=2.0, vEgoCluster=2.1)) == 1.0            # unknown until a usable sample
  raw = []
  for i in range(int(90 / DT)):                                     # 90 s sweeping a 35-40 mph band
    v = 15.6 + 1.1 * (1 + math.sin(i * DT / 6.0))
    dash = round(v * 1.027 * 2.23694) / 2.23694                     # the dash shows whole mph
    raw.append(dash / v)
    value = f.update(NS(vEgo=v, vEgoCluster=dash))
  assert max(raw) - min(raw) > 0.02                                 # single samples jump around
  assert value == pytest.approx(1.027, abs=0.004)                   # the average does not
  assert f.update(NS(vEgo=20.0, vEgoCluster=26.0)) == pytest.approx(value)  # implausible reading ignored


def test_stored_band_over_5_mph_is_clamped_to_5(tmp_path, monkeypatch):
  # The glide may drop at most 5 mph under the set speed (the driver's limit); an old 7 mph setting is clamped.
  seen = []
  real = CoastOwner.sample
  monkeypatch.setattr(CoastOwner, 'sample', lambda self, **kw: (seen.append(kw['delta_mps']), real(self, **kw))[1])
  params = Params(str(tmp_path))
  params.put('IsMetric', False, block=True)
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  for stored, expected_mph in ((7.0, 5.0), (3.0, 3.0)):
    seen.clear()
    params.put('PulseGlideSpeedDelta', stored, block=True)
    run_planner(params, cp, action=14)
    assert seen and max(seen) == pytest.approx(expected_mph * 0.44704, rel=1e-6)


def test_pulse_and_glide_hands_back_to_cruise_under_a_lower_ceiling_or_when_it_would_brake():
  from openpilot.starpilot.controllers.coast import CoastPlan, yields_cruise
  set_mps = 40 * 0.44704
  pulse = CoastPlan(accel_target=0.6, pulsing=True)
  glide = CoastPlan(brake_floor=-0.1, pulse_coasting=True, accel_target=-0.05)
  # nothing else limits the speed: Pulse and Glide keeps the cruise acceleration
  assert not yields_cruise(pulse, set_mps, set_mps, set_mps - 1.0)
  assert not yields_cruise(glide, set_mps, set_mps, set_mps - 1.0)
  # a signalled turn's ceiling (10 mph) under the 40 mph band: no pulse toward the turn, no coasting into it
  turn = 10 * 0.44704
  assert yields_cruise(pulse, set_mps, turn, set_mps - 1.0)
  assert yields_cruise(glide, set_mps, turn, set_mps - 1.0)
  # a ceiling just under the set speed with the car gliding below it: the glide goes on, a pulse does not
  assert not yields_cruise(glide, set_mps, set_mps - 1.0, set_mps - 2.0)
  assert yields_cruise(pulse, set_mps, set_mps - 1.0, set_mps - 2.0)
  # its own target dropped 10 mph: the glide's pull toward it is braking past the cruise floor
  assert yields_cruise(CoastPlan(brake_floor=-1.85, pulse_coasting=True, accel_target=-1.8), set_mps, set_mps, set_mps + 4.5)
  # forced coast and no plan are not this function's business
  assert not yields_cruise(CoastPlan(True, -0.6), set_mps, turn, set_mps)
  assert not yields_cruise(None, set_mps, turn, set_mps)


# ---------- the lift before the learner's highway glide (2026-12-03) ----------
# The driver: "maybe for pulse and glide test giving 0 gas to have the car enter EV mode before going into glide".
def _highway_glide(owner, **changes):
  """One sample of a glide at 62 mph (under the feather cut-off) inside a set-65 band that reaches down to 61.5."""
  return sample(owner, speed_mps=62.0 * 0.44704, target_mps=65.0 * 0.44704, delta_mps=3.5 * 0.44704, **changes)


def _gliding_owner(tuning=True, engine_on=True, lift=True):
  from openpilot.starpilot.controllers.coast import PulseGlideTuning
  owner = CoastOwner()
  assert owner.toggle(14, long_active=True)
  owner.coasting = True
  owner.tuning = PulseGlideTuning(3.5 * 0.44704, 1.0, 0.0, lift) if tuning else None
  owner.engine_on = engine_on
  return owner


def test_the_learners_highway_glide_lifts_off_completely_until_the_engine_has_stopped_and_then_feathers():
  owner = _gliding_owner()
  for _ in range(60):   # eased in at TRANSITION_JERK, then held: no push at all while the engine runs
    plan = _highway_glide(owner)
  assert plan.pulse_coasting and plan.accel_target == pytest.approx(regen_glide_accel(62.0 * 0.44704))
  owner.engine_on = False
  for _ in range(60):
    plan = _highway_glide(owner)
  assert plan.accel_target == pytest.approx(FEATHER_ACCEL) and owner.lift_done
  owner.engine_on = True   # the engine coming back in this glide does not start another lift: no gas-and-lift inside it
  for _ in range(20):
    plan = _highway_glide(owner)
  assert plan.accel_target == pytest.approx(FEATHER_ACCEL)


def test_without_an_engine_reading_the_lift_lasts_as_long_as_a_slow_engine_stop():
  from openpilot.starpilot.controllers.coast import ENGINE_STOP_SLOW_S
  owner = _gliding_owner(engine_on=None)
  for _ in range(round(ENGINE_STOP_SLOW_S / DT) - 2):
    plan = _highway_glide(owner)
  assert plan.accel_target == pytest.approx(regen_glide_accel(62.0 * 0.44704))
  for _ in range(60):
    plan = _highway_glide(owner)
  assert plan.accel_target == pytest.approx(FEATHER_ACCEL)


def test_the_next_glide_lifts_again():
  owner = _gliding_owner(engine_on=False)
  for _ in range(40):
    _highway_glide(owner)
  assert owner.lift_done and owner.glide_s > 1.0
  sample(owner, speed_mps=61.0 * 0.44704, target_mps=65.0 * 0.44704, delta_mps=3.5 * 0.44704)   # the bottom: the pulse
  assert not owner.coasting and not owner.lift_done and owner.glide_s == 0.0


def test_the_drivers_own_glide_and_the_slower_roads_keep_the_plain_feather():
  mine = _gliding_owner(tuning=False)   # the driver's Pulse and Glide: no learner settings
  for _ in range(60):
    plan = _highway_glide(mine)
  assert plan.accel_target == pytest.approx(FEATHER_ACCEL)
  slow = _gliding_owner(lift=False)   # the learner's glide on a slower road: not measured there, so no lift
  for _ in range(60):
    plan = sample(slow, speed_mps=44.0 * 0.44704, target_mps=45.0 * 0.44704, delta_mps=2.0 * 0.44704)
  assert plan.accel_target == pytest.approx(FEATHER_ACCEL)


# ---------- the highway glide counts from EV (2026-12-03) ----------
# The driver: "instead of going immediately to gliding from a pulse, it should be able to detect when it goes into EV
# and figure out the math from there".
SET, BAND = 65.0 * 0.44704, 3.5 * 0.44704


def _anchored_owner(engine_on=True, anchor=True):
  from openpilot.starpilot.controllers.coast import PulseGlideTuning
  owner = CoastOwner()
  assert owner.toggle(14, long_active=True)
  owner.tuning = PulseGlideTuning(BAND, 1.0, 0.0, True, anchor)
  owner.engine_on = engine_on
  assert at(owner, 65.0).pulse_coasting   # the top of the band: the glide begins
  return owner


def at(owner, mph):
  return sample(owner, speed_mps=mph * 0.44704, target_mps=SET, delta_mps=BAND)


def test_an_engine_that_never_stops_gets_the_pulse_at_the_plain_bottom_of_the_band():
  owner = _anchored_owner()
  for mph in (64.0, 63.0, 62.0):
    plan = at(owner, mph)
    assert plan.pulse_coasting and plan.band_bottom_mps == pytest.approx(61.5 * 0.44704)
  assert at(owner, 61.4).pulsing and owner.ev_bottom is None


def test_once_the_engine_has_stopped_the_glide_runs_a_whole_band_from_there_but_never_past_five_under_the_set_speed():
  owner = _anchored_owner()
  at(owner, 63.0)
  owner.engine_on = False   # EV at 62.5
  plan = at(owner, 62.5)
  assert plan.band_bottom_mps == pytest.approx(60.0 * 0.44704)   # 62.5 - 3.5 would be 59: the driver's 5 mph holds
  for mph in (61.5, 61.0, 60.5, 60.2):   # under the plain bottom (61.5) and still gliding, electric
    plan = at(owner, mph)
    assert plan.pulse_coasting and plan.accel_target == pytest.approx(FEATHER_ACCEL, abs=0.2)
  assert at(owner, 59.95).pulsing
  # the next glide starts over: its band is the plain one until the engine stops again
  owner.engine_on = True
  for _ in range(400):
    if at(owner, 65.0).pulse_coasting:
      break
  assert at(owner, 64.0).band_bottom_mps == pytest.approx(61.5 * 0.44704) and owner.ev_bottom is None
  # an early EV (at 64.5) is a whole band from there, not more
  owner.engine_on = False
  assert at(owner, 64.5).band_bottom_mps == pytest.approx(61.0 * 0.44704)


def test_the_dash_ratio_reaches_the_five_mph_limit_too():
  owner = _anchored_owner()
  owner.engine_on = False
  plan = sample(owner, speed_mps=62.5 * 0.44704, target_mps=SET, delta_mps=BAND, max_delta_mps=5.0 * 0.44704 / 1.02)
  assert plan.band_bottom_mps == pytest.approx(SET - 5.0 * 0.44704 / 1.02)


def test_an_engine_that_starts_again_under_the_plain_bottom_ends_the_glide_at_once():
  owner = _anchored_owner()
  owner.engine_on = False
  at(owner, 62.5)
  assert at(owner, 61.0).pulse_coasting
  owner.engine_on = True
  assert at(owner, 60.9).pulsing and owner.ev_bottom is None
  # and one that starts again above it glides on to the plain bottom, without a second count from EV
  owner = _anchored_owner()
  owner.engine_on = False
  at(owner, 64.5)
  owner.engine_on = True
  assert at(owner, 63.0).band_bottom_mps == pytest.approx(61.5 * 0.44704)
  owner.engine_on = False
  assert at(owner, 62.5).band_bottom_mps == pytest.approx(61.5 * 0.44704) and at(owner, 61.4).pulsing


def test_without_the_anchor_the_band_stays_where_it_is():
  owner = _anchored_owner(anchor=False)   # a slower situation
  owner.engine_on = False
  assert at(owner, 62.5).band_bottom_mps == pytest.approx(61.5 * 0.44704) and at(owner, 61.4).pulsing
  mine = CoastOwner()   # the driver's own Pulse and Glide
  assert mine.toggle(14, long_active=True)
  mine.engine_on = False
  assert at(mine, 65.0).pulse_coasting and at(mine, 62.5).band_bottom_mps == pytest.approx(61.5 * 0.44704)

