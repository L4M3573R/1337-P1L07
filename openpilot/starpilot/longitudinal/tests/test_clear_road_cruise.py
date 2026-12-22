"""Clear-road cruise acceleration in full-time Experimental (2026-12-19: "set to 45 and it was sticking to 35")."""
import math
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.longitudinal.clear_road_cruise import (END_GAP_MPS, LEAD_NEAR_M, MAX_MODEL_BRAKE, RAMP_MPS3,
                                                                ClearRoadCruise)

MPH = 0.44704
TIMES = [0.0, 0.5, 1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 10.0]
DT = 0.05
NO_LEAD = NS(present=False, dRel=0.0)


def car(gap, speed, *, radar=False, prob=0.0, accel=0.0):
  return NS(present=True, dRel=gap, vLead=speed, aLeadK=accel, radar=radar, modelProb=prob)


def seen(gap, speed, accel=0.0):
  return car(gap, speed, radar=True, prob=0.99, accel=accel)


def steady(v):
  return [v] * len(TIMES)


def step(owner, **kw):
  v = kw.pop('v', 35 * MPH)
  base = {'enabled': True, 'v_ego': v, 'target_mps': 45 * MPH, 'model_accel': 0.0, 'model_stop': False, 'model_speeds': steady(v),
              'model_times': TIMES, 'cruise_accel': 1.0, 'mpc_accel': 1.5, 'lateral_accel': 0.0, 'leads': (NO_LEAD, NO_LEAD), 'dt': DT}
  base.update(kw)
  return owner.update(**base)


def test_the_45_set_held_at_35_speeds_up_on_the_cruise_acceleration_without_a_jolt():
  owner = ClearRoadCruise()
  out = [step(owner) for _ in range(40)]
  assert owner.reason == 'cruise to set speed'
  assert out[0] == pytest.approx(RAMP_MPS3 * DT)                     # eased in
  assert all(b - a <= RAMP_MPS3 * DT + 1e-9 for a, b in zip(out, out[1:], strict=False))
  assert out[-1] == pytest.approx(1.0)                               # the cruise acceleration, never above it
  assert step(owner, mpc_accel=0.4) == pytest.approx(0.4)            # the follow planner still bounds it


def test_a_sim_car_reaches_the_set_speed_where_the_model_alone_sticks_10_mph_under():
  owner, v = ClearRoadCruise(), 35 * MPH
  for _ in range(int(30 / DT)):
    a = step(owner, v=v, cruise_accel=min(1.0, 0.6 * (45 * MPH - v)), model_accel=0.0)
    v += a * DT
  assert 45 * MPH - v < END_GAP_MPS + 0.05


@pytest.mark.parametrize('kw, reason', [
  ({'enabled': False}, 'blocked'),
  ({'model_stop': True}, 'model slowing'),
  ({'model_accel': MAX_MODEL_BRAKE - 0.1}, 'model slowing'),
  ({'v': 8 * MPH, 'model_speeds': steady(8 * MPH)}, 'slow'),
  ({'target_mps': 35.5 * MPH}, 'at the set speed'),
  ({'lateral_accel': 1.2}, 'bend'),
  ({'model_speeds': [35 * MPH, 34 * MPH, 33 * MPH, 31 * MPH, 29 * MPH, 27 * MPH, 25 * MPH, 22 * MPH, 20 * MPH]}, 'model plans to slow'),
  ({'model_speeds': []}, 'model plans to slow'),
  ({'leads': (car(LEAD_NEAR_M - 5, 35 * MPH), NO_LEAD)}, 'lead'),
  ({'cruise_accel': float('nan')}, 'bad input'),
])
def test_it_leaves_the_model_alone_whenever_the_road_is_not_clear(kw, reason):
  owner = ClearRoadCruise()
  for _ in range(20):
    step(owner)
  assert owner.extra > 0
  model = kw.get('model_accel', 0.0)
  assert step(owner, **kw) == model and owner.reason == reason and owner.extra == 0.0   # gives way at once


def test_a_far_lead_does_not_count_and_a_faster_model_is_kept():
  owner = ClearRoadCruise()
  assert step(owner, leads=(car(120.0, 35 * MPH), NO_LEAD)) > 0
  assert step(owner, model_accel=1.3) == 1.3 and owner.reason == 'model fast enough'


def test_it_carries_on_closer_to_the_set_speed_than_it_starts():
  owner = ClearRoadCruise()
  assert step(owner, v=44.0 * MPH, target_mps=45 * MPH) == 0.0 and owner.reason == 'at the set speed'   # 1 mph under: not yet
  step(owner)
  assert step(owner, v=44.0 * MPH, model_speeds=steady(44.0 * MPH)) > 0.0                             # under way: on to the set speed


def test_a_model_forecast_trailing_the_boosted_car_is_not_a_plan_to_slow():
  """2026-12-21: the boost ran the car ahead of the model's own speed estimate, the forecast read as 'slowing' against
  the car's speed and the boost cut out every second (14 -> 38 mph in 18 s). The forecast is judged against itself."""
  owner, v, cuts = ClearRoadCruise(), 15 * MPH, 0
  for _ in range(int(20 / DT)):
    lag = 1.0   # the model's plan starts 1 m/s under the real speed and rises gently
    plan = [v - lag + 0.3 * t for t in TIMES]
    a = step(owner, v=v, model_speeds=plan, cruise_accel=min(1.2, 0.6 * (45 * MPH - v)), model_accel=0.3)
    cuts += owner.reason == 'model plans to slow'
    v += a * DT
  assert cuts == 0
  assert 45 * MPH - v < 1.0


def test_a_forecast_that_rises_then_falls_is_a_plan_to_slow():
  owner = ClearRoadCruise()
  rise_then_fall = [35 * MPH, 36 * MPH, 37 * MPH, 36 * MPH, 34 * MPH, 33 * MPH, 33 * MPH, 33 * MPH, 33 * MPH]
  assert step(owner, model_speeds=rise_then_fall) == 0.0
  assert owner.reason == 'model plans to slow'


def pumps(accels):
  """How often the acceleration swings by more than 0.3 m/s2 and back: the driver's 'press the gas and release'."""
  count, low, high, rising = 0, accels[0], accels[0], None
  for a in accels:
    low, high = min(low, a), max(high, a)
    if rising is not False and high - a > 0.3:
      count, low, rising = count + 1, a, False
    elif rising is not True and a - low > 0.3:
      high, rising = a, True
  return count


def test_a_lead_at_the_edge_of_clear_does_not_pump_the_gas():
  """2026-12-21 bookmark: 40-47 mph on a 50 set behind a car 70-85 m ahead; the boost switched on and off every second."""
  owner, v, gap, out = ClearRoadCruise(), 40 * MPH, 72.0, []
  for i in range(int(40 / DT)):
    v_lead = min(48.0, 45.0 + 0.2 * i * DT) * MPH
    out.append(step(owner, v=v, target_mps=50.3 * MPH, model_accel=0.05, cruise_accel=0.8, mpc_accel=0.8,
                    leads=(car(gap, v_lead), NO_LEAD)))
    v += out[-1] * DT
    gap += (v_lead - v) * DT
  assert pumps(out) <= 1
  assert max(abs(b - a) for a, b in zip(out, out[1:], strict=False)) <= RAMP_MPS3 * DT + 1e-6
  assert v > 45 * MPH                                                                                    # and it still speeds up


def test_a_lead_we_are_closing_on_counts_as_nearer():
  v = 40 * MPH
  same, closing = ClearRoadCruise(), ClearRoadCruise()
  for _ in range(40):
    kept = step(same, v=v, leads=(car(75.0, v), NO_LEAD))
    less = step(closing, v=v, leads=(car(75.0, v - 6.0), NO_LEAD))
  assert kept == pytest.approx(1.0) and less == 0.0 and closing.reason == 'lead'


def test_a_bend_and_the_set_speed_fade_the_boost_instead_of_switching_it():
  for sweep in ([{'lateral_accel': 0.6 + 0.005 * i} for i in range(100)],
                [{'v': (44.99 - 0.0225 * i) * MPH, 'target_mps': 45 * MPH} for i in range(100)][::-1]):
    owner = ClearRoadCruise()
    for _ in range(40):
      step(owner, **sweep[0])
    out = [step(owner, **kw) for kw in sweep]
    assert out[0] == pytest.approx(1.0) and out[-1] == 0.0
    assert max(a - b for a, b in zip(out, out[1:], strict=False)) < 0.05


@pytest.mark.parametrize('lead', [car(float('nan'), 15.0), car(100.0, float('nan'))])
def test_a_lead_that_cannot_be_read_stops_the_boost(lead):
  owner = ClearRoadCruise()
  step(owner)
  assert step(owner, leads=(lead, NO_LEAD)) == 0.0 and owner.reason == 'bad input'


def follow_accel(gap, v, v_lead, t_follow=1.45):
  """A stand-in for the follow planner: closes to its following time."""
  return max(-2.0, min(1.5, 0.08 * (gap - 4.0 - t_follow * v) + 0.6 * (v_lead - v)))


def test_a_lead_that_pulls_away_is_kept_up_with():
  """2026-12-22 bookmark 17:20:31: 30 mph on a 75 set, the car ahead at 33-38 mph went from 26 to 59 m away."""
  def drive(help_on):
    owner, v, gap, out = ClearRoadCruise(), 28 * MPH, 26.0, []
    for i in range(int(30 / DT)):
      v_lead = min(38.0, 33.0 + 0.5 * i * DT) * MPH
      a = step(owner, v=v, target_mps=75 * MPH, model_accel=0.12, cruise_accel=1.0, mpc_accel=follow_accel(gap, v, v_lead),
               model_speeds=[v + 0.1 * t for t in TIMES], leads=(seen(gap, v_lead), seen(gap + 0.5, v_lead)), enabled=help_on)
      a = min(a, follow_accel(gap, v, v_lead))
      v += a * DT
      gap += (v_lead - v) * DT
      out.append(a)
    return gap / v, out
  alone, _ = drive(False)
  kept, out = drive(True)
  assert alone > 2.5 and kept < 2.0
  assert pumps(out) <= 1
  assert max(b - a for a, b in zip(out, out[1:], strict=False)) <= RAMP_MPS3 * DT + 1e-6


@pytest.mark.parametrize('leads', [
  (car(30.0, 40 * MPH), NO_LEAD),                                      # no radar, not matched
  (car(30.0, 40 * MPH, radar=True, prob=0.5), NO_LEAD),                # the camera does not agree
  (seen(30.0, 35 * MPH - 1.6), NO_LEAD),                               # closing in on it
  (seen(30.0, 40 * MPH, accel=-1.0), NO_LEAD),                         # it brakes
  (seen(30.0, 40 * MPH), seen(20.0, 40 * MPH)),                        # another one nearer than it
  (NO_LEAD, seen(30.0, 40 * MPH)),                                     # only the second
])
def test_a_near_lead_we_should_not_chase_leaves_the_model_alone(leads):
  owner = ClearRoadCruise()
  for _ in range(20):
    assert step(owner, leads=leads) == 0.0 and owner.reason == 'lead'


def test_keeping_up_never_beats_the_follow_planner_and_stops_with_the_model():
  owner = ClearRoadCruise()
  lead = (seen(30.0, 40 * MPH), NO_LEAD)
  for _ in range(40):
    out = step(owner, leads=lead, mpc_accel=0.35)
  assert out == pytest.approx(0.35) and owner.reason == 'keeping up'
  assert step(owner, leads=lead, mpc_accel=-0.4) == 0.0                # the planner takes the lower of the two itself
  assert step(owner, leads=lead, model_stop=True) == 0.0
  assert step(owner, leads=lead, model_accel=MAX_MODEL_BRAKE - 0.1) == MAX_MODEL_BRAKE - 0.1


def test_a_lead_changing_pace_does_not_pump_the_gas():
  owner, v, gap, out = ClearRoadCruise(), 60 * MPH, 45.0, []
  for i in range(int(60 / DT)):
    v_lead = (61.0 + 2.5 * math.sin(i * DT / 3.0)) * MPH
    accel = 2.5 * MPH / 3.0 * math.cos(i * DT / 3.0)
    mpc = follow_accel(gap, v, v_lead)
    a = min(mpc, step(owner, v=v, target_mps=75 * MPH, model_accel=0.05, cruise_accel=0.8, mpc_accel=mpc, leads=(seen(gap, v_lead, accel), NO_LEAD)))
    v += a * DT
    gap += (v_lead - v) * DT
    out.append(a)
  assert pumps(out) <= 60 / (2 * math.pi * 3.0) * 2 + 1                 # at most the lead's own rhythm
