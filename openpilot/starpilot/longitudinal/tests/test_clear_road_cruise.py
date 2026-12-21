"""Clear-road cruise acceleration in full-time Experimental (2026-12-19: "set to 45 and it was sticking to 35")."""
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.longitudinal.clear_road_cruise import (END_GAP_MPS, LEAD_CLEAR_M, MAX_MODEL_BRAKE, RAMP_MPS3,
                                                                ClearRoadCruise)

MPH = 0.44704
TIMES = [0.0, 0.5, 1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 10.0]
DT = 0.05
NO_LEAD = NS(present=False, dRel=0.0)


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
  ({'leads': (NS(present=True, dRel=LEAD_CLEAR_M - 5), NO_LEAD)}, 'lead'),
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
  assert step(owner, leads=(NS(present=True, dRel=120.0), NO_LEAD)) > 0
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
