"""The follow planner with the closer standing gap (standing_gap.py), on the simulated car of the maneuver tests."""
import pytest

from openpilot.selfdrive.test.longitudinal_maneuvers.plant import Plant
from openpilot.starpilot.longitudinal.standing_gap import STAND_GAP_M, STOCK_STAND_GAP_M

CLOSER = STOCK_STAND_GAP_M - STAND_GAP_M


def run(closer, lead_speed, speed, distance, seconds, cruise=20.):
  plant = Plant(lead_relevancy=True, speed=speed, distance_lead=distance, only_radar=True)
  plant.planner.closer_stopped_gap_m = closer
  out = []
  for i in range(int(seconds * plant.rate)):
    t = i * plant.ts
    result = plant.step(v_lead=lead_speed(t), v_cruise=cruise)
    out.append((t, plant.distance_lead - plant.distance, plant.speed, plant.acceleration, bool(result.get('fcw'))))
  return out


@pytest.fixture(scope='module')
def stops():
  return {closer: run(closer, lambda t: 0., 15., 90., 30) for closer in (0.0, CLOSER)}


def test_stops_two_and_a_half_meters_closer_behind_a_standing_car_without_harder_braking(stops):
  stock, closer = stops[0.0], stops[CLOSER]
  assert stock[-1][2] == closer[-1][2] == 0.0
  # closer than stock by well over a meter, and to about the 3.5 m asked for: not by a fixed 2.5 m whatever the stop
  # (2026-12-02: the closer target gives way as the real gap gets small for the car's speed, standing_gap.near_scale)
  assert stock[-1][1] - closer[-1][1] >= 1.0
  assert 3.0 <= closer[-1][1] <= 4.2
  assert min(gap for _, gap, _, _, _ in closer) >= closer[-1][1] - 0.05     # no overshoot toward the lead
  assert min(a for _, _, _, a, _ in closer) >= min(a for _, _, _, a, _ in stock) - 0.15
  assert not any(fcw for *_, fcw in closer)


def test_follows_a_lead_that_rolls_forward_and_stops_again():
  out = run(CLOSER, lambda t: 1.0 if 20 <= t < 22 else 0., 5., 40., 45)
  before = next(gap for t, gap, *_ in out if t >= 19.9)
  assert out[-1][1] == pytest.approx(before, abs=0.6) and out[-1][2] == 0.0
  assert max(v for t, _, v, _, _ in out if t > 20) < 1.5


def test_launch_is_not_later_than_stock_and_cruise_following_is_the_same():
  def lead(t):
    return min(13., 2.0 * (t - 20)) if t >= 20 else 0.
  starts = {}
  for closer in (0.0, CLOSER):
    out = run(closer, lead, 5., 40., 30)
    starts[closer] = next(t for t, _, v, _, _ in out if t > 20 and v > 0.3) - 20
  assert starts[CLOSER] <= starts[0.0] + 0.15     # two planner steps at most (the lead has to be seen pulling away first)
  assert starts[CLOSER] >= starts[0.0] - 0.4      # and not a jump ahead of it either (the driver: no faster launches)
  gaps = [run(closer, lambda t: 25., 25., 60., 40, cruise=35.)[-1][1] for closer in (0.0, CLOSER)]
  assert gaps[0] == pytest.approx(gaps[1], abs=0.05)


def test_behind_a_car_that_brakes_to_a_stop_it_does_not_end_up_on_its_bumper():
  # Bookmarked 2026-12-02 17:03:38: following at 31 mph, the lead braked to a stop at about 2.2 m/s2 and we came to
  # rest 2.2 m behind it. The planner rests about a meter shorter in such a stop than behind a standing queue, and
  # the closer target took its 2.5 m off that too (1.6 m in this simulation before the fix).
  def lead(t):
    return max(13.9 - 2.2 * max(t - 5.0, 0.0), 0.0)
  stock, closer = (run(c, lead, 13.9, 26.0, 40) for c in (0.0, CLOSER))
  assert closer[-1][2] == 0.0 and 3.0 <= closer[-1][1] <= 4.2
  assert closer[-1][1] <= stock[-1][1]                                        # still not further back than stock
  assert min(gap for _, gap, _, _, _ in closer) >= closer[-1][1] - 0.05       # and it never dips in and backs off
  assert min(a for _, _, _, a, _ in closer) >= min(a for _, _, _, a, _ in stock) - 0.3
  assert not any(fcw for *_, fcw in closer)


def test_the_closer_target_gives_way_with_the_gap_and_the_speed():
  from openpilot.starpilot.longitudinal.standing_gap import FADE_M, FLOOR_M, FLOOR_S, near_scale
  assert near_scale(30.0, 10.0) == 1.0                       # far behind: all of it
  assert near_scale(FLOOR_M, 0.0) == 0.0                     # standing at the floor: none
  assert near_scale(FLOOR_M + FLOOR_S * 3.0, 3.0) == 0.0     # 7 mph and already that near: brake for the stock distance
  assert near_scale(FLOOR_M + FADE_M / 2, 0.0) == pytest.approx(0.5)
  assert near_scale(float('nan'), 1.0) == 0.0 and near_scale(5.0, float('inf')) == 0.0
  assert near_scale(FLOOR_M, 0.0, lead_mps=1.0) == 1.0       # the lead sets off: nothing holds the launch back
  assert near_scale(FLOOR_M, 2.0, lead_mps=2.1) == 0.0       # creeping along with it is not pulling away
