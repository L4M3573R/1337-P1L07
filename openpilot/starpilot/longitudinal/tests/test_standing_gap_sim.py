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
  assert stock[-1][1] - closer[-1][1] == pytest.approx(CLOSER, abs=0.3)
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
  assert starts[CLOSER] <= starts[0.0] + 0.1
  gaps = [run(closer, lambda t: 25., 25., 60., 40, cruise=35.)[-1][1] for closer in (0.0, CLOSER)]
  assert gaps[0] == pytest.approx(gaps[1], abs=0.05)
