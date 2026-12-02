"""Energy model and ledger: physics sanity and context bookkeeping."""
import math

import pytest

from openpilot.starpilot.efficiency.energy import REGEN_MAX_DECEL, resist_accel, step
from openpilot.starpilot.efficiency.ledger import STRETCH_M, Ledger, Sample, summarize

MASS = 1500.0
DT = 0.05


def drive(profile, pitch=0.0, **kw):
  """profile: list of (seconds, accel) segments starting from speed v0 (kw['v0'], default 20 m/s)."""
  v, t, ledger = kw.pop('v0', 20.0), 0.0, Ledger()
  for seconds, accel in profile:
    for _ in range(int(round(seconds / DT))):
      ledger.add(Sample(t=t, speed=v, accel=accel, pitch=pitch, mass=MASS, **kw))
      v = max(v + accel * DT, 0.0)
      t += DT
  return summarize(ledger.finish())


def test_steady_flat_cruise_costs_exactly_the_steady_baseline():
  total, _ = drive([(60, 0.0)])
  assert total.distance == pytest.approx(20.0 * 60, rel=0.01)
  assert total.propulsion == pytest.approx(total.steady, rel=1e-6)
  assert total.regen == total.friction == 0.0
  expected = MASS * resist_accel(20.0) * total.distance  # force x distance
  assert total.propulsion == pytest.approx(expected, rel=0.02)


def test_speed_up_and_brake_cycle_shows_excess_and_braking():
  total, _ = drive([(20, 0.0), (5, 1.0), (5, -1.0), (20, 0.0)], v0=12.0)
  assert total.excess > 0
  assert total.regen > 0 and total.friction == pytest.approx(0.0, abs=1.0)  # gentle slowdown: all within regen


def test_hard_braking_exceeds_regen_and_shows_friction():
  e = step(20.0, -(REGEN_MAX_DECEL + 3.0), 0.0, MASS, 1.0)
  assert e.friction_j > 0 and e.regen_j > 0
  assert e.propulsion_j == 0


def test_coasting_at_natural_decel_needs_no_energy():
  e = step(25.0, -resist_accel(25.0), 0.0, MASS, 1.0)
  assert e.propulsion_j == pytest.approx(0.0, abs=1e-6) and e.regen_j == pytest.approx(0.0, abs=1e-6)


def test_uphill_costs_more_and_downhill_coast_recovers():
  up = step(20.0, 0.0, math.atan(0.05), MASS, 1.0)
  flat = step(20.0, 0.0, 0.0, MASS, 1.0)
  down = step(20.0, 0.0, math.atan(-0.05), MASS, 1.0)
  assert up.propulsion_j > flat.propulsion_j
  assert down.propulsion_j == 0 and down.regen_j > 0  # holding speed downhill must brake/regen


def test_standstill_and_invalid_samples_add_nothing():
  assert step(0.0, 0.0, 0.0, MASS, 1.0) == step(float('nan'), 0.0, 0.0, MASS, 1.0)
  assert step(0.0, 0.0, 0.0, MASS, 1.0).propulsion_j == 0


def test_stretches_split_by_distance_and_mode_and_carry_context():
  total, by_context = drive([(60, 0.0)], v0=25.0, lead=True, long_active=True, experimental=True)
  ledger_stretches = sum(1 for _ in by_context)
  assert ledger_stretches == 1
  key, = by_context
  assert key == ("45-60 mph", "flat", "straight", "following", "experimental", "unknown")  # no drive mode in this test
  assert total.distance / STRETCH_M >= 4


def test_log_gap_starts_a_new_stretch():
  ledger = Ledger()
  for t in (0.0, 0.05, 0.10, 5.0, 5.05, 5.10):
    ledger.add(Sample(t=t, speed=10.0, accel=0.0, pitch=0.0, mass=MASS))
  stretches = ledger.finish()
  assert len(stretches) == 2
  assert all(s.duration <= 0.11 for s in stretches)


def test_next_drive_with_an_earlier_boot_clock_is_not_dropped(monkeypatch):
  from types import SimpleNamespace as NS
  from openpilot.starpilot.efficiency import report

  def event(which, t, **payload):
    return NS(which=lambda: which, logMonoTime=int(t * 1e9), **payload)

  def car_state(t):
    return event('carState', t, carState=NS(vEgo=20.0, aEgo=0.0, standstill=False))

  drive_a = [event('carParams', 100.0, carParams=NS(mass=1500.0))] + [car_state(100.0 + i * 0.1) for i in range(20)]
  drive_b = [event('carParams', 5.0, carParams=NS(mass=1500.0))] + [car_state(5.0 + i * 0.1) for i in range(20)]
  logs = {'a': drive_a, 'b': drive_b}
  monkeypatch.setattr('openpilot.tools.lib.logreader.LogReader', lambda name, sort_by_time=True: logs[name])
  produced = list(report.samples([__import__('pathlib').Path('a'), __import__('pathlib').Path('b')]))
  assert len(produced) == 40  # both drives' samples, despite drive b's clock starting earlier


def test_time_in_park_counts_for_nobody():
  # 2026-11-17: idling in Park (warming up, a parking-lot test) landed in the driver's stretch where the car pulled out,
  # adding fuel with no miles. Park now ends the stretch, and its fuel never reaches anyone's totals.
  ledger, t, fuel = Ledger(), 0.0, 0.0
  for parked, speed, seconds in ((True, 0.0, 25.0), (False, 0.0, 2.0), (False, 10.0, 20.0)):
    for _ in range(int(round(seconds / DT))):
      fuel += (0.0002 if parked else 0.0001) * DT   # idling in Park burns fuel too
      ledger.add(Sample(t=t, speed=speed, accel=0.0, pitch=0.0, mass=MASS, parked=parked, obd_fuel_gal=fuel))
      t += DT
  total, _ = summarize(ledger.finish())
  assert total.distance == pytest.approx(10.0 * 20.0, rel=0.02)
  assert total.obd_fuel_gal == pytest.approx(0.0001 * 22.0, rel=0.1)   # only the time out of Park


# ---- 2026-12-02: the pitch signal's zero comes off before the grade class and the wheel energy ----
PITCH_ZERO = 0.0162   # the sensor reads about +0.93 deg on level ground


def cruise_on(true_grade, zero, seconds=30.0, speed=20.0):
  """Steady driving on a road of the given true grade, as the sensor reports it, in a ledger told the given zero."""
  ledger, t = Ledger(pitch_zero=zero), 0.0
  for _ in range(int(round(seconds / DT))):
    ledger.add(Sample(t=t, speed=speed, accel=0.0, pitch=PITCH_ZERO + math.atan(true_grade), mass=MASS))
    t += DT
  return ledger.finish()


def test_the_grade_class_is_taken_from_the_zeroed_pitch():
  # 1 % of rise read 2.6 % raw ("uphill"), and a 3 % descent read 1.4 % down ("flat")
  assert {s.context()[1] for s in cruise_on(0.01, 0.0)} == {'uphill'}
  assert {s.context()[1] for s in cruise_on(0.01, PITCH_ZERO)} == {'flat'}
  assert {s.context()[1] for s in cruise_on(-0.03, 0.0)} == {'flat'}
  assert {s.context()[1] for s in cruise_on(-0.03, PITCH_ZERO)} == {'downhill'}
  assert {s.context()[1] for s in cruise_on(0.03, PITCH_ZERO)} == {'uphill'}


def test_the_wheel_energy_is_worked_out_on_the_true_slope_and_the_record_says_with_which_zero():
  level = cruise_on(0.0, PITCH_ZERO)
  distance = sum(s.distance for s in level)
  assert sum(s.propulsion for s in level) == pytest.approx(MASS * resist_accel(20.0) * distance, rel=0.02)   # level road: no climb
  raw = cruise_on(0.0, 0.0)
  climb = MASS * 9.81 * math.sin(PITCH_ZERO) * distance   # the push a hill that is not there would have needed
  assert sum(s.propulsion for s in raw) == pytest.approx(sum(s.propulsion for s in level) + climb, rel=0.02)
  record = level[0].record()
  assert record['pitch'] == pytest.approx(PITCH_ZERO, abs=1e-4) and record['pz'] == pytest.approx(PITCH_ZERO)   # raw pitch kept
  assert 'pz' not in raw[0].record()   # no zero taken off: as every drive recorded before


# ---- 2026-12-02: a stretch the BlueDriver's fuel count did not cover is not measured ----
def fuel_drive(uncovered, seconds=50.0, speed=20.0):
  """A drive with BlueDriver fuel; uncovered(t): the running total of seconds its fuel count did not cover."""
  ledger, t = Ledger(), 0.0
  for _ in range(int(round(seconds / DT))):
    ledger.add(Sample(t=t, speed=speed, accel=0.0, pitch=0.0, mass=MASS, obd_fuel_gal=0.0005 * math.floor(t),
                      obd_gap_s=uncovered(math.floor(t))))
    t += DT
  return ledger.finish()


def test_a_stretch_with_a_pause_in_the_fuel_count_is_not_measured():
  # 12.5 s stretches; the count missed 3 s around t = 15..18 (inside the second stretch)
  stretches = fuel_drive(lambda t: min(max(t - 15.0, 0.0), 3.0))
  assert len(stretches) == 4
  assert [s.obd_fuel_gal is None for s in stretches] == [False, True, False, False]
  assert stretches[1].fuel_uncovered_s == pytest.approx(3.0) and stretches[1].record()['obd_gal'] is None
  total, _ = summarize(stretches)
  assert total.obd_distance == pytest.approx(sum(s.distance for i, s in enumerate(stretches) if i != 1))


def test_the_reading_rhythm_alone_is_not_a_pause_and_an_older_logger_changes_nothing():
  wobble = fuel_drive(lambda t: 0.4 * (int(t) % 2))            # the count trails the clock by up to 0.4 s, back and forth
  assert all(s.obd_fuel_gal is not None for s in wobble)
  unknown = fuel_drive(lambda t: None)                          # a logger that does not say what it covered
  assert all(s.obd_fuel_gal is not None for s in unknown)
  # a 2.4 s pause split between two stretches (1 s of it before the boundary at 12.5 s): the one with most of it goes
  split = fuel_drive(lambda t: min(max(t - 11.0, 0.0), 2.4))
  assert [s.obd_fuel_gal is None for s in split] == [False, True, False, False]
