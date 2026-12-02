"""Comma versus driver fuel: matched contexts only, battery-adjusted, weighted by the driver's miles."""
import pytest

from openpilot.starpilot.efficiency.compare import MIN_MATCHED_MILES, compare, headline, stored_comparison
from openpilot.starpilot.efficiency.ledger import Totals
from openpilot.starpilot.efficiency.store import save_drive

MILE = 1609.344


def t(miles, gal, soc=0.0):
  return Totals(distance=miles * MILE, obd_distance=miles * MILE, obd_fuel_gal=gal, obd_soc_delta=soc)


def test_comma_rate_applied_to_the_drivers_miles():
  ctx = {
    ('45-60 mph', 'flat', 'straight', 'open road', 'driver'): t(10, 0.25),  # 40 mpg
    ('45-60 mph', 'flat', 'straight', 'open road', 'chill'): t(20, 0.40),  # 50 mpg
    ('15-30 mph', 'flat', 'straight', 'stop-and-go', 'driver'): t(4, 0.10),  # 40 mpg
    ('15-30 mph', 'flat', 'straight', 'stop-and-go', 'experimental'): t(1, 0.04),  # 25 mpg
  }
  c = compare(ctx)
  assert c.matched_miles == pytest.approx(14) and c.contexts == 2
  assert c.driver_gal == pytest.approx(0.35)
  assert c.comma_gal == pytest.approx(10 * 0.02 + 4 * 0.04)
  assert c.comma_saving == pytest.approx(1 - 0.36 / 0.35)


def test_contexts_only_one_side_drove_are_ignored():
  ctx = {
    ('60+ mph', 'flat', 'straight', 'open road', 'chill'): t(50, 1.0),  # comma highway only
    ('15-30 mph', 'flat', 'straight', 'stop-and-go', 'driver'): t(10, 0.5),  # driver city only
  }
  c = compare(ctx)
  assert c.matched_miles == 0 and c.comma_saving is None
  assert headline(c).startswith('collecting')


def test_battery_drain_counts_against_the_side_that_used_it():
  base = ('30-45 mph', 'flat', 'straight', 'open road')
  fair = compare({base + ('driver',): t(10, 0.25), base + ('pulse-glide',): t(10, 0.25)})
  drained = compare({base + ('driver',): t(10, 0.25), base + ('pulse-glide',): t(10, 0.25, soc=-20.0)})
  assert fair.comma_saving == pytest.approx(0.0, abs=1e-9)
  assert drained.comma_saving < 0  # same gallons but it borrowed battery


def test_headline_and_stored_ledger_round_trip(tmp_path):
  from openpilot.starpilot.efficiency.ledger import Stretch
  def stretch(mode, miles, gal):
    s = Stretch(mode, 0.0, 600.0, distance=miles * MILE, obd_first=0.0, obd_last=gal, coolant_min=90.0)
    return s
  save_drive('d1', [stretch('driver', MIN_MATCHED_MILES, 0.2), stretch('chill', MIN_MATCHED_MILES, 0.1)], tmp_path)
  c = stored_comparison(tmp_path)
  assert c.ready and c.comma_saving == pytest.approx(0.5)
  assert headline(c) == f'comma saves 50% fuel · {MIN_MATCHED_MILES:.0f} mi'


def test_drive_modes_are_never_mixed():
  ctx = {
    ('45-60 mph', 'flat', 'straight', 'open road', 'driver', 'eco'): t(10, 0.25),
    ('45-60 mph', 'flat', 'straight', 'open road', 'chill', 'sport'): t(10, 0.40),  # comma only drove Sport here
  }
  assert compare(ctx).matched_miles == 0
  ctx[('45-60 mph', 'flat', 'straight', 'open road', 'chill', 'eco')] = t(10, 0.20)
  c = compare(ctx)
  assert c.matched_miles == pytest.approx(10) and c.comma_saving == pytest.approx(0.2)


# ---- per tank: the driver's numbers keep averaging, the comma's start over at each fill-up ----
def _drive(root, drive_id, who, miles, gal):
  from openpilot.starpilot.efficiency.ledger import Stretch
  save_drive(drive_id, [Stretch(who, 0.0, 600.0, distance=miles * MILE, obd_first=0.0, obd_last=gal, coolant_min=90.0)], root)


def _tank(miles_since_fill, fill_drive=None):
  from openpilot.starpilot.efficiency.tank import TankState
  return TankState(miles_since_fill=miles_since_fill, last_range_mi=380, fills_seen=1, fill_drive=fill_drive)


def test_the_comma_counts_only_since_the_fill_up_and_the_driver_counts_every_drive(tmp_path):
  from openpilot.starpilot.efficiency.compare import tank_comparison
  _drive(tmp_path, '20261101-080000-1', 'driver', 10, 0.25)   # 40 mpg, before the fill-up: still counts
  _drive(tmp_path, '20261102-080000-1', 'chill', 10, 0.50)    # 20 mpg, the old tank: left out
  _drive(tmp_path, '20261110-080000-1', 'chill', 10, 0.20)    # 50 mpg, this tank
  c = tank_comparison(tmp_path, _tank(10.0, fill_drive='20261110-080000-1'))
  assert c.ready and c.comma_miles == pytest.approx(10) and c.matched_miles == pytest.approx(10)
  assert c.comma_saving == pytest.approx(1 - 0.20 / 0.25)
  everything = tank_comparison(tmp_path, None)   # no fill-up seen yet: every drive counts for both
  assert everything.comma_miles == pytest.approx(20)


def test_right_after_a_fill_up_the_tile_starts_collecting_again(tmp_path):
  from openpilot.starpilot.efficiency.compare import tank_headline
  _drive(tmp_path, '20261101-080000-1', 'driver', 10, 0.25)
  _drive(tmp_path, '20261102-080000-1', 'chill', 10, 0.20)
  assert tank_headline(tmp_path, _tank(0.0, fill_drive='20261103-080000-1')) == 'this tank: collecting 0.0 of 5 mi'


def test_an_older_fill_up_without_its_drive_is_found_by_walking_back_the_miles(tmp_path):
  from openpilot.starpilot.efficiency.compare import tank_comparison
  _drive(tmp_path, '20261101-080000-1', 'driver', 10, 0.25)
  _drive(tmp_path, '20261102-080000-1', 'chill', 10, 0.50)    # before the fill-up (the tank has had 20 mi)
  _drive(tmp_path, '20261110-080000-1', 'chill', 10, 0.20)
  _drive(tmp_path, '20261111-080000-1', 'chill', 10, 0.20)
  c = tank_comparison(tmp_path, _tank(20.0))
  assert c.comma_miles == pytest.approx(20) and c.comma_saving == pytest.approx(1 - 0.02 / 0.025)


def test_each_finished_tank_is_kept_and_shown_under_the_new_one(tmp_path):
  from openpilot.starpilot.efficiency.compare import load_tank_history, record_finished_tank, tank_headline
  _drive(tmp_path, '20261101-080000-1', 'driver', 10, 0.25)
  _drive(tmp_path, '20261110-080000-1', 'chill', 10, 0.20)
  ended = record_finished_tank(tmp_path, _tank(10.0, fill_drive='20261110-080000-1'), now=0)
  assert ended['ready'] and ended['comma_saving'] == pytest.approx(0.2)
  assert load_tank_history(tmp_path) == [ended]
  assert tank_headline(tmp_path, _tank(0.0, fill_drive='20261120-080000-1')) == \
         'this tank: collecting 0.0 of 5 mi\nlast tank: saved 20%'
  assert record_finished_tank(tmp_path, _tank(0.0, fill_drive='20261120-080000-1')) is None   # nothing driven: not kept


def test_the_recorder_starts_the_new_tank_at_the_drive_the_fill_up_was_seen_in(tmp_path):
  from openpilot.starpilot.efficiency.efficiencyd import Recorder
  from openpilot.starpilot.efficiency.hybrid import Cluster
  from openpilot.starpilot.efficiency.tank import load, save
  _drive(tmp_path, '20261101-080000-1', 'driver', 10, 0.25)
  _drive(tmp_path, '20261110-080000-1', 'chill', 10, 0.20)
  save(_tank(10.0, fill_drive='20261110-080000-1'), tmp_path / 'tank.json')
  rec = Recorder(1500.0, None, tmp_path)
  rec.observe_can(None, Cluster(avg_mpg=50.0, range_mi=520))   # range jumped from 380: recorded, not a fill
  assert rec.tank.fills_seen == 1
  rec.tank.last_level = 8.0
  for _ in range(15):
    rec.observe_obd({'connected': True, 'fuel_level': 94.0, 'fuel_g': 0.0, 'drive': 'x'})   # the gauge jumped: a fill-up
  assert rec.tank.fills_seen == 2 and rec._fill_pending and rec.tank.fill_drive is None
  rec.save()
  assert rec.tank.fill_drive == rec.drive_id and load(tmp_path / 'tank.json').fill_drive == rec.drive_id
  from openpilot.starpilot.efficiency.compare import load_tank_history
  assert load_tank_history(tmp_path)[-1]['comma_saving'] == pytest.approx(0.2)


# ---- 2026-11-25: the battery is settled per side over all its driving, and cold-engine driving is left out ----
def test_battery_charge_built_outside_the_match_still_counts():
  flat = ('45-60 mph', 'flat', 'straight', 'open road')
  down = ('45-60 mph', 'downhill', 'straight', 'open road')
  ctx = {flat + ('driver', 'eco'): t(10, 0.25), flat + ('chill', 'eco'): t(10, 0.25, soc=-20.0),
         down + ('chill', 'eco'): t(10, 0.05, soc=+20.0)}   # the comma refilled the battery on a hill the driver never drove
  c = compare(ctx)
  assert c.matched_miles == pytest.approx(10) and c.contexts == 1
  assert c.comma_saving == pytest.approx(0.0, abs=1e-9)   # per context it read as a drain; over its driving it is even
  assert c.fuel_saving == pytest.approx(0.0, abs=1e-9)


def test_battery_drain_over_all_driving_still_costs():
  flat = ('45-60 mph', 'flat', 'straight', 'open road')
  c = compare({flat + ('driver', 'eco'): t(10, 0.25), flat + ('chill', 'eco'): t(10, 0.25, soc=-20.0)})
  assert c.fuel_saving == pytest.approx(0.0, abs=1e-9) and c.comma_saving < 0


def _stretch_doc(t0, who, gal, coolant=None, soc=0.0):
  rec = {'t': t0, 'dur': 60.0, 'm': MILE, 'mode': who, 'ctx': ['45-60 mph', 'flat', 'straight', 'open road'],
         'obd_gal': gal, 'soc_d': soc, 'drive_mode': 'eco', 'prop_j': 1, 'regen_j': 0, 'fric_j': 0}
  if coolant is not None:
    rec['coolant'] = coolant
  return rec


def test_cold_stretches_by_coolant_and_by_time():
  from openpilot.starpilot.efficiency.store import COLD_START_S, cold_stretches
  doc = {'stretches': [_stretch_doc(0, 'driver', 0.03, 40), _stretch_doc(60, 'driver', 0.02, 70), _stretch_doc(120, 'chill', 0.02, 80)]}
  assert [s['t'] for s in cold_stretches(doc)] == [0]
  old = {'stretches': [_stretch_doc(100, 'driver', 0.03), _stretch_doc(100 + COLD_START_S, 'chill', 0.02)]}
  assert [s['t'] for s in cold_stretches(old)] == [100]   # no coolant kept: the first COLD_START_S of the drive


def test_stored_comparison_leaves_out_the_warm_up(tmp_path):
  import json
  (tmp_path / 'drives').mkdir()
  key = '45-60 mph|flat|straight|open road|'
  stretches = [_stretch_doc(i * 60, 'driver', 0.04, 30) for i in range(5)]               # warm-up: 25 mpg, charging
  stretches += [_stretch_doc(300 + i * 60, 'driver', 0.02, 80) for i in range(6)]        # warm: 50 mpg
  stretches += [_stretch_doc(700 + i * 60, 'chill', 0.02, 85) for i in range(6)]         # comma, warm: 50 mpg
  for s in stretches[:5]:
    s['soc_d'] = 4.0
  doc = {'version': 1, 'drive': 'd1', 'speed_factor': 1.0223, 'total': {'distance': 17 * MILE},
         'contexts': {key + 'driver|eco': {'distance': 11 * MILE, 'obd_distance': 11 * MILE, 'obd_fuel_gal': 0.32, 'obd_soc_delta': 20.0},
                      key + 'chill|eco': {'distance': 6 * MILE, 'obd_distance': 6 * MILE, 'obd_fuel_gal': 0.12}},
         'stretches': stretches}
  (tmp_path / 'drives' / 'd1.json').write_text(json.dumps(doc))
  c = stored_comparison(tmp_path)
  assert c.matched_miles == pytest.approx(6, rel=0.03)   # the warm miles only (on whatever speed scale the store uses)
  assert c.fuel_saving == pytest.approx(0.0, abs=1e-6) and c.comma_saving == pytest.approx(0.0, abs=1e-6)


def test_fills_that_never_happened_are_removed_and_the_real_tank_is_whole_again(tmp_path):
  # 2026-11-20..23: the range-jump detector logged four fills inside one real tank; the receipts say what was real
  import json
  from openpilot.starpilot.efficiency.compare import TANK_HISTORY, load_tank_history, repair_tank_history
  _drive(tmp_path, '20261110-080000-1', 'driver', 12, 0.30)     # the driver's usual driving, before this tank
  for day in (17, 19, 21, 22):
    _drive(tmp_path, f'202611{day}-080000-1', 'chill', 12, 0.25)
  _drive(tmp_path, '20261124-080000-1', 'chill', 12, 0.25)      # the next tank
  (tmp_path / 'pump_fills.json').write_text(json.dumps([
    {'filled_drive': '20261123-123558-8252', 'since_drive': '20261116-123954-1907', 'pump_gal': 8.757, 'at': '2026-11-23 17:39'}]))
  fake = [{'ended': f'2026-11-{d}', 'fill_drive': None, 'tank_miles': 10.0, 'comma_miles': 6.0, 'matched_miles': 6.0,
           'ready': True, 'comma_saving': -0.3} for d in ('20 16:52', '21 12:04', '21 13:54', '23 05:35')]
  real = {'ended': '2026-11-23 12:35', 'fill_drive': '20261123-054314-2396', 'tank_miles': 12.0, 'comma_miles': 12.0,
          'matched_miles': 12.0, 'ready': True, 'comma_saving': 0.1}
  older = {'ended': '2026-11-16 12:39', 'fill_drive': None, 'tank_miles': 350.0, 'comma_miles': 100.0, 'matched_miles': 40.0,
           'ready': True, 'comma_saving': 0.05}
  (tmp_path / TANK_HISTORY).write_text(json.dumps([older] + fake + [real]))
  did = repair_tank_history(tmp_path)
  assert sum('never happened' in line for line in did) == 4
  history = load_tank_history(tmp_path)
  assert [e['ended'] for e in history] == ['2026-11-16 12:39', '2026-11-23 12:35']
  assert history[0] == older                                      # the fill that began the tank is not touched
  assert history[1]['fill_drive'] == '20261116-123954-1907' and history[1]['tank_miles'] == 48.0
  assert history[1]['comma_miles'] == 48.0 and history[1]['pump_gal'] == 8.757
  assert repair_tank_history(tmp_path) == []                      # and running it again changes nothing
