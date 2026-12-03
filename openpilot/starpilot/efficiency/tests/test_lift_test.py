"""The lift test (2026-12-03): the learner's highway glides are drawn lift or no lift and every cycle is measured.

The driver: "I wanted it to test the lift off and see if that'd help put the car in EV before gliding."
"""
import json
import random
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.efficiency import lift_test as lt

MPH = lt.MPH
DT = 0.05


def run(rec, t, seconds, *, coasting, engine_on=True, v=28.0, fuel=0.0, fuel_rate=0.0, soc=50.0, active=True):
  """Steps the recorder through a stretch; returns (time, fuel, the records that finished in it)."""
  done = []
  for _ in range(round(seconds / DT)):
    t += DT
    fuel += fuel_rate * DT
    r = rec.step(t, active=active, coasting=coasting, band_mps=3.5 * MPH, v_ego=v, engine_on=engine_on, fuel_g=fuel,
                 soc=soc, wall=1000.0 + t)
    if r is not None:
      done.append(r)
  return t, fuel, done


def cycle(rec, t, fuel, *, stop_after=4.0, glide=12.0, pulse=10.0, pulse_rate=2.0, soc=(50.0, 50.0)):
  """One glide (the engine stops after stop_after seconds, or never with None) and the pulse back up."""
  on_s = glide if stop_after is None else stop_after
  t, fuel, a = run(rec, t, on_s, coasting=True, engine_on=True, v=29.0, fuel=fuel, fuel_rate=0.4, soc=soc[0])
  t, fuel, b = run(rec, t, glide - on_s, coasting=True, engine_on=False, v=27.6, fuel=fuel, soc=soc[0])
  t, fuel, c = run(rec, t, pulse, coasting=False, engine_on=True, v=28.5, fuel=fuel, fuel_rate=pulse_rate, soc=soc[1])
  return t, fuel, a + b + c


def test_each_glide_is_drawn_lift_or_no_lift_in_shuffled_blocks_and_the_side_holds_through_the_glide():
  rec = lt.Recorder(rng=random.Random(3))
  t, fuel, sides, records = 0.0, 0.0, [], []
  for _ in range(40):
    side = rec.lift
    t, fuel, done = run(rec, t, 12.0, coasting=True, fuel=fuel)
    assert rec.lift is side   # never changes inside a glide
    sides.append(side)
    t, fuel, more = run(rec, t, 8.0, coasting=False, fuel=fuel)
    records += done + more
  assert sides.count(True) == 20 and sides.count(False) == 20   # half and half
  assert all(sides[i] != sides[i + 1] for i in range(0, 40, 2))   # every block of two holds one of each
  assert any(sides[i] == sides[i + 1] for i in range(1, 39, 2))   # shuffled: neither side always follows the other
  assert [r['lift'] for r in records] == sides[:39]   # each record carries the side its glide was driven with


def test_the_better_side_gets_three_glides_in_four_and_the_other_keeps_being_tested():
  for share, lifts in ((lt.WINNER_SHARE, 30), (1.0 - lt.WINNER_SHARE, 10)):
    rec = lt.Recorder(share, rng=random.Random(5))
    sides, t = [], 0.0
    for _ in range(40):
      sides.append(rec.lift)
      t, _, _ = run(rec, t, 12.0, coasting=True)
      t, _, _ = run(rec, t, 8.0, coasting=False)
    assert sides.count(True) == lifts


def test_a_cycle_records_when_the_engine_stopped_the_electric_seconds_and_the_fuel_to_the_next_glide():
  rec = lt.Recorder(rng=random.Random(1))
  side = rec.lift
  t, fuel, done = cycle(rec, 0.0, 0.0, soc=(50.0, 49.5))
  assert done == []   # written when the next glide begins: that is where the cycle ends
  t, fuel, done = run(rec, t, 1.0, coasting=True, fuel=fuel, soc=49.5)
  r, = done
  assert r['lift'] is side and r['on0'] is True and r['read'] is True
  assert r['off_s'] == pytest.approx(4.0, abs=0.11) and r['ev_s'] == pytest.approx(8.0, abs=0.11)
  assert r['off_v'] == pytest.approx(27.6 / MPH, abs=0.1)   # where the engine stopped: the band counts from here
  assert r['glide_s'] == pytest.approx(12.0, abs=0.11) and r['cycle_s'] == pytest.approx(22.0, abs=0.11)
  assert r['band'] == 3.5 and r['v0'] == pytest.approx(29.0 / MPH, abs=0.1) and r['v1'] == pytest.approx(27.6 / MPH, abs=0.1)
  assert r['fuel_g'] == pytest.approx(4.0 * 0.4 + 10.0 * 2.0, abs=0.2) and r['soc_d'] == -0.5
  assert r['m'] == pytest.approx(4 * 29.0 + 8 * 27.6 + 10 * 28.5, abs=3.0)


def test_an_engine_that_never_stops_is_recorded_as_such():
  rec = lt.Recorder(rng=random.Random(1))
  t, fuel, _ = cycle(rec, 0.0, 0.0, stop_after=None)
  _, _, (r,) = run(rec, t, 1.0, coasting=True, fuel=fuel)
  assert r['off_s'] is None and r['ev_s'] == 0.0 and r['on0'] is True


def test_a_glide_cut_short_is_not_written_and_a_turn_that_ends_in_the_pulse_keeps_the_glide_without_the_fuel():
  rec = lt.Recorder(rng=random.Random(1))
  t, fuel, done = run(rec, 0.0, 5.0, coasting=True)
  t, fuel, more = run(rec, t, 1.0, coasting=False, active=False)   # a car ahead, the pedal, the turn over
  assert done + more == [] and rec.cycle is None
  t, fuel, _ = run(rec, t, 12.0, coasting=True, engine_on=False, v=27.6)
  t, fuel, _ = run(rec, t, 3.0, coasting=False)
  _, _, (r,) = run(rec, t, 1.0, coasting=False, active=False)
  assert r['glide_s'] == pytest.approx(12.0, abs=0.11) and 'fuel_g' not in r and 'cycle_s' not in r


def test_without_the_bluedriver_the_glide_is_marked_unread_and_its_fuel_is_left_out():
  rec = lt.Recorder(rng=random.Random(1))
  t, fuel, _ = run(rec, 0.0, 12.0, coasting=True, engine_on=None)
  t, fuel, _ = run(rec, t, 8.0, coasting=False, engine_on=None)
  _, _, (r,) = run(rec, t, 1.0, coasting=True, engine_on=None)
  assert r['read'] is False and r['on0'] is None and 'fuel_g' not in r
  assert lt.side_summary([r], r['lift'])['glides'] == 0   # says nothing about the engine


def records(n, lift, *, stop_after, fuel_g, glide=12.0, soc_d=0.0, seed=0):
  rng = random.Random(seed)   # the same scatter on both sides: the difference between them is the one given
  return [{'t': 1.0 * i, 'lift': lift, 'band': 3.5, 'v0': 65.0, 'v1': 62.0, 'glide_s': glide, 'on0': True,
           'off_s': stop_after, 'ev_s': 0.0 if stop_after is None else glide - stop_after, 'read': True, 'cycle_s': 25.0,
           'm': 700.0, 'fuel_g': fuel_g * (1.0 + rng.uniform(-0.15, 0.15)), 'soc_d': soc_d} for i in range(n)]


def test_the_summary_answers_whether_the_lift_puts_the_car_in_ev():
  data = (records(12, True, stop_after=3.0, fuel_g=20.0) + records(4, True, stop_after=None, fuel_g=24.0) +
          records(4, False, stop_after=9.0, fuel_g=24.0) + records(12, False, stop_after=None, fuel_g=26.0))
  lift, feather = lt.side_summary(data, True), lt.side_summary(data, False)
  assert (lift['glides'], lift['stopped'], lift['median_off_s']) == (16, 12, 3.0)
  assert (feather['glides'], feather['stopped'], feather['median_off_s']) == (16, 4, 9.0)
  assert lift['ev_share'] == pytest.approx(12 * 9.0 / (16 * 12.0)) and feather['ev_share'] == pytest.approx(4 * 3.0 / (16 * 12.0))
  text = lt.describe(data)
  assert '  lift: engine stopped in 12 of 16 glides (median 3.0 s in, then 9 s electric)' in text
  assert '  no lift: engine stopped in 4 of 16 glides (median 9.0 s in, then 3 s electric)' in text and 'still testing' in text


def test_the_result_is_used_only_with_enough_whole_cycles_a_clear_gain_and_confidence():
  few = records(lt.MIN_CYCLES - 1, True, stop_after=3.0, fuel_g=18.0) + records(40, False, stop_after=None, fuel_g=24.0)
  assert lt.verdict(few)['result'] == 'testing' and lt.lift_share(few) == 0.5
  wins = records(30, True, stop_after=3.0, fuel_g=20.0) + records(30, False, stop_after=None, fuel_g=24.0)
  v = lt.verdict(wins)
  assert v['result'] == 'lift' and v['gain'] == pytest.approx(1 - 20 / 24, abs=0.04) and v['sure'] > 0.99
  assert lt.lift_share(wins) == lt.WINNER_SHARE and 'the lift wins' in lt.describe(wins)
  loses = records(30, True, stop_after=3.0, fuel_g=24.0) + records(30, False, stop_after=None, fuel_g=20.0)
  assert lt.verdict(loses)['result'] == 'feather' and lt.lift_share(loses) == 1.0 - lt.WINNER_SHARE
  close = records(30, True, stop_after=3.0, fuel_g=23.8) + records(30, False, stop_after=None, fuel_g=24.0)
  assert lt.verdict(close)['result'] == 'testing' and lt.lift_share(close) == 0.5   # under 3 %: not a result
  same = records(70, True, stop_after=3.0, fuel_g=24.0) + records(70, False, stop_after=None, fuel_g=24.0)
  assert lt.verdict(same)['result'] == 'no difference' and lt.lift_share(same) == 0.5


def test_charge_put_in_the_battery_counts_as_fuel_banked():
  # the lift regenerates: the same grams with half a point more charge each cycle is the cheaper cycle
  data = (records(30, True, stop_after=3.0, fuel_g=24.0, soc_d=0.5) + records(30, False, stop_after=None, fuel_g=24.0))
  v = lt.verdict(data)
  assert v['gain'] == pytest.approx(0.5 * lt.GRAMS_PER_SOC_POINT / 24.0, abs=0.02) and v['result'] == 'lift'
  assert lt.GRAMS_PER_SOC_POINT == pytest.approx(3.37, abs=0.05)


def test_glides_that_did_not_run_their_course_stay_out_of_the_result():
  short = [{**r, 'v1': 64.5} for r in records(30, True, stop_after=None, fuel_g=40.0)]   # ended on a car ahead
  data = short + records(30, True, stop_after=3.0, fuel_g=20.0) + records(30, False, stop_after=None, fuel_g=24.0)
  v = lt.verdict(data)
  assert v['lift']['glides'] == 30 and v['lift']['cycles'] == 30 and v['result'] == 'lift'


def test_the_file_takes_a_line_per_cycle_skips_torn_lines_and_is_cut_back_to_the_newest(tmp_path):
  path = tmp_path / 'efficiency' / lt.FILE
  rows = records(3, True, stop_after=3.0, fuel_g=20.0)
  for r in rows:
    lt.append(path, r)
  with open(path, 'a') as f:
    f.write('{"lift": tr')   # the power went mid-line
  assert lt.load(path) == rows
  assert lt.load(tmp_path / 'missing.jsonl') == [] and 'lift: no glides yet' in lt.describe([])
  big = records(8000, False, stop_after=None, fuel_g=24.0)
  path.write_text(''.join(json.dumps(r) + '\n' for r in big))
  assert path.stat().st_size > 2 * lt.TRIM_BYTES
  lt.append(path, rows[0])
  kept = lt.load(path)
  assert path.stat().st_size < lt.TRIM_BYTES and len(kept) == lt.KEEP_RECORDS and kept[-1] == rows[0]


def test_the_host_draws_the_glides_of_every_speed_group_and_writes_each_cycle_down(tmp_path):
  from openpilot.starpilot.background_io import SAVER
  from openpilot.starpilot.efficiency.experiment import Plan
  from openpilot.starpilot.efficiency.experiment_host import ExperimentHost
  (tmp_path / 'experiment.json').write_text(json.dumps({'mode': 'on', 'engine': 'dials'}))
  # the file so far: in town the lift has won, the highway is still open
  (tmp_path / lt.FILE).write_text(''.join(json.dumps({**r, 'ctx': '30-45'}) + '\n' for r in
                                          records(30, True, stop_after=2.0, fuel_g=20.0) +
                                          records(30, False, stop_after=None, fuel_g=24.0)))
  host = ExperimentHost(root=tmp_path, status_path=tmp_path / 'status.json')
  host._new_drive(1)
  host.car_engine_path = tmp_path / 'no_car_signal.json'
  owner = NS(pulse_glide=False, change_reason='start', tuning=None, coasting=False, engine_on=None)
  highway = Plan(pulse_glide=True, pulse_glide_tuning=(3.5 * MPH, 1.0, 0.0, '60+'))
  town = Plan(pulse_glide=True, pulse_glide_tuning=(2.0 * MPH, 1.0, 0.0, '30-45'))
  host.soc, host.fuel_g, t, lifted = 50.0, 0.0, 0.0, []

  def drive(seconds, coasting, engine_on, v, rate=0.0, plan=highway):
    nonlocal t
    for _ in range(round(seconds / DT)):
      t += DT
      host.fuel_g += rate * DT
      host.engine_on = engine_on
      host._apply_pulse_glide(plan, owner, t)
      owner.coasting = coasting
      host._lift_test_step(t, owner, v)

  drive(0.5, False, True, 28.9, 2.0)
  host.lift_tests['60+'].rng = random.Random(2)
  for _ in range(6):
    drive(0.5, False, True, 28.9, 2.0)
    lifted.append(owner.tuning.lift)
    assert owner.tuning.lift is host.lift_tests['60+'].lift and owner.engine_on is True
    assert owner.tuning.anchor   # on the highway every glide counts its band from EV
    drive(4.0, True, True, 29.0, 0.4)
    assert owner.tuning.lift is lifted[-1]
    drive(8.0, True, False, 27.6)
    drive(9.5, False, True, 28.5, 2.0)
  assert True in lifted and False in lifted
  assert host.lift_tests['60+'].share == 0.5
  # in town the same test runs by itself: there the lift has won, so three glides in four lift, and only a lifting
  # glide counts its band from EV (the plain one is the glide the driver knows)
  town_sides = []
  for _ in range(8):
    drive(0.5, False, True, 17.8, 1.0, plan=town)
    town_sides.append(owner.tuning.lift)
    assert owner.tuning.anchor is owner.tuning.lift
    drive(3.0, True, True, 18.0, 0.2, plan=town)
    drive(8.0, True, False, 17.4, plan=town)
    drive(6.0, False, True, 17.7, 1.0, plan=town)
  assert host.lift_tests['30-45'].share == lt.WINNER_SHARE and town_sides.count(True) == 6
  assert SAVER.flush()
  written = lt.load(tmp_path / lt.FILE)[60:]
  mine = [r for r in written if r['ctx'] == '60+']
  # the sixth highway cycle ended when the town took over, not in a next glide: its glide is kept, its fuel is not
  assert [r['lift'] for r in mine] == lifted and all('fuel_g' in r for r in mine[:5]) and 'fuel_g' not in mine[5]
  assert all(r['off_s'] == pytest.approx(4.0, abs=0.2) and r['src'] == 'obd' for r in mine)
  assert [r['lift'] for r in written if r['ctx'] == '30-45'] == town_sides[:7]
  text = lt.describe(lt.load(tmp_path / lt.FILE))
  assert text.index('30-45 mph') < text.index('60+ mph') and 'the lift wins: three glides in four lift' in text
  # a plan without a speed group (the fixed variants) never lifts and is not measured
  drive(0.5, False, True, 22.0, plan=Plan(pulse_glide=True, pulse_glide_tuning=(3.0 * MPH, 1.0, 0.0)))
  assert owner.tuning.lift is False and owner.tuning.anchor is False
  assert all(r.cycle is None for r in host.lift_tests.values())
