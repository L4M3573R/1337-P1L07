"""Self-tuning fuel dials: settings that move on their own toward what saves fuel, inside the driver's limits."""
from itertools import pairwise
import random

import pytest

from openpilot.starpilot.efficiency import dials as dl
from openpilot.starpilot.efficiency import experiment_learn as el
from openpilot.starpilot.efficiency.experiment import DialExperimenter, Frame, normal_accel
from openpilot.starpilot.efficiency.tests.test_experiment_learn import runs, tagged

MPH = dl.MPH


# ---------- settings ----------
def test_every_situation_starts_at_normal_driving_and_round_trips():
  for category in dl.DIALS:
    start = dl.start_values(category)
    v = dl.encode(category, start)
    assert dl.decode(category, v) == start
    assert not dl.costs_time(category, start)   # normal driving costs no time
    assert dl.effect(category, start, v_ego=25.0, v_target=25.0, normal=0.8, below_target_mps=0.0) in (
      dl.Effect(), dl.Effect(pulse_glide_off=True))   # and changes nothing (Pulse and Glide simply stays off)


def test_old_named_variants_and_out_of_range_values_are_not_dial_settings():
  assert dl.decode('cruise', 'under4') is None
  assert dl.decode('cruise', 'u4.00') is None          # the driver's limit: 2 mph under at most
  assert dl.decode('hold', 'd1.00') is None            # every dial must be written
  assert dl.decode('pulse_glide', 'b6.0p1.00g0.00') is None   # Pulse and Glide band never over 5 mph


def test_the_driver_limits_are_the_dial_ranges():
  assert dl.DIALS['cruise'][0].high == 2.0 and dl.DIALS['uphill'][0].high == 2.0
  assert {d.key: d.high for d in dl.DIALS['hold']}['d'] == 2.0
  assert dl.DIALS['downhill'][0].high == 3.0
  assert {d.key: d.high for d in dl.DIALS['pulse_glide']}['b'] == 5.0


def test_probes_move_one_dial_one_step_and_stay_in_range():
  sit = dl.new_situation('hold')
  probes = {v: (k, d) for v, k, d in sit.probes('hold')}
  assert probes == {'d1.00k1.00': ('d', 1), 'd0.00k0.75': ('k', -1)}   # d cannot go under 0, k not over 1


# ---------- what each setting does ----------
def test_steady_driving_lets_the_speed_dip_then_climbs_back_gently():
  v = {'d': 1.0, 'k': 0.5}
  within = dl.effect('hold', v, v_ego=0.0, v_target=0.0, normal=0.8, below_target_mps=0.5 * MPH)
  assert within.accel_max == 0.0   # off the throttle until the dip allowance is used
  past = dl.effect('hold', v, v_ego=0.0, v_target=0.0, normal=0.8, below_target_mps=1.5 * MPH)
  assert past.accel_max == pytest.approx(0.4)   # then back up at half the normal rate


def test_acceleration_eases_off_before_the_set_speed():
  v = {'a': 1.0, 'e': 4.0}
  far = dl.effect('accelerate', v, v_ego=20, v_target=25, normal=0.8, below_target_mps=10 * MPH)
  near = dl.effect('accelerate', v, v_ego=24, v_target=25, normal=0.8, below_target_mps=1 * MPH)
  assert far.accel_max is None and near.accel_max < 0.8 * 0.6


def test_pulse_and_glide_band_pulse_and_glide_regen_are_each_a_dial():
  off = dl.effect('pulse_glide', {'b': 0.0, 'p': 1.0, 'g': 0.0}, v_ego=20, v_target=20, normal=0.6, below_target_mps=0)
  assert off.pulse_glide_off and off.pulse_glide is None
  on = dl.effect('pulse_glide', {'b': 3.0, 'p': 1.2, 'g': 0.2}, v_ego=20, v_target=20, normal=0.6, below_target_mps=0)
  assert on.pulse_glide == pytest.approx((3.0 * MPH, 1.2, 0.2))


def test_the_pulse_and_glide_owner_uses_the_learned_band_pulse_and_regen():
  from openpilot.starpilot.controllers.coast import CoastOwner, PulseGlideTuning, glide_accel, pulse_accel
  def first(tuning, speed):
    owner = CoastOwner()
    owner.pulse_glide, owner.tuning = True, tuning
    return owner.sample(admitted=True, active=True, gas=False, brake=False, speed_mps=speed, target_mps=20.0,
                        delta_mps=2.0, pitch=0.0, lead_relevant=False, stop_context=False)
  plain = first(None, 18.5)
  strong = first(PulseGlideTuning(2.0, 1.3, 0.0), 18.5)
  assert plain.pulsing and plain.accel_target == pytest.approx(pulse_accel(18.5))
  assert strong.accel_target == pytest.approx(min(1.3 * pulse_accel(18.5), 1.5 * 1.5))
  regen = first(PulseGlideTuning(2.0, 1.0, 0.3), 19.95)   # at the top of the band: gliding
  assert regen.pulse_coasting and regen.accel_target == pytest.approx(min(glide_accel(19.95, 0.0) - 0.3, 0.05))


def test_time_counts_for_slower_settings_only():
  slow = dl.episode_time_s('launch', {'a': 0.5}, v_ego=0.0, v_target=8.0, normal_at=normal_accel)
  assert slow > 0 and dl.episode_time_s('launch', {'a': 1.0}, v_ego=0.0, v_target=8.0, normal_at=normal_accel) == 0
  assert dl.ongoing_time_s('cruise', {'u': 2.0}, 27.0, 1.0) > 0
  assert dl.ongoing_time_s('cruise', {'u': 0.0}, 27.0, 1.0) == 0


# ---------- the experimenter ----------
def test_half_the_episodes_drive_the_center_and_half_probe_it():
  exp = DialExperimenter(rng=random.Random(3))
  draws = [exp.draw('cruise', '60+') for _ in range(2000)]
  assert 0.45 < draws.count('u0.00') / len(draws) < 0.55
  assert set(draws) == {'u0.00', 'u1.00'}


def test_out_of_minutes_it_only_draws_settings_that_cost_none():
  exp = DialExperimenter(rng=random.Random(4), state={'cruise|60+': dl.Situation({'u': 1.0}, {'u': 1.0}, 0.5)})
  exp.spent_s = 1e6
  draws = {exp.draw('cruise', '60+') for _ in range(200)}
  assert draws == {'u0.00'}   # the 1 mph center and the 2 mph probe both cost time: normal driving instead


def test_a_slower_setting_the_driver_pressed_through_is_counted_and_then_left_out():
  exp = DialExperimenter(rng=random.Random(5))
  exp.rng.random = lambda: 0.99   # always probe
  exp.cruise_turn = 1             # the cruise-speed experiment (Pulse and Glide comes first in the rotation)
  frames = [Frame(t * 0.1, 27.0, 27.0, True) for t in range(30)]
  for f in frames:
    exp.sample(f)
  assert exp.episode is not None and exp.episode.variant == 'u1.00'
  exp.sample(Frame(3.1, 27.0, 27.0, True, gas=True))
  assert exp.vetoes['cruise|60+|u1.00'] == el.VETO_LIMIT   # one press: too slow there, never offered again


def test_one_gas_press_on_the_center_steps_it_faster_for_the_rest_of_the_drive():
  # The driver, 2026-11-17: a gas press on a too-gentle setting means try a slightly faster one.
  exp = DialExperimenter(rng=random.Random(5), state={'cruise|60+': dl.Situation({'u': 1.0}, {'u': 0.5})})
  exp.rng.random = lambda: 0.0    # always drive the center
  exp.cruise_turn = 1
  for t in range(30):
    exp.sample(Frame(t * 0.1, 27.0, 27.0, True))
  assert exp.episode is not None and exp.episode.variant == 'u1.00'
  exp.sample(Frame(3.1, 27.0, 27.0, True, gas=True))
  assert exp.state['cruise|60+'].center == {'u': 0.5}
  assert exp.draw('cruise', '60+') == 'u0.50'


def test_a_dial_episode_shapes_the_plan_and_tags_the_ledger():
  exp = DialExperimenter(rng=random.Random(6), state={'cruise|60+': dl.Situation({'u': 2.0}, {'u': 1.0})})
  exp.rng.random = lambda: 0.0   # the center
  exp.cruise_turn = 1
  plans = [exp.sample(Frame(t * 0.05, 27.0, 27.0, True)) for t in range(400)]
  assert plans[-1].tag == 'cruise|60+|u2.00'
  assert plans[-1].speed_ceiling_mps == pytest.approx(27.0 - 2.0 * MPH, abs=0.05)   # ramped in, 2 mph under
  assert exp.spent_s > 0


# ---------- the judge ----------
def _data(rng, center, probes, *, category='cruise', context='60+', n=30, base=0.040, spm=55.0, drives=5):
  out = []   # a dial only moves on several drives' evidence (DIAL_MIN_DRIVES)
  for _ in range(drives):
    drive = tagged(f'{category}|{context}|{center}', runs(rng, n // drives, base, seconds_per_mile=spm))
    for variant, (gal, sec) in probes.items():
      drive += tagged(f'{category}|{context}|{variant}', runs(rng, n // drives, gal, seconds_per_mile=sec))
    out.append(drive)
  return el.samples(out)


def test_a_probe_that_saves_fuel_becomes_the_new_center():
  data = _data(random.Random(10), 'u0.00', {'u1.00': (0.036, 55.6)})
  state, report = el.judge_dials(data, {}, {}, situation_miles_per_hour={'cruise|60+': 40.0})
  assert state['cruise|60+'].center == {'u': 1.0} and state['cruise|60+'].moves == 1
  assert state['cruise|60+'].cost_min_per_100mi > 0 and 'moved to u1.00' in report['cruise|60+']['status']


def test_both_sides_losing_halves_the_step_so_it_closes_in():
  sit = dl.Situation({'u': 1.0}, {'u': 1.0})
  data = _data(random.Random(11), 'u1.00', {'u2.00': (0.0405, 56.0), 'u0.00': (0.0402, 55.0)})
  state, _ = el.judge_dials(data, {'cruise|60+': sit}, {})
  assert state['cruise|60+'].center == {'u': 1.0} and state['cruise|60+'].step['u'] == 0.5


def test_a_move_that_costs_time_waits_when_the_budget_is_used():
  data = _data(random.Random(12), 'u0.00', {'u1.00': (0.036, 57.0)})
  busy = {'uphill|60+': dl.Situation({'s': 2.0}, {'s': 1.0}, cost_min_per_100mi=10.0)}
  state, report = el.judge_dials(data, busy, {}, situation_miles_per_hour={'cruise|60+': 40.0, 'uphill|60+': 40.0},
                                 budget_min_per_hr=4.0)
  assert state.get('cruise|60+') is None or state['cruise|60+'].center == {'u': 0.0}
  assert 'budget is used' in report['cruise|60+']['status']


def test_a_free_saving_is_always_taken():
  data = _data(random.Random(13), 'b0.0p1.00g0.00', {'b2.0p1.00g0.00': (0.035, 55.0)}, category='pulse_glide',
               context='45-60')
  state, _ = el.judge_dials(data, {}, {}, budget_min_per_hr=0.0)
  assert state['pulse_glide|45-60'].center['b'] == 2.0


def test_a_center_the_driver_keeps_pressing_through_steps_back_toward_normal():
  sit = dl.Situation({'u': 2.0}, {'u': 1.0})
  state, report = el.judge_dials({}, {'cruise|60+': sit}, {'cruise|60+|u2.00': 2})
  assert state['cruise|60+'].center == {'u': 1.0} and 'vetoed' in report['cruise|60+']['status']


def test_the_state_survives_the_file_and_a_new_epoch_starts_over(tmp_path):
  path = tmp_path / 'experiments.json'
  import json
  sit = dl.Situation({'d': 1.0, 'k': 0.75}, {'d': 0.5, 'k': 0.25}, 0.4, 2)
  path.write_text(json.dumps({'dials': dl.state_doc({'hold|all': sit, 'hold|60+': sit})}))
  loaded = dl.load_state(path)
  assert loaded['hold|all'].center == sit.center and loaded['hold|all'].step == sit.step and loaded['hold|all'].moves == 2
  assert 'hold|60+' not in loaded   # a per-band state from before the pooling
  path.write_text(json.dumps({'dials': {'_epoch': 0, 'hold|all': sit.as_doc()}}))
  assert dl.load_state(path) == {}


# ---------- engines ----------
def test_the_dials_start_in_shadow_and_only_drive_when_switched_on(tmp_path):
  import json
  assert el.engine(tmp_path) == 'shadow'
  (tmp_path / 'experiment.json').write_text(json.dumps({'mode': 'on', 'engine': 'dials'}))
  assert el.engine(tmp_path) == 'dials'


def test_in_shadow_the_fixed_variants_drive_and_the_dials_never_touch_the_plan(tmp_path):
  from openpilot.starpilot.efficiency.experiment_host import ExperimentHost
  host = ExperimentHost(root=tmp_path, status_path=tmp_path / 'status.json')
  host._new_drive(1)
  assert type(host.exp).__name__ == 'Experimenter' and isinstance(host.shadow, DialExperimenter)
  import json
  (tmp_path / 'experiment.json').write_text(json.dumps({'engine': 'dials'}))
  host._new_drive(2)
  assert isinstance(host.exp, DialExperimenter) and host.shadow is None


def test_the_dials_also_find_out_whether_pulse_and_glide_pays_on_the_highway():
  exp = DialExperimenter(rng=random.Random(7))
  exp.cruise_turn = 0
  assert exp._enter(Frame(0.0, 29.0, 29.0, True, grade=0.0)) == ('pulse_glide', '60+')
  from openpilot.starpilot.efficiency.experiment import Experimenter
  assert Experimenter()._enter(Frame(0.0, 29.0, 29.0, True, grade=0.0)) != ('pulse_glide', '60+')


# ---------- a glide has to outlast the engine (2026-12-03) ----------
# The learner had halved the highway band from 2 mph to 1 and drove it at a set 65: 34 glides of 1.3 s in three
# minutes, the engine running through every one. The driver: "at the end of those glides it would touch EV then
# immediately pulse out of it", and "it's only for this speed band, I can't speak on others".
def test_a_band_that_stays_above_the_feather_cut_off_glides_for_seconds_and_one_that_reaches_under_it_for_far_longer():
  from openpilot.starpilot.controllers.coast import ENGINE_STOP_S, MIN_GLIDE_S, glide_pays, glide_seconds
  assert glide_seconds(64.5 * dl.MPH, 1.0 * dl.MPH) == pytest.approx(1.7, abs=0.3)   # the probe that was driven
  assert not glide_pays(64.5 * dl.MPH, 1.0 * dl.MPH) and not glide_pays(75.0 * dl.MPH, 5.0 * dl.MPH)
  assert glide_pays(65.0 * dl.MPH, 3.5 * dl.MPH) and not glide_pays(65.0 * dl.MPH, 3.0 * dl.MPH)
  # the lift loses speed faster than the feather it replaces, so the same band is a shorter glide with it
  assert glide_seconds(62.0 * dl.MPH, 3.0 * dl.MPH, 0.0, ENGINE_STOP_S) < glide_seconds(62.0 * dl.MPH, 3.0 * dl.MPH) - 10
  assert glide_seconds(65.0 * dl.MPH, 3.5 * dl.MPH, 0.2, ENGINE_STOP_S) < MIN_GLIDE_S   # extra regen ends it sooner
  assert glide_seconds(65.0 * dl.MPH, 0.0) == 0.0 and glide_seconds(float('nan'), 1.0) == 0.0
  # the highway situation asks the glide for the lift
  exp = DialExperimenter(rng=random.Random(1), state={'pulse_glide|60+': dl.Situation({'b': 3.5, 'p': 1.0, 'g': 0.0},
                                                                                     {'b': 1.0, 'p': 0.2, 'g': 0.2})})
  exp.rng.random = lambda: 0.0   # the center
  exp.cruise_turn = 0
  for i in range(40):
    plan = exp.sample(Frame(i * 0.05, 29.0, 29.0, True, grade=0.0))
  assert plan.tag == 'pulse_glide|60+|b3.5p1.00g0.00' and plan.pulse_glide_tuning == (3.5 * dl.MPH, 1.0, 0.0, '60+')
  # its band counts from where the engine stopped, so the glide can run to 5 mph under the set speed: the driver's
  # minutes are charged by the speed actually driven, not by half the band
  before = exp.spent_s
  exp.sample(Frame(40 * 0.05, 27.0, 29.0, True, grade=0.0))
  assert exp.spent_s - before == pytest.approx(0.05 * (29.0 / 27.0 - 1.0))
  before = exp.spent_s
  exp.sample(Frame(41 * 0.05, 29.0, 29.0, True, grade=0.0))
  assert exp.spent_s == before   # at the set speed it costs nothing


def test_on_the_highway_the_band_probe_from_off_is_the_first_band_whose_glide_pays_and_it_never_goes_under_it():
  assert dl.first_band_mph('60+') == 3.5
  assert dl.new_situation('pulse_glide').probes('pulse_glide', '60+') == [('b3.5p1.00g0.00', 'b', 1)]
  # the stored highway state of 2026-12-02 (step halved to 1 mph) no longer asks for a 1 mph band
  halved = dl.Situation({'b': 0.0, 'p': 1.0, 'g': 0.0}, {'b': 1.0, 'p': 0.2, 'g': 0.2})
  assert halved.probes('pulse_glide', '60+') == [('b3.5p1.00g0.00', 'b', 1)]
  on = dl.Situation({'b': 3.5, 'p': 1.0, 'g': 0.0}, {'b': 1.0, 'p': 0.2, 'g': 0.2})
  bands = {v for v, k, _ in on.probes('pulse_glide', '60+') if k == 'b'}
  assert bands == {'b4.5p1.00g0.00', 'b0.0p1.00g0.00'}   # one step down from the first band is off


def test_the_slower_situations_search_their_band_as_before():
  for context in ('25-30', '30-45', '45-60'):
    assert dl.first_band_mph(context) is None
    assert dl.new_situation('pulse_glide').probes('pulse_glide', context) == dl.new_situation('pulse_glide').probes('pulse_glide')
    assert dl.pulse_glide_band_allowed(context, {'b': 1.0, 'p': 1.0, 'g': 0.0})
  exp = DialExperimenter(rng=random.Random(3))
  exp.state['pulse_glide|30-45'] = dl.Situation({'b': 1.0, 'p': 1.0, 'g': 0.0}, {'b': 1.0, 'p': 0.2, 'g': 0.2})
  exp.frame = Frame(0.0, 18.0, 18.0, True, grade=0.0)
  assert 'b1.0p1.00g0.00' in {exp.draw('pulse_glide', '30-45') for _ in range(40)}


def test_a_short_band_measured_before_cannot_become_the_center():
  # 1 mph and the half-mph "band" (off under another name) both read as big savings in the stored highway drives
  data = _data(random.Random(21), 'b0.0p1.00g0.00', {'b1.0p1.00g0.00': (0.034, 55.0), 'b0.5p1.00g0.00': (0.034, 55.0)},
               category='pulse_glide', context='60+')
  state, report = el.judge_dials(data, {'pulse_glide|60+': dl.Situation({'b': 0.0, 'p': 1.0, 'g': 0.0},
                                                                        {'b': 1.0, 'p': 0.2, 'g': 0.2})}, {})
  assert state['pulse_glide|60+'].center['b'] == 0.0
  assert set(report['pulse_glide|60+']['probes']) == {'b3.5p1.00g0.00'}


def test_pulse_and_glide_takes_no_turn_at_a_set_speed_where_no_glide_can_outlast_the_engine():
  exp = DialExperimenter(rng=random.Random(7))
  exp.cruise_turn = 0
  assert exp._enter(Frame(0.0, 33.5, 33.5, True, grade=0.0)) != ('pulse_glide', '60+')   # set 75: 5 mph is a 7 s glide
  exp.cruise_turn = 0
  assert exp._enter(Frame(0.0, 30.0, 30.0, True, grade=0.0)) != ('pulse_glide', '60+')   # set 67: the first probe is 6 s
  # with a learned 5 mph band, set 67 glides 15 s: it is driven there, and at set 75 the car cruises steadily instead
  exp.state['pulse_glide|60+'] = dl.Situation({'b': 5.0, 'p': 1.0, 'g': 0.0}, {'b': 1.0, 'p': 0.2, 'g': 0.2})
  exp.cruise_turn = 0
  assert exp._enter(Frame(0.0, 30.0, 30.0, True, grade=0.0)) == ('pulse_glide', '60+')
  exp.frame = Frame(0.0, 33.5, 33.5, True, grade=0.0)
  assert {exp.draw('pulse_glide', '60+') for _ in range(40)} == {'b0.0p1.00g0.00'}
  exp.frame = Frame(0.0, 30.0, 30.0, True, grade=0.0)
  drawn = {exp.draw('pulse_glide', '60+') for _ in range(80)}
  assert 'b5.0p1.00g0.00' in drawn and 'b4.0p1.00g0.00' not in drawn   # 4 mph from 67 is a 6.6 s glide


def test_with_pulse_and_glide_off_only_its_band_is_probed():
  off = {v for v, _, _ in dl.new_situation('pulse_glide').probes('pulse_glide')}
  assert off == {'b2.0p1.00g0.00'}
  on = {k for _, k, _ in dl.Situation({'b': 2.0, 'p': 1.0, 'g': 0.0}, {'b': 2.0, 'p': 0.2, 'g': 0.2}).probes('pulse_glide')}
  assert on == {'b', 'p', 'g'}


def test_a_saving_below_the_fuel_per_minute_floor_is_not_worth_the_time():
  # 1 mph under saves 4 % (0.16 gal/100 mi) but costs 15 min/100 mi: about 0.011 gal per minute, under the 0.02 floor
  data = _data(random.Random(14), 'u0.00', {'u1.00': (0.0384, 64.0)})
  state, report = el.judge_dials(data, {}, {}, situation_miles_per_hour={'cruise|60+': 40.0})
  assert state['cruise|60+'].center == {'u': 0.0}
  assert 'not worth the time' in report['cruise|60+']['probes']['u1.00']


def test_with_two_winners_the_better_fuel_per_minute_is_taken():
  # hold: a deeper dip saves a bit more fuel but costs much more time; the gentler recovery saves less, for no time
  data = _data(random.Random(15), 'd0.00k1.00', {'d1.00k1.00': (0.0360, 56.5), 'd0.00k0.75': (0.0372, 55.0)},
               category='hold')
  state, report = el.judge_dials(data, {}, {}, situation_miles_per_hour={'hold|all': 40.0})
  assert state['hold|all'].center == {'d': 0.0, 'k': 0.75} and 'no extra time' in report['hold|all']['status']


# ---------- review 2026-11-17: a veto is a bound, the budget carries over, the evidence spans drives ----------
def test_a_veto_rules_out_everything_as_slow_or_slower_not_just_that_setting():
  vetoes = {'cruise|60+|u1.00': el.VETO_LIMIT, 'hold|60+|d1.00k1.00': el.VETO_LIMIT}
  exp = DialExperimenter(rng=random.Random(1), vetoes=dict(vetoes),
                         state={'cruise|60+': dl.Situation({'u': 1.0}, {'u': 1.0}),      # the judge has not run yet
                                'hold|60+': dl.Situation({'d': 1.0, 'k': 1.0}, {'d': 1.0, 'k': 0.25})})
  cruise = {exp.draw('cruise', '60+') for _ in range(500)}
  assert cruise == {'u0.00'}                 # 1 mph under was too slow: never 1, never 2 (487 of 2000 draws before)
  hold = {exp.draw('hold', '60+') for _ in range(500)}
  assert all(dl.decode('hold', v)['d'] < 1.0 for v in hold)   # d1.00k0.75 was still drawn before
  # an acceleration strength: with 0.85 refused, 0.83 is weaker still and is not tried
  assert dl.blocked_by_veto('launch', {'a': 0.83}, [{'a': 0.85}]) and not dl.blocked_by_veto('launch', {'a': 0.90}, [{'a': 0.85}])
  # a dial that is neither slower nor faster (downhill carry) is never vetoed
  assert not dl.blocked_by_veto('downhill', {'c': 3.0}, [{'c': 1.5}])


def test_the_judge_never_moves_back_to_a_setting_the_driver_refused():
  data = _data(random.Random(10), 'u0.00', {'u1.00': (0.036, 55.6)})   # 1 mph under clearly saves fuel
  vetoes = {'cruise|60+|u1.00': el.VETO_LIMIT}
  state, report = el.judge_dials(data, {'cruise|60+': dl.Situation({'u': 1.0}, {'u': 1.0})}, vetoes,
                                 situation_miles_per_hour={'cruise|60+': 40.0})
  assert state['cruise|60+'].center == {'u': 0.0}                        # stepped back
  state, report = el.judge_dials(data, state, vetoes, situation_miles_per_hour={'cruise|60+': 40.0})
  assert state['cruise|60+'].center == {'u': 0.0}                        # and not promoted again from the same data
  assert report['cruise|60+']['probes']['u1.00'] == 'vetoed by the driver'


def test_a_dial_needs_evidence_from_several_drives():
  one_drive = _data(random.Random(10), 'u0.00', {'u1.00': (0.036, 55.6)}, drives=1)
  state, report = el.judge_dials(one_drive, {}, {}, situation_miles_per_hour={'cruise|60+': 40.0})
  assert state['cruise|60+'].center == {'u': 0.0} and report['cruise|60+']['probes']['u1.00'] == 'collecting'


def test_the_time_budget_carries_over_from_earlier_drives():
  from openpilot.starpilot.efficiency import experiment as ex
  # an hour engaged with 5 minutes spent: 60 s over the 4 min/hr, so the next drive starts with nothing to spend
  exp = DialExperimenter(rng=random.Random(2), carry_engaged_s=3600.0, carry_spent_s=300.0, grace_s=0.0,
                         state={'cruise|60+': dl.Situation({'u': 1.0}, {'u': 0.5})})
  assert exp.budget_left_s() == pytest.approx(-60.0)
  assert {exp.draw('cruise', '60+') for _ in range(200)} == {'u0.00'}    # normal driving until it is earned back
  exp.engaged_s = 900.0                                                   # 15 engaged minutes earn 60 s
  assert exp.budget_left_s() == pytest.approx(0.0)
  # the file: totals scaled to the last two engaged hours
  assert ex.load_budget(None) is None


def test_the_budget_file_keeps_the_last_two_engaged_hours(tmp_path):
  import json
  from openpilot.starpilot.efficiency import experiment as ex
  path = tmp_path / ex.BUDGET_FILE
  path.write_text(json.dumps({'engaged_s': 14400.0, 'spent_s': 1200.0}))
  assert ex.load_budget(path) == pytest.approx((7200.0, 600.0))
  path.write_text('{"engaged_s": 600')                                    # cut off by a power loss
  assert ex.load_budget(path) is None


def test_a_slower_episode_ends_when_the_budget_runs_out():
  # 2 mph under at 27 mph costs 8 % of the time, more than the 6.7 % an engaged second earns: the budget drains
  from openpilot.starpilot.efficiency.experiment import band
  key = f'cruise|{band(12.0)}'
  exp = DialExperimenter(rng=random.Random(6), state={key: dl.Situation({'u': 2.0}, {'u': 1.0})}, grace_s=1.0)
  exp.rng.random = lambda: 0.0   # the center
  exp.cruise_turn = 1
  tags = [exp.sample(Frame(t * 0.05, 12.0, 12.0, True)).tag for t in range(6000)]   # 300 s
  assert tags[20] == f'{key}|u2.00'
  assert f'{key}|u0.00' in tags                  # it used to run to the end of its kilometre, budget or not
  assert exp.budget_left_s() > -2.0              # never more than a moment over


def test_the_pitch_zero_takes_the_constant_nose_up_reading_out_of_the_hills():
  # every stretch reads +0.016 rad (0.93 deg): no real climb over a round trip
  flat = [{'pitch': 0.016, 'm': 400.0, 'obd_gal': 0.01, 'soc_d': 0.0} for _ in range(200)]   # ~50 miles
  assert el.pitch_zero([flat]) == pytest.approx(0.016)
  assert el.pitch_zero([flat[:50]]) == 0.0                                 # too little driving to say
  corrections = el.fit_corrections([flat])
  assert corrections['pitch_zero'] == pytest.approx(0.016)
  assert el.climb_m(flat[0], corrections['pitch_zero']) == pytest.approx(0.0, abs=1e-6)
  assert el.corrected_gal(flat[0], corrections) == pytest.approx(0.01)     # nothing taken off for a climb that is not there


def test_dial_hold_climbs_back_instead_of_flickering_at_the_dip_edge():
  """2026-11-20 21:05:33, hold|30-45|d1.00k1.00 at 44 mph: below_target crossed 1 mph every few tenths of a second and
  the throttle cap went 0 / off each time ("gas gas gas"). Replays the edge with 0.05 mph of noise."""
  exp = DialExperimenter(rng=random.Random(3))
  exp.draw = lambda category, context: 'd1.00k1.00' if category == 'hold' else dl.encode(category, dl.start_values(category))
  set_mps = 45.0 * MPH
  plan = None
  for turn in range(8):
    exp.cruise_turn = turn
    exp.episode = None
    plan = exp.sample(Frame(0.0, set_mps, set_mps, True, grade=0.0))
    if (plan.tag or '').startswith('hold|'):
      break
  assert plan.tag.startswith('hold|') and plan.tag.endswith('|d1.00k1.00') and plan.accel_max == 0.0
  caps = []
  for i in range(60):   # 3 s riding the 1 mph edge
    v = set_mps - (1.0 + (0.05 if i % 2 else -0.05)) * MPH
    caps.append(exp.sample(Frame(0.05 * (i + 1), v, set_mps, True, grade=0.0)).accel_max)
  switches = sum((a == 0.0) != (b == 0.0) for a, b in pairwise(caps))
  assert switches <= 1 and caps[-1] != 0.0   # the one switch: the dip used, the climb starts
  assert all(b is None or a is None or b - a <= 0.5 * 0.05 + 1e-9 for a, b in pairwise(caps))   # eases in
  p = exp.sample(Frame(3.1, set_mps - 0.1 * MPH, set_mps, True, grade=0.0))
  assert p.accel_max == 0.0   # back within 0.2 mph of the target: the next dip starts
  p = exp.sample(Frame(3.15, set_mps - 0.5 * MPH, set_mps, True, grade=0.0))
  assert p.accel_max == 0.0   # and it dips the full allowance again, no throttle at half of it


# ---- 2026-12-01: speed is matched too, the minimums count on what is compared, "settled" means every probe lost ----
def _hold_drives(rng, center_runs, probe_runs, drives=5):
  """center_runs / probe_runs: [(runs per drive, gallons per mile, mph)] for the pooled hold test."""
  def side(variant, spec):
    return [s for n, gal, mph in spec for s in tagged(f'hold|all|{variant}', runs(rng, n, gal, seconds_per_mile=3600.0 / mph))]
  return el.samples([side('d0.00k1.00', center_runs) + side('d0.50k1.00', probe_runs) for _ in range(drives)])


def _hold_state():
  return {'hold|all': dl.Situation({'d': 0.0, 'k': 1.0}, {'d': 0.5, 'k': 0.125})}


def _launch_state():
  return {'launch|launch': dl.Situation({'a': 1.0}, {'a': 0.05})}


def test_a_setting_that_just_ran_at_lower_speeds_is_not_a_saving():
  # the same fuel at the same speed; normal driving also ran at 74 mph (dearer), the probe only at 65: 7 % "better" pooled
  data = _hold_drives(random.Random(30), [(6, 0.019, 65.0), (2, 0.0245, 74.0)], [(8, 0.019, 65.0)])
  center, probe = data[('hold', 'all', 'd0.00k1.00')], data[('hold', 'all', 'd0.50k1.00')]
  assert el.gal_per_100mi(probe) < 0.95 * el.gal_per_100mi(center)
  assert {r.speed for r in center} == {'60-70', '70+'} and {r.speed for r in probe} == {'60-70'}
  state, report = el.judge_dials(data, _hold_state(), {}, situation_miles_per_hour={'hold|all': 30.0})
  assert state['hold|all'].center == {'d': 0.0, 'k': 1.0} and state['hold|all'].moves == 0
  assert report['hold|all']['probes']['d0.50k1.00'] != 'collecting' and 'moved' not in report['hold|all']['status']


def test_a_real_saving_at_the_same_speed_still_moves_the_dial():
  data = _hold_drives(random.Random(31), [(6, 0.019, 65.0), (2, 0.0245, 74.0)], [(8, 0.0175, 65.0)])
  state, report = el.judge_dials(data, _hold_state(), {}, situation_miles_per_hour={'hold|all': 30.0})
  assert state['hold|all'].center == {'d': 0.5, 'k': 1.0} and 'moved to d0.50k1.00' in report['hold|all']['status']


def test_the_minimum_driving_counts_at_the_speeds_both_sides_drove():
  # plenty of miles a side, but only 1.25 mi of normal driving at the probe's speed: not yet a verdict
  data = _hold_drives(random.Random(32), [(1, 0.019, 65.0), (7, 0.0245, 74.0)], [(8, 0.015, 65.0)])
  assert sum(r.metres for r in data[('hold', 'all', 'd0.00k1.00')]) / el.METERS_PER_MILE >= el.DIAL_MIN_MILES
  state, report = el.judge_dials(data, _hold_state(), {})
  assert state['hold|all'].moves == 0 and report['hold|all']['probes']['d0.50k1.00'] == 'collecting'


def test_speed_tests_are_not_classed_by_the_speed_they_set():
  data = _data(random.Random(10), 'u0.00', {'u1.00': (0.036, 55.6)})
  assert {r.speed for rows in data.values() for r in rows} == {None}


def _launch_drives(rng, probe_gal, probe_spm, spread=0.05, drives=4):
  out = []
  for _ in range(drives):
    drive = []
    for _ in range(4):   # each start: 800 m under its tag, scored over the first 400
      drive += tagged('launch|launch|a1.00', runs(rng, 2, 0.060, seconds_per_mile=120.0, spread=spread))
      drive += tagged('launch|launch|a0.95', runs(rng, 2, probe_gal, seconds_per_mile=probe_spm, spread=spread))
    out.append(drive)
  return el.samples(out)


def test_a_start_that_measured_faster_in_traffic_banks_no_minutes():
  state, report = el.judge_dials(_launch_drives(random.Random(33), 0.050, 100.0), _launch_state(), {})
  assert state['launch|launch'].center == {'a': 0.95} and 'no extra time' in report['launch|launch']['status']
  assert state['launch|launch'].cost_min_per_100mi == 0.0


def test_a_probe_that_is_ahead_but_not_sure_is_not_called_settled():
  for seed in range(40):
    state, report = el.judge_dials(_launch_drives(random.Random(seed), 0.055, 120.0, spread=0.5), _launch_state(), {})
    text = report['launch|launch']['probes']['a0.95']
    sure = int(text.rsplit(',', 1)[1].split('%')[0])
    if text.startswith('+') and float(text.split('%')[0]) >= 100 * el.MIN_GAIN and 5 <= sure < 95:
      assert state['launch|launch'].moves == 0 and report['launch|launch']['status'] == 'searching'
      break
  else:
    raise AssertionError('no seed gave a probe that was ahead but unsure')


# ---- 2026-12-01: the gap float behind a car, speeding up by engine state, the test plan, a loss must be likely ----
def _follow(t, *, v=30.0, lead_v=30.0, gap_s=1.8, a=0.0, v_set=33.0, **kw):
  return Frame(t, v, v_set, True, lead_gap_s=gap_s, lead_d_m=gap_s * v, lead_v=lead_v, a_ego=a, **kw)


def _floating(g=0.5, seed=7):
  """A follow episode at gap float g, the planner settled 1.8 s behind a car at the same speed."""
  exp = DialExperimenter(rng=random.Random(seed), state={'follow|all': dl.Situation({'a': 1.0, 'g': g}, {'a': 0.2, 'g': 0.5})})
  exp.rng.random = lambda: 0.0   # the center
  for i in range(100):           # 5 s settled: the planner's own gap is learned
    plan = exp.sample(_follow(i * 0.05))
  assert plan.tag == f'follow|all|a1.00g{g:.2f}' and exp.gap_ref == pytest.approx(1.8, abs=0.02)
  return exp


def test_old_follow_settings_read_as_no_gap_float():
  assert dl.decode('follow', 'a0.95') == {'a': 0.95, 'g': 0.0} and dl.normalized('follow', 'a0.95') == 'a0.95g0.00'
  assert dl.decode('accelerate', 'a0.85') is None and dl.normalized('follow', 'smooth') == 'smooth'
  rng = random.Random(40)
  data = el.samples([tagged('follow|60+|a0.95', runs(rng, 4, 0.02)) + tagged('follow|all|a0.95g0.00', runs(rng, 4, 0.02))])
  assert set(data) == {('follow', 'all', 'a0.95g0.00')} and len(data[('follow', 'all', 'a0.95g0.00')]) == 8


def test_the_gap_may_open_before_the_car_speeds_up_after_the_car_ahead():
  exp = _floating(g=0.5)
  # the car ahead speeds up 1 m/s: normal driving would follow at once, the float holds the speed while the gap opens
  plan = exp.sample(_follow(5.05, lead_v=31.0, gap_s=2.0))
  assert plan.accel_max == 0.0
  plan = exp.sample(_follow(5.10, lead_v=31.0, gap_s=2.35))   # past 0.5 s over the settled gap: close up, normally
  assert plan.accel_max is None and exp.gap_closing
  plan = exp.sample(_follow(5.15, lead_v=31.0, gap_s=2.1, a=0.5))   # still closing: no float at the edge (no flicker)
  assert plan.accel_max is None
  plan = exp.sample(_follow(5.20, lead_v=31.0, gap_s=1.85, a=0.3))  # closed up again: the next opening floats
  assert plan.accel_max == 0.0 and not exp.gap_closing
  assert exp.spent_s == pytest.approx(0.2, abs=0.01)   # the 0.2 s the float itself let the gap open, charged once


def test_the_float_cannot_walk_the_settled_gap_outward():
  exp = _floating(g=0.5)
  for i in range(400):   # 20 s floating 0.4 s over the settled gap, speeds matched: the settled gap stays where it was
    plan = exp.sample(_follow(5.05 + i * 0.05, gap_s=2.2))
  assert plan.accel_max == 0.0 and exp.gap_ref == pytest.approx(1.8, abs=0.02)


def test_no_gap_float_in_slow_traffic_or_behind_a_car_that_is_leaving_or_before_the_gap_is_known():
  exp = _floating(g=0.5)
  assert exp.sample(_follow(5.05, lead_v=33.0, gap_s=2.0)).accel_max is None        # pulling away 3 m/s: follow it
  slow = DialExperimenter(rng=random.Random(8), state={'follow|all': dl.Situation({'a': 1.0, 'g': 0.5}, {'a': 0.2, 'g': 0.5})})
  slow.rng.random = lambda: 0.0
  for i in range(100):
    slow.sample(_follow(i * 0.05, v=9.0, lead_v=9.0, v_set=20.0))
  assert slow.sample(_follow(5.05, v=9.0, lead_v=9.5, gap_s=2.0, v_set=20.0)).accel_max is None   # 20 mph: never
  fresh = DialExperimenter(rng=random.Random(9), state={'follow|all': dl.Situation({'a': 1.0, 'g': 0.5}, {'a': 0.2, 'g': 0.5})})
  fresh.rng.random = lambda: 0.0
  assert fresh.sample(_follow(0.0, lead_v=31.0, gap_s=2.0, a=0.4)).accel_max is None   # not settled yet: no reference
  for i in range(100):   # speeds matched 4 s behind a car: too far back to be the planner's settled gap
    fresh.sample(_follow(0.05 + i * 0.05, gap_s=4.0))
  assert fresh.gap_ref is None


def test_a_gas_press_while_the_gap_floats_rules_the_float_out():
  exp = _floating(g=0.5)
  for i in range(5):
    exp.sample(_follow(5.05 + i * 0.05, lead_v=31.0, gap_s=2.0 + 0.02 * i))
  exp.sample(_follow(5.35, lead_v=31.0, gap_s=2.1, gas=True))
  assert exp.vetoes['follow|all|a1.00g0.50'] == el.VETO_LIMIT
  assert exp.state['follow|all'].center == {'a': 1.0, 'g': 0.0}   # stepped back to no float for the rest of the drive


def test_the_gap_float_counts_as_slower_and_normal_following_changes_nothing():
  assert dl.costs_time('follow', {'a': 1.0, 'g': 0.5}) and not dl.costs_time('follow', {'a': 1.0, 'g': 0.0})
  exp = _floating(g=0.0)
  assert exp.sample(_follow(5.05, lead_v=31.0, gap_s=2.0)).accel_max is None


def test_speeding_up_is_learned_apart_for_a_running_engine_and_for_electric():
  for engine_on, context in ((True, 'engine'), (None, 'engine'), (False, 'ev')):
    exp = DialExperimenter(rng=random.Random(10))
    exp.rng.random = lambda: 0.0
    plan = exp.sample(Frame(0.0, 30 * MPH, 50 * MPH, True, a_ego=0.5, engine_on=engine_on))
    assert plan.tag == f'accelerate|{context}|a1.00e0.0'
  # stored before the split: filed by what the engine was doing as the speed-up began
  rng = random.Random(41)
  old = [s | {'engine': share} for share in (0.9, 0.1) for s in tagged('accelerate|all|a1.00e0.0', runs(rng, 2, 0.05))]
  data = el.samples([old[:2] + tagged('hold|all|d0.00k1.00', runs(rng, 1, 0.02)) + old[2:]])
  assert {k[:2] for k in data if k[0] == 'accelerate'} == {('accelerate', 'engine'), ('accelerate', 'ev')}
  assert dl.load_state(None) == {}


def test_a_probe_that_is_only_behind_so_far_does_not_halve_the_step():
  # 2 % better on very noisy driving: under the 3 % bar, but far from ruled out
  noisy = _data(random.Random(42), 'u1.00', {'u2.00': (0.0392, 56.0)}, n=40)
  for rows in noisy.values():
    rows[:] = [r._replace(gal=r.gal * random.Random(i).uniform(0.4, 1.6)) for i, r in enumerate(rows)]
  sit = dl.Situation({'u': 1.0}, {'u': 1.0})
  state, report = el.judge_dials(noisy, {'cruise|60+': sit}, {})
  numbers = report['cruise|60+']['numbers']['u2.00']
  assert numbers['sure_gain'] >= el.LOST_BELOW and state['cruise|60+'].step['u'] == 1.0
  # clearly no better: that side is done and the step halves (as before)
  flat = _data(random.Random(11), 'u1.00', {'u2.00': (0.0405, 56.0), 'u0.00': (0.0402, 55.0)})
  state, _ = el.judge_dials(flat, {'cruise|60+': dl.Situation({'u': 1.0}, {'u': 1.0})}, {})
  assert state['cruise|60+'].step['u'] == 0.5


def _plan_drives(rng, tags_miles, hours=4.0):
  """One season's comma driving: {tag: miles}, padded with untagged stretches to the given hours."""
  drive, seconds = [], 0.0
  for tag, miles in tags_miles.items():
    part = tagged(tag, runs(rng, max(int(miles * 4), 1), 0.02, seconds_per_mile=60.0))
    seconds += sum(s['dur'] for s in part)
    drive += part
  filler = runs(rng, 1, 0.02, seconds_per_mile=60.0)[0]
  drive.append(filler | {'dur': max(hours * 3600.0 - seconds, 0.0), 'm': 0.0, 'obd_gal': 0.0})
  return [drive]


def test_the_test_plan_parks_what_cannot_finish_and_sends_the_time_where_the_fuel_is():
  rng = random.Random(43)
  drives = _plan_drives(rng, {'hold|all|d0.00k1.00': 20.0, 'follow|all|a1.00g0.00': 60.0, 'ev|ev|a0.75': 0.5,
                              'pulse_glide|30-45|b0.0p1.00g0.00': 6.0})
  state = {k: dl.new_situation(k.split('|')[0]) for k in ('hold|all', 'follow|all', 'ev|ev', 'pulse_glide|30-45')}
  report = {'hold|all': {'status': 'searching', 'numbers': {'d1.00k1.00': {'gain': 0.05, 'sure': 0.9, 'sure_gain': 0.6}}},
            'follow|all': {'status': 'settled', 'numbers': {'a0.80g0.00': {'gain': -0.02, 'sure': 0.1, 'sure_gain': 0.0}}},
            'ev|ev': {'status': 'collecting'}, 'pulse_glide|30-45': {'status': 'searching'}}
  plan = el.testing_plan(drives, None, state, report)['situations']
  assert plan['ev|ev']['parked'] and plan['ev|ev']['probe_share'] == 0.0 and plan['ev|ev']['weight'] == 0.0
  assert not plan['pulse_glide|30-45']['parked'] and plan['pulse_glide|30-45']['probe_share'] == 0.5
  assert plan['hold|all']['probe_share'] == el.PROBE_SHARE_LEADING       # ahead and nearly sure: resolve it
  assert plan['follow|all']['probe_share'] == el.PROBE_SHARE_SETTLED     # learned: applied, still checked
  assert plan['hold|all']['weight'] > plan['pulse_glide|30-45']['weight'] > 0
  # too little of the season driven to know the rates: nothing is parked yet
  early = el.testing_plan(_plan_drives(rng, {'ev|ev|a0.75': 0.1}, hours=1.0), None, {'ev|ev': dl.new_situation('ev')},
                          {'ev|ev': {'status': 'collecting'}})['situations']
  assert not early['ev|ev']['parked']


def test_the_experimenter_follows_the_test_plan():
  plan = {'cruise|60+': {'probe_share': 0.2, 'parked': False, 'weight': 0.1},
          'hold|all': {'probe_share': 0.7, 'parked': False, 'weight': 0.3},
          'pulse_glide|60+': {'probe_share': 0.0, 'parked': True, 'weight': 0.0}}
  exp = DialExperimenter(rng=random.Random(12), testing=plan)
  draws = [exp.draw('hold', 'all') for _ in range(2000)]
  assert 0.65 < sum(d != 'd0.00k1.00' for d in draws) / len(draws) < 0.75
  draws = [exp.draw('cruise', '60+') for _ in range(2000)]
  assert 0.15 < sum(d != 'u0.00' for d in draws) / len(draws) < 0.25
  assert {exp.draw('pulse_glide', '60+') for _ in range(200)} == {'b0.0p1.00g0.00'}   # parked: the center only
  # the level-cruising turns: three to hold for every one to cruise, none to the parked Pulse and Glide
  options = [('pulse_glide', '60+'), ('cruise', '60+'), ('hold', 'all')]
  picks = []
  for _ in range(40):
    pick = exp._take_turn(options)
    picks.append(pick[0])
    exp.turns[f'{pick[0]}|{pick[1]}'] = exp.turns.get(f'{pick[0]}|{pick[1]}', 0) + 1
  assert 'pulse_glide' not in picks and 2.5 < picks.count('hold') / picks.count('cruise') < 3.5
  assert DialExperimenter()._take_turn(options) == options[0]   # no plan yet: each in turn, as before


def test_the_judge_walks_on_with_the_stored_driving_and_writes_the_test_plan(tmp_path):
  import json as _json
  rng = random.Random(44)
  # hold: the 1 mph dip is clearly worse, half a mph clearly better: one judging halves the step and then moves
  for d in range(5):
    drive = (tagged('hold|all|d0.00k1.00', runs(rng, 10, 0.020, seconds_per_mile=55.4)) +
             tagged('hold|all|d1.00k1.00', runs(rng, 10, 0.0215, seconds_per_mile=55.6)) +
             tagged('hold|all|d0.50k1.00', runs(rng, 10, 0.0185, seconds_per_mile=55.5)))
    doc = {'version': 1, 'drive': f'20261201-10000{d}-1', 'stretches': [s | {'ambient_c': 3.0} for s in drive]}
    (tmp_path / 'drives').mkdir(exist_ok=True)
    (tmp_path / 'drives' / f"{doc['drive']}.json").write_text(_json.dumps(doc))
  (tmp_path / 'experiment.json').write_text(_json.dumps({'mode': 'on', 'engine': 'dials'}))
  doc = el.update(tmp_path)
  hold = doc['dials']['hold|all']
  # ...and, with a full mph and no dip both worse than the new center, the step halves again: three rounds, one update
  assert hold['center']['d'] == 0.5 and hold['step']['d'] == 0.25 and hold['moves'] == 1
  assert 'moved to d0.50k1.00' in doc['dial_results']['hold|all']['moved']
  assert doc['testing']['situations']['hold|all']['fuel_share'] == pytest.approx(1.0)
  assert any('hold|all' in line and 'moved to d0.50k1.00' in line for line in el.report_lines(doc))


def test_what_was_measured_at_a_finer_step_still_moves_the_dial():
  # the dials start over at the first step (1 mph): the half mph dip measured before is between the center and the
  # probe, clearly better, and wins without being driven again; the 1 mph probe is still short of driving
  data = _hold_drives(random.Random(45), [(8, 0.019, 65.0)], [(8, 0.0175, 65.0)])
  state, report = el.judge_dials(data, {}, {}, situation_miles_per_hour={'hold|all': 30.0})
  assert report['hold|all']['probes']['d1.00k1.00'] == 'collecting'
  assert state['hold|all'].center == {'d': 0.5, 'k': 1.0} and state['hold|all'].step['d'] == 0.5   # on at that distance
  # a clearly worse one measured earlier is no loss for the step: only the probes halve it
  worse = _hold_drives(random.Random(46), [(8, 0.019, 65.0)], [(8, 0.021, 65.0)])
  state, _ = el.judge_dials(worse, {}, {})
  assert state['hold|all'].center == {'d': 0.0, 'k': 1.0} and state['hold|all'].step['d'] == 1.0


def test_a_road_class_from_one_drive_does_not_hand_the_probe_free_wins():
  """2026-12-02: with four drives a draw of whole drives misses a class only one of them covered about a third of
  the time; that side then read as infinite fuel and the probe 'won' the draw. Same fuel on both sides must come out
  as no win and no sure gain."""
  import random
  from openpilot.starpilot.efficiency import experiment_learn as L
  rng = random.Random(3)
  def side(shift):
    rows = []
    for d in range(4):
      for _ in range(6):
        rows.append(L.Run(0.02 * (1 + rng.uniform(-0.02, 0.02)), 1609.344, 60.0, 'straight', None, None, d + shift, '60-70'))
    return rows
  center, probe = side(0), side(10)
  # the center drove curves on one drive only, the probe on all four; fuel per mile is the same everywhere
  center += [L.Run(0.02, 1609.344, 60.0, 'curvy', None, None, 0, '60-70') for _ in range(3)]
  probe += [L.Run(0.02, 1609.344, 60.0, 'curvy', None, None, 10 + d, '60-70') for d in range(4)]
  cg, cm, pg, pm, confidence, sure_gain = L._pair('cruise', center, probe, random.Random(1))
  assert abs(cg - pg) / cg < 0.01
  assert 0.2 < confidence < 0.8, confidence          # was about 0.65-0.7 from the free wins alone on top of chance
  assert sure_gain < 0.05, sure_gain                 # nothing here saves 3 %


def test_an_undecided_pair_is_never_marked_lost():
  from openpilot.starpilot.efficiency import experiment_learn as L
  assert L.UNDECIDED >= L.LOST_BELOW


# ---- 2026-12-02: softer acceleration costs time too; a step can stride out again; each season keeps its own dials ----
def _run_center(turn, key, center, frame, n=200):
  """n frames (0.05 s apart) of one situation driving the given center; the level-cruising turn picks which."""
  category = key.split('|')[0]
  exp = DialExperimenter(rng=random.Random(1), state={key: dl.Situation(center, {d.key: d.step for d in dl.DIALS[category]})})
  exp.rng.random = lambda: 0.0   # the center
  exp.cruise_turn = turn
  plan = None
  for i in range(n):
    plan = exp.sample(frame(i * 0.05))
  assert plan.tag == f'{key}|{dl.encode(category, center)}'
  return exp, plan


def test_the_time_of_a_capped_acceleration():
  # 40 % of the acceleration taken away while a sixth under the speed it is heading for: 1/15 s per second
  assert dl.capped_accel_time_s(0.48, 0.8, 25.0, 30.0, 1.0) == pytest.approx(0.4 * 5.0 / 30.0)
  assert dl.capped_accel_time_s(0.8, 0.8, 25.0, 30.0, 1.0) == 0.0    # no cap under normal: nothing
  assert dl.capped_accel_time_s(0.48, 0.8, 30.0, 30.0, 1.0) == 0.0   # at its speed already: nothing to delay
  assert dl.capped_accel_time_s(-0.3, 0.8, 0.0, 30.0, 1.0) == pytest.approx(1.0)   # never more than the whole second


def test_softer_acceleration_behind_a_car_is_charged_to_the_time_budget():
  # 5 m/s under the car ahead (30 m/s), speeding up at 60 % of normal for 10 s: it was charged nothing
  behind = lambda t: _follow(t, v=25.0, lead_v=30.0, gap_s=1.8)   # noqa: E731
  exp, plan = _run_center(0, 'follow|all', {'a': 0.6, 'g': 0.0}, behind)
  assert plan.accel_max == pytest.approx(0.6 * normal_accel(25.0))
  assert exp.spent_s == pytest.approx(199 * 0.05 * 0.4 * 5.0 / 30.0)   # toward the car ahead's speed, not the set speed
  normal, _ = _run_center(0, 'follow|all', {'a': 1.0, 'g': 0.0}, behind)
  assert normal.spent_s == 0.0


def test_softer_acceleration_to_stay_electric_and_a_gentler_climb_back_are_charged_too():
  ev, plan = _run_center(3, 'ev|ev', {'a': 0.5}, lambda t: Frame(t, 14.0, 16.0, True, soc=60.0, grade=0.0))
  assert plan.accel_max == pytest.approx(0.5 * normal_accel(14.0))
  assert ev.spent_s == pytest.approx(199 * 0.05 * 0.5 * 2.0 / 16.0)
  # hold with no dip allowed, climbing back at half strength from 1 m/s under
  hold, plan = _run_center(2, 'hold|all', {'d': 0.0, 'k': 0.5}, lambda t: Frame(t, 26.0, 27.0, True, grade=0.0))
  assert plan.accel_max == pytest.approx(0.5 * normal_accel(26.0))
  assert hold.spent_s == pytest.approx(199 * 0.05 * 0.5 * 1.0 / 27.0)
  # with a dip allowed the dip's own charge stands (about half the allowance under), the climb is not charged on top
  dip, _ = _run_center(2, 'hold|all', {'d': 1.0, 'k': 0.5}, lambda t: Frame(t, 26.0, 27.0, True, grade=0.0))
  assert dip.spent_s == pytest.approx(199 * dl.ongoing_time_s('hold', {'d': 1.0, 'k': 0.5}, 27.0, 0.05))


def test_the_gap_float_is_not_charged_twice():
  spent = {}
  for a in (1.0, 0.6):
    exp = DialExperimenter(rng=random.Random(7), state={'follow|all': dl.Situation({'a': a, 'g': 0.5}, {'a': 0.2, 'g': 0.5})})
    exp.rng.random = lambda: 0.0
    for i in range(100):   # settled 1.8 s behind a car at the same speed: nothing to charge
      exp.sample(_follow(i * 0.05))
    assert exp.spent_s == 0.0
    for i in range(40):    # the car ahead is 1 m/s faster and the float holds the speed: the gap's growth is the charge
      plan = exp.sample(_follow(5.05 + i * 0.05, lead_v=31.0, gap_s=2.2))
    assert plan.accel_max == 0.0
    spent[a] = exp.spent_s
  assert spent[0.6] == pytest.approx(spent[1.0]) and spent[1.0] == pytest.approx(0.4, abs=0.02)


def _cruise_move(sit, drives=5):
  """The judge on driving where a quarter mph further under clearly saves fuel."""
  center = dl.encode('cruise', sit.center)
  probe = dl.encode('cruise', {'u': sit.center['u'] + sit.step['u']})
  data = _data(random.Random(10), center, {probe: (0.036, 55.6)}, drives=drives)
  state, report = el.judge_dials(data, {'cruise|60+': sit}, {}, situation_miles_per_hour={'cruise|60+': 40.0})
  assert 'moved to' in report['cruise|60+']['status']
  return state['cruise|60+']


def test_a_second_move_the_same_way_doubles_the_step():
  first = _cruise_move(dl.Situation({'u': 0.5}, {'u': 0.25}))
  assert first.center == {'u': 0.75} and first.step == {'u': 0.25} and first.last == {'u': 1}   # one move: remembered
  again = _cruise_move(dl.Situation({'u': 0.5}, {'u': 0.25}, last={'u': 1}))
  assert again.center == {'u': 0.75} and again.step == {'u': 0.5}       # the same way again: it strides out
  other = _cruise_move(dl.Situation({'u': 0.5}, {'u': 0.25}, last={'u': -1}))
  assert other.step == {'u': 0.25} and other.last == {'u': 1}           # it had been coming back: no stride
  top = _cruise_move(dl.Situation({'u': 0.0}, {'u': 1.0}, last={'u': 1}))
  assert top.center == {'u': 1.0} and top.step == {'u': 1.0}            # never past the dial's first step


def test_a_halved_step_forgets_the_run_and_the_direction_survives_the_file(tmp_path):
  import json
  # both sides lose: the step halves and the next move is the first of a new run
  flat = _data(random.Random(11), 'u1.00', {'u2.00': (0.0405, 56.0), 'u0.00': (0.0402, 55.0)})
  state, _ = el.judge_dials(flat, {'cruise|60+': dl.Situation({'u': 1.0}, {'u': 1.0}, last={'u': 1})}, {})
  assert state['cruise|60+'].step == {'u': 0.5} and state['cruise|60+'].last == {}
  path = tmp_path / 'experiments.json'
  path.write_text(json.dumps({'dials': dl.state_doc({'cruise|60+': dl.Situation({'u': 0.5}, {'u': 0.25}, last={'u': -1})})}))
  assert dl.load_state(path)['cruise|60+'].last == {'u': -1}
  path.write_text(json.dumps({'dials': dl.state_doc({'cruise|60+': dl.Situation({'u': 0.5}, {'u': 0.25})})}))
  assert dl.load_state(path)['cruise|60+'].last == {}   # and a file from before it was kept reads as no run


def test_each_season_keeps_its_own_centers_and_steps(tmp_path):
  import json
  path = tmp_path / 'experiments.json'
  warm = {'hold|all': dl.Situation({'d': 0.5, 'k': 0.75}, {'d': 0.25, 'k': 0.05}, 0.4, 3, {'d': 1})}
  # a file from before the seasons were kept apart: its state is the current season's, whatever that is
  path.write_text(json.dumps({'dials': dl.state_doc(warm)}))
  state, seasons = dl.season_state(path, 'cold')
  assert state['hold|all'].step == {'d': 0.25, 'k': 0.05} and seasons == {}
  # the warm season's state in force, and the first cold drive arrives: the warm centers at the first steps
  path.write_text(json.dumps({'dials': dl.state_doc(warm, 'warm', {})}))
  cold, seasons = dl.season_state(path, 'cold')
  assert cold['hold|all'].center == {'d': 0.5, 'k': 0.75} and cold['hold|all'].step == {'d': 1.0, 'k': 0.25}
  assert cold['hold|all'].moves == 0 and cold['hold|all'].last == {}
  assert seasons['warm']['hold|all'].step == {'d': 0.25, 'k': 0.05}
  # the cold season moves on by itself; the experimenter reads the season in force, the warm state waits in the file
  cold['hold|all'].center['d'] = 1.5
  path.write_text(json.dumps({'dials': dl.state_doc(cold, 'cold', seasons)}))
  assert dl.load_state(path)['hold|all'].center == {'d': 1.5, 'k': 0.75}
  back, seasons = dl.season_state(path, 'warm')
  assert back['hold|all'].center == {'d': 0.5, 'k': 0.75} and back['hold|all'].step == {'d': 0.25, 'k': 0.05}
  assert back['hold|all'].moves == 3 and back['hold|all'].last == {'d': 1}
  assert seasons['cold']['hold|all'].center['d'] == 1.5
  again, _ = dl.season_state(path, 'cold')
  assert again['hold|all'].center['d'] == 1.5 and again['hold|all'].step == {'d': 1.0, 'k': 0.25}


def test_the_judge_starts_a_new_season_at_the_first_steps_and_keeps_the_old_one(tmp_path):
  import json
  (tmp_path / 'drives').mkdir()
  drive = runs(random.Random(50), 8, 0.02, ambient=3.0)   # the newest drive is a cold one
  (tmp_path / 'drives' / '20261201-100000-1.json').write_text(json.dumps({'version': 1, 'drive': '20261201-100000-1', 'stretches': drive}))
  (tmp_path / 'experiment.json').write_text(json.dumps({'mode': 'on', 'engine': 'dials'}))
  warm = {'hold|all': dl.Situation({'d': 0.5, 'k': 1.0}, {'d': 0.25, 'k': 0.05}, 0.2, 2)}
  (tmp_path / 'experiments.json').write_text(json.dumps({'dials': dl.state_doc(warm, 'warm', {})}))
  doc = el.update(tmp_path)
  assert doc['season'] == 'cold' and doc['dials']['_season'] == 'cold'
  assert doc['dials']['hold|all']['center'] == {'d': 0.5, 'k': 1.0}
  assert doc['dials']['hold|all']['step'] == {'d': 1.0, 'k': 0.25}             # it carried the warm 0.25 and 0.05 before
  assert doc['dials']['_seasons']['warm']['hold|all']['step'] == {'d': 0.25, 'k': 0.05}
  assert dl.load_state(tmp_path / 'experiments.json')['hold|all'].step == {'d': 1.0, 'k': 0.25}   # what the experimenter drives


def test_a_car_ahead_pulling_away_at_about_the_limit_does_not_switch_the_float_on_and_off():
  # Bookmarked 2026-12-02 17:37:51 at 69 mph ("it keeps gassing and stopping"): the lead pulled away at 1.4 to 1.9 m/s
  # with the gap 0.2 to 0.5 s over the settled one; the hold came back every time it dropped under 1.5 m/s and the
  # car went 0.5 m/s2, nothing, 0.5 m/s2 once a second
  exp = _floating(g=0.5)
  caps = []
  for i in range(120):   # 6 s of the lead pulling away at 1.3 to 1.7 m/s, the gap opening slowly from 2.0 s
    plan = exp.sample(_follow(5.05 + i * 0.05, lead_v=31.3 + 0.4 * (i // 10 % 2), gap_s=2.0 + 0.002 * i, a=0.3))
    caps.append(plan.accel_max)
  first_free = caps.index(None)
  assert first_free <= 12                       # the first time it pulls away faster than the limit
  assert set(caps[first_free:]) == {None}       # and from there it closes up in one go
  # once the gap is closed again the float is back for the next opening
  plan = exp.sample(_follow(11.1, gap_s=1.85))
  assert plan.accel_max == 0.0 and not exp.gap_closing
