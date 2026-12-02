"""Trainer 6 (2026-12-02): the car's own recipe, a fair acceptance test, scoring while on, new model against the
current one, and segments that could not be read being tried again."""
import json
import os
import sys
import time
import types
from datetime import datetime

import numpy as np
import pytest

sys.modules.setdefault('logs', types.SimpleNamespace(events=None, feature_event=None))   # no capnp needed for these tests
os.environ.setdefault('NNLC_DATA', '/tmp/nnlc-test-unused')
import learn
import score
import service
from extract import COL, E, EXTRA
from test_trial import drive, press, side, write_segments

W = E + len(EXTRA)


# ---------- the recipe ----------
def plant_segment(seconds=60, speed=25.0, gain=0.35, pull=0.0, seed=0, amp=1.0, ff=None):
  """A made-up car: torque = gain * lateral accel + pull. The car's own feedforward (ff, default a too-weak 0.30)
  leaves a gap that the logged response shows 0.2 s later."""
  rng = np.random.default_rng(seed)
  n = int(seconds * 20)
  t = np.arange(n) / 20.0
  want = amp * np.sin(t / 3.0 + rng.uniform(0, 6)) + 0.2 * amp * np.sin(t / 0.9)
  applied = (0.30 * want if ff is None else ff(want))
  got = (applied - pull) / gain                      # the car's real response to what was sent
  r = np.zeros((n, W), np.float32)
  r[:, 0] = r[:, COL['v']] = speed
  r[:, COL['t']] = t
  r[:, COL['active']] = 1
  r[:, COL['lag']] = 0.2
  r[:, COL['laf']] = 1 / gain
  r[:, COL['fdla']] = r[:, COL['dla']] = r[:, 1] = want
  for name, back in (('fdla_30', 6), ('fdla_20', 4), ('fdla_10', 2)):
    r[:, COL[name]] = np.r_[np.full(back, want[0]), want[:-back]]
  r[:, COL['djerk']] = np.gradient(want, t)
  r[:, COL['applied']] = r[:, COL['out']] = applied
  r[:, COL['ala']] = np.r_[np.full(4, got[0]), got[:-4]]   # the response arrives 0.2 s after the torque
  return r


def test_the_target_is_the_torque_that_would_have_closed_the_gap():
  r = plant_segment(gain=0.35)
  x, y, la, _, _, _ = learn.features(r, 0.2)
  # applied 0.30 * want reached only 0.30/0.35 of it; the target adds the rest: 0.35 * want
  assert np.median(np.abs(y - 0.35 * la)) < 0.01
  assert x.shape[1] == E and np.allclose(x[:, 1], la)


def test_moments_around_a_driver_touch_are_dropped():
  r = plant_segment()
  n_all = len(learn.features(r, 0.2)[1])
  r[400:420, COL['driver_torque']] = 80        # under 'pressed', over the limiter's level
  r[800:810, COL['gas']] = 1
  n_touched = len(learn.features(r, 0.2)[1])
  assert n_all - n_touched >= (20 + 10) + 2 * 20 * 2   # the touches and about a second either side of each


def test_the_lag_is_measured_from_the_drives():
  assert learn.measure_lag([plant_segment(seed=s) for s in range(3)]) == pytest.approx(0.2)


def test_rows_from_before_the_recipe_columns_are_not_trained_on():
  assert learn.features(plant_segment()[:, :COL['blinker'] + 1], 0.2) is None


def linear_doc(gain, pull=0.0):
  """A model file that outputs gain * lateral accel + pull (one identity layer)."""
  w = [0.0] * E
  w[1] = gain
  return {'input_size': E, 'output_size': 1, 'input_mean': [0.0] * E, 'input_std': [1.0] * E,
          'layers': [{'dense_0_W': [w], 'dense_0_b': [pull], 'activation': 'identity'}]}


FORMULA = (0.30, 0.0, 0.0)   # the fallback the guards hold a model near


def make_drives(n=12, **kw):
  return {f'd{i}': learn.stack([learn.features(plant_segment(seed=i, speed=8 + 2.5 * i, amp=0.4 + 0.15 * i, **kw), 0.2)]) for i in range(n)}


def test_a_clearly_better_candidate_is_accepted():
  res = learn.gate(make_drives(), linear_doc(0.35), linear_doc(0.31), FORMULA)
  assert res['accepted'], res['why']
  assert res['balanced_ratio'] < 0.5 and res['better_drives'] == res['drives'] == 12


def test_the_same_model_again_is_not():
  res = learn.gate(make_drives(), linear_doc(0.33), linear_doc(0.33), FORMULA)
  assert not res['accepted'] and 'under 2 %' in res['why']


def test_a_gain_on_straights_paid_for_in_curves_is_refused():
  drives = make_drives()
  good, cur = linear_doc(0.35), linear_doc(0.345)
  res_ok = learn.gate(drives, good, cur, FORMULA)
  assert res_ok['accepted']
  # the same candidate with a pull the car does not have: better nowhere, clearly worse where the torque is small
  res = learn.gate(drives, linear_doc(0.35, pull=0.03), cur, FORMULA)
  assert not res['accepted']


def test_few_moments_or_no_bins_cannot_pass():
  small = {'d0': learn.stack([learn.features(plant_segment(seconds=6), 0.2)])}
  assert learn.gate(small, linear_doc(0.35), linear_doc(0.31), FORMULA)['accepted'] is False


def test_training_learns_the_plant_and_writes_a_file_the_evaluator_reads():
  segs = [plant_segment(seconds=120, seed=s, amp=0.4 + 0.1 * s, pull=0.02) for s in range(16)]
  parts = [learn.features(r, 0.2) for r in segs]
  x, y = np.concatenate([p[0] for p in parts]), np.concatenate([p[1] for p in parts])
  groups = np.concatenate([np.full(len(p[1]), i) for i, p in enumerate(parts)])
  net, mean, std, loss = learn.train(x, y, groups, epochs=120, log=lambda *a: None)
  doc = learn.model_document(net, mean, std, loss)
  held = learn.features(plant_segment(seed=99, amp=1.0, pull=0.02), 0.2)
  miss = learn.median_miss(held[1], learn.predict(doc, held[0]))
  assert miss < 0.015, miss                      # torque = 0.35 * accel + 0.02, the pull included (no mirroring)
  raw, sha = learn.encode(doc)
  assert json.loads(raw)['input_size'] == E and len(sha) == 64


def test_every_variant_is_validated_on_the_same_segments():
  segs = [plant_segment(seed=s) for s in range(12)]
  parts = [learn.features(r, 0.2) for r in segs]
  x, y = np.concatenate([p[0] for p in parts]), np.concatenate([p[1] for p in parts])
  groups = np.concatenate([np.full(len(p[1]), i) for i, p in enumerate(parts)])
  seen = []
  real = np.isin

  def spy(a, b, *args, **kw):
    seen.append(tuple(sorted(np.ravel(b).tolist())))
    return real(a, b, *args, **kw)
  learn.np.isin = spy
  try:
    learn.train(x, y, groups, epochs=1, log=lambda *a: None)
    learn.train(x, y, groups, epochs=1, log=lambda *a: None, hidden=(64, 32), sample_weight=np.full(len(y), 0.5))
  finally:
    learn.np.isin = real
  assert seen[0] == seen[1]


# ---------- the road: new model against the current one ----------
def test_the_road_confirms_a_candidate_that_tracks_no_worse():
  res = score.compare(side('nnlc', 6, 15, 0.039, 1) + side('standard', 6, 15, 0.040, 1), versus='current')
  assert res['verdict'] == 'on', res


def test_a_small_shortfall_keeps_the_trial_going_and_then_keeps_the_current_model():
  res = score.compare(side('nnlc', 6, 15, 0.041, 1) + side('standard', 6, 15, 0.040, 1), versus='current')
  assert res['verdict'] == 'continue', res
  res = score.compare(side('nnlc', 15, 15, 0.041, 1) + side('standard', 15, 15, 0.040, 1), versus='current')
  assert res['verdict'] == 'off' and 'did not confirm' in res['why']


def test_a_clearly_worse_candidate_is_dropped_at_once():
  res = score.compare(side('nnlc', 6, 15, 0.050, 1) + side('standard', 6, 15, 0.040, 1), versus='current')
  assert res['verdict'] == 'off' and 'clearly worse' in res['why'] and res['worse_share'] >= 0.95


def test_one_bad_drive_is_not_clearly_worse():
  # five drives a touch better and one bad day: the resamples by drive disagree, so it is not thrown out yet
  nn = side('nnlc', 5, 15, 0.039, 1) + side('nnlc', 1, 15, 0.060, 1)
  res = score.compare(nn + side('standard', 6, 15, 0.040, 1), versus='current')
  assert res['error_ratio'] > 1.05 and res['worse_share'] < 0.95
  assert res['verdict'] == 'continue', res


def test_more_corrections_drop_a_candidate():
  res = score.compare(side('nnlc', 6, 15, 0.038, 12) + side('standard', 6, 15, 0.040, 1), versus='current')
  assert res['verdict'] == 'off' and 'corrections' in res['why']


CAND = {'file': 'personal-new.json', 'sha': 'new', 'time': 0, 'reference': 'reference-new.json'}


def candidate_state():
  return {'deployed': {'sha': 'abc', 'file': 'm.json'}, 'candidate': dict(CAND), 'mode': 'trial', 'pending_deploy': False,
          'trial': {}, 'verdicts': [{'time': 0, 'sha': 'abc', 'verdict': 'on', 'why': 'earlier'}],
          'trial_info': {'versus': 'current', 'nnlc': 'new', 'standard': 'abc'}}


def both_models(tmp_path, new_err, cur_err, n=6):
  routes = {}
  for i in range(n):
    routes[f'n{i}'] = write_segments(tmp_path, f'n{i}', [drive(15 * 60, err=new_err)],
                                     {'mode': 'nnlc', 'reason': 'trial', 'model_sha256': 'new'}, age_s=4 * 3600)
    routes[f'c{i}'] = write_segments(tmp_path, f'c{i}', [drive(15 * 60, err=cur_err)],
                                     {'mode': 'nnlc', 'reason': 'trial', 'model_sha256': 'abc'}, age_s=4 * 3600)
  return routes


def test_a_confirmed_candidate_becomes_the_model_that_is_on(tmp_path):
  state = candidate_state()
  service.update_trial(state, both_models(tmp_path, 0.036, 0.040))
  assert state['deployed']['sha'] == 'new' and state['previous_deployed']['sha'] == 'abc'
  assert state['candidate'] is None and state['mode'] == 'on' and state['pending_deploy']
  assert service.comma_config(state) == {'version': 1, 'mode': 'on', 'model': 'models/personal-new.json', 'model_sha256': 'new'}


def test_a_rejected_candidate_leaves_the_current_model_on(tmp_path):
  state = candidate_state()
  service.update_trial(state, both_models(tmp_path, 0.052, 0.040))
  assert state['deployed']['sha'] == 'abc' and state['candidate'] is None
  assert state['mode'] == 'on' and state['pending_deploy']      # the comma is told to stop alternating
  assert state['verdicts'][-1] == {**state['verdicts'][-1], 'sha': 'new', 'verdict': 'off'}


def test_driver_overrides_and_other_models_are_not_trial_drives(tmp_path):
  state = candidate_state()
  routes = {'x': write_segments(tmp_path, 'x', [drive(900)], {'mode': 'nnlc', 'reason': 'driver chose on', 'model_sha256': 'abc'}, 4 * 3600),
            'y': write_segments(tmp_path, 'y', [drive(900)], {'mode': 'standard', 'reason': 'trial', 'model_sha256': 'new'}, 4 * 3600),
            'z': write_segments(tmp_path, 'z', [drive(900)], {'mode': 'nnlc', 'reason': 'trial', 'model_sha256': 'older'}, 4 * 3600)}
  assert service.update_trial(state, routes) is False and not state['trial']


def test_the_comma_gets_both_models_during_the_trial():
  cfg = service.comma_config(candidate_state())
  assert cfg == {'version': 1, 'mode': 'trial', 'model': 'models/personal-new.json', 'model_sha256': 'new',
                 'baseline_model': 'models/m.json', 'baseline_sha256': 'abc'}


def test_late_segments_after_a_candidate_verdict_only_report(tmp_path):
  state = candidate_state()
  routes = both_models(tmp_path, 0.036, 0.040)
  service.update_trial(state, routes)
  state['pending_deploy'] = False
  routes['n0'] = write_segments(tmp_path, 'n0', [drive(15 * 60, err=0.09)] * 3, {'mode': 'nnlc', 'reason': 'trial', 'model_sha256': 'new'}, 4 * 3600)
  assert service.update_trial(state, routes) is True
  assert state['deployed']['sha'] == 'new' and state['pending_deploy'] is False and len(state['verdicts']) == 2


# ---------- when no training happens ----------
def on_state(**changes):
  return {'deployed': {'sha': 'abc', 'file': 'm.json'}, 'candidate': None, 'mode': 'on', 'last_train': 0, 'flat_runs': 0,
          'trained_minutes': 0.0, 'comma_trials_models': True, **changes}


def test_reasons_for_not_training(monkeypatch):
  monkeypatch.setattr(service, 'engaged_minutes', lambda routes: 100.0)
  at4 = datetime(2026, 12, 3, service.TRAIN_HOUR, 5)
  assert service.why_not_training(on_state(), {}, at4) is None
  assert 'on hold' in service.why_not_training(on_state(hold_training='lab test'), {}, at4)
  assert 'road trial' in service.why_not_training(on_state(candidate=dict(CAND), mode='trial'), {}, at4)
  assert 'cannot trial' in service.why_not_training(on_state(comma_trials_models=False), {}, at4)
  assert 'waiting for' in service.why_not_training(on_state(), {}, at4.replace(hour=service.TRAIN_HOUR + 3))
  assert 'last trained' in service.why_not_training(on_state(last_train=at4.timestamp() - 3600), {}, at4)
  assert 'new engaged minutes' in service.why_not_training(on_state(trained_minutes=90.0), {}, at4)
  # a model that was switched off is replaced and trialled against standard steering: no comma update needed
  assert service.why_not_training(on_state(mode='off', comma_trials_models=False), {}, at4) is None


# ---------- the model that is on is scored on every drive ----------
ON = {'mode': 'nnlc', 'reason': 'on', 'model_sha256': 'abc'}


def on_routes(tmp_path, errs):
  routes = {}
  for i, err in enumerate(errs):
    paths = []
    p = tmp_path / f'h{i:02d}--0.npz'
    np.savez_compressed(p, rows=drive(15 * 60, err=err), mode=json.dumps(ON), mtime=1000.0 + i, mode_end=-1.0)
    os.utime(p, (time.time() - 4 * 3600,) * 2)
    paths.append((0, p))
    routes[f'h{i:02d}'] = paths
  return routes


def test_drives_are_scored_while_the_model_is_on_and_a_stale_model_is_flagged(tmp_path):
  state = on_state(flat_runs=9, verdicts=[])
  service.update_health(state, on_routes(tmp_path, [0.040] * 12))
  assert len(state['on_drives']) == 12 and state['health'] is None       # not enough yet
  service.update_health(state, on_routes(tmp_path, [0.040] * 24))
  assert state['health']['degraded'] is False and state['health']['ratio'] == pytest.approx(1.0)
  assert state['flat_runs'] == 9
  service.update_health(state, on_routes(tmp_path, [0.040] * 24 + [0.050] * 12))
  assert state['health']['degraded'] is True and state['health']['ratio'] > 1.1
  assert state['flat_runs'] == 0                                           # nightly training again


def test_drives_of_other_models_or_standard_steering_do_not_count(tmp_path):
  state = on_state(verdicts=[])
  routes = {'a': write_segments(tmp_path, 'a', [drive(900)], {'mode': 'standard', 'reason': 'off', 'model_sha256': ''}, 4 * 3600),
            'b': write_segments(tmp_path, 'b', [drive(900)], {'mode': 'nnlc', 'reason': 'on', 'model_sha256': 'older'}, 4 * 3600),
            'c': write_segments(tmp_path, 'c', [drive(900)], {'mode': 'nnlc', 'reason': 'driver chose on', 'model_sha256': 'abc'}, 4 * 3600)}
  service.update_health(state, routes)
  assert list(state['on_drives']) == ['c']


def test_a_new_model_starts_its_health_record_over(tmp_path):
  state = on_state(verdicts=[])
  service.update_health(state, on_routes(tmp_path, [0.040] * 24))
  assert state['health'] is not None
  state['deployed'] = {'sha': 'new', 'file': 'n.json'}
  service.update_health(state, on_routes(tmp_path, [0.040] * 24))
  assert state['on_drives'] == {} and 'health' not in state


def test_old_drives_in_the_middle_keep_only_a_stub(tmp_path, monkeypatch):
  monkeypatch.setattr(service, 'KEEP_ON_DRIVES', 15)
  state = on_state(verdicts=[])
  routes = on_routes(tmp_path, [0.040] * 40)
  service.update_health(state, routes)
  kinds = [state['on_drives'][r]['mode'] for r in sorted(routes)]
  assert kinds == ['nnlc'] * 15 + ['old'] * 10 + ['nnlc'] * 15
  before = json.dumps(state['on_drives'], sort_keys=True)
  service.update_health(state, routes)                                     # and they are not scored again
  assert json.dumps(state['on_drives'], sort_keys=True) == before


# ---------- segments that could not be read ----------
@pytest.fixture
def store(tmp_path, monkeypatch):
  rlogs, rows = tmp_path / 'rlogs', tmp_path / 'rows'
  rlogs.mkdir()
  rows.mkdir()
  monkeypatch.setattr(service, 'RLOGS', rlogs)
  monkeypatch.setattr(service, 'ROWS', rows)
  monkeypatch.setattr(service, 'INDEX', tmp_path / 'extract_index.json')

  class Inline:
    def __init__(self, n):
      pass

    def __enter__(self):
      return self

    def __exit__(self, *a):
      return False

    def map(self, f, items):
      return [f(i) for i in items]
  monkeypatch.setattr(service, 'ProcessPoolExecutor', Inline)

  def add(seg, size=100):
    (rlogs / seg).mkdir(exist_ok=True)
    (rlogs / seg / 'rlog.zst').write_bytes(b'x' * size)
  return types.SimpleNamespace(rlogs=rlogs, rows=rows, add=add)


def good(path):
  return np.zeros((5, W), np.float32), None, 1.0, -1.0


def bad(path):
  raise OSError('cut off')


def test_a_failed_read_leaves_no_rows_and_is_tried_again(store, monkeypatch):
  store.add('r--0')
  monkeypatch.setattr(service, 'extract', bad)
  assert service.extract_new(now=1000.0) == 1
  assert not (store.rows / 'r--0.npz').exists()
  assert service.extract_new(now=1000.0 + 60) == 0                 # not every minute
  monkeypatch.setattr(service, 'extract', good)
  assert service.extract_new(now=1000.0 + service.RETRY_AFTER_S) == 1
  assert (store.rows / 'r--0.npz').exists()
  assert service.extract_new(now=1000.0 + 3 * service.RETRY_AFTER_S) == 0


def test_it_gives_up_after_some_tries_until_the_rlog_changes(store, monkeypatch):
  store.add('r--0')
  monkeypatch.setattr(service, 'extract', bad)
  tries = sum(service.extract_new(now=1000.0 + i * service.RETRY_AFTER_S) for i in range(12))
  assert tries == service.MAX_TRIES
  store.add('r--0', size=250)                                       # the copy has finished since
  monkeypatch.setattr(service, 'extract', good)
  assert service.extract_new(now=1000.0 + 13 * service.RETRY_AFTER_S) == 1
  assert (store.rows / 'r--0.npz').exists()


def test_an_rlog_that_grew_after_it_was_read_is_read_again(store, monkeypatch):
  store.add('r--0', size=100)
  monkeypatch.setattr(service, 'extract', good)
  assert service.extract_new(now=1000.0) == 1
  first = (store.rows / 'r--0.npz').stat().st_mtime_ns
  assert service.extract_new(now=1060.0) == 0
  store.add('r--0', size=900)                                       # it was still being copied the first time
  assert service.extract_new(now=1120.0) == 1
  assert (store.rows / 'r--0.npz').stat().st_mtime_ns >= first
  assert json.loads(service.INDEX.read_text())['r--0']['size'] == 900
