"""Trial scoring: what counts as a correction, the fair comparison, late segments and the verdict being applied once."""
import json
import os
import sys
import time
import types

import numpy as np
import pytest

sys.modules.setdefault('logs', types.SimpleNamespace(events=None, feature_event=None))   # no capnp needed for these tests
os.environ.setdefault('NNLC_DATA', '/tmp/nnlc-test-unused')
import score
from extract import COL, E, EXTRA

W = E + len(EXTRA)
MPH = 0.44704


def drive(seconds, mph=60.0, err=0.03):
  r = np.zeros((int(seconds * 20), W), np.float32)
  r[:, COL['v']] = mph * MPH
  r[:, COL['active']] = 1
  r[:, COL['dla']] = 0.5
  r[:, COL['ala']] = 0.5 - err
  return r


def press(r, at_s, for_s):
  r[int(at_s * 20):int((at_s + for_s) * 20), COL['pressed']] = 1


def blink(r, at_s, for_s):
  r[int(at_s * 20):int((at_s + for_s) * 20), COL['blinker']] = 1


def count(r):
  return sum(c[1] for c in score.corrections(r).values())


def test_a_held_wheel_at_speed_is_a_correction():
  r = drive(60)
  press(r, 20, 1.5)
  assert count(r) == 1
  assert score.drive_stats(r)['overrides'] == 1


def test_a_short_touch_is_not():
  r = drive(60)
  press(r, 20, 0.6)   # the old rule counted this
  assert count(r) == 0


def test_under_25_mph_is_the_drivers_own_steering():
  r = drive(60, mph=18)
  press(r, 20, 4)
  assert count(r) == 0


def test_a_lane_change_nudge_is_not_a_correction():
  r = drive(60)
  blink(r, 18, 6)
  press(r, 20, 2)
  assert count(r) == 0
  r = drive(60)
  blink(r, 17.5, 1)    # blinker off 1.5 s before the nudge: still the lane change
  press(r, 20, 2)
  assert count(r) == 0
  r = drive(60)
  blink(r, 5, 2)       # long over
  press(r, 20, 2)
  assert count(r) == 1


def test_a_flickering_hand_counts_once_at_most():
  r = drive(60)
  press(r, 20, 0.3)
  press(r, 20.5, 2)    # 0.2 s after the last touch: not a fresh hands-off start
  assert count(r) == 0
  press(r, 40, 3.5)
  c = score.corrections(r)
  assert sum(x[1] for x in c.values()) == 1 and sum(x[2] for x in c.values()) == 1   # and it is a long one


def test_rows_without_the_blinker_column_still_score():
  r = drive(60)[:, :W - 1]
  press(r, 20, 2)
  assert count(r) == 1


def side(mode, n, minutes, err, presses_each=0, mph=60.0):
  out = []
  for _ in range(n):
    r = drive(minutes * 60, mph=mph, err=err)
    for k in range(presses_each):
      press(r, 30 + 40 * k, 1.5)
    out.append({**score.drive_stats(r), 'mode': mode})
  return out


def test_better_tracking_without_more_corrections_turns_it_on():
  res = score.compare(side('nnlc', 6, 15, 0.030, 2) + side('standard', 6, 15, 0.040, 2))
  assert res['verdict'] == 'on', res


def test_the_1124_case_a_few_more_wheel_touches_do_not_switch_off_a_better_model():
  # 18 % better tracking; the personal side has a handful more corrections, well inside chance
  res = score.compare(side('nnlc', 8, 12, 0.037, 2) + side('standard', 7, 14, 0.0455, 1))
  assert res['error_ratio'] < 0.9
  assert res['verdict'] != 'off', res


def test_clearly_more_corrections_switch_it_off_even_with_better_tracking():
  res = score.compare(side('nnlc', 6, 15, 0.030, 12) + side('standard', 6, 15, 0.040, 1))
  assert res['verdict'] == 'off' and 'corrections' in res['why'], res


def test_worse_tracking_switches_it_off():
  res = score.compare(side('nnlc', 6, 15, 0.045, 0) + side('standard', 6, 15, 0.040, 0))
  assert res['verdict'] == 'off' and 'tracked worse' in res['why']


def test_corrections_are_compared_on_the_roads_both_sides_drove():
  # the personal side also drove an hour of suburban road full of corrections the standard side never drove:
  # only the shared highway bin is compared
  nn = side('nnlc', 6, 15, 0.030, 1) + side('nnlc', 2, 30, 0.030, 20, mph=40)
  res = score.compare(nn + side('standard', 6, 15, 0.040, 1))
  assert res['overrides_per_hour']['nnlc'] == pytest.approx(res['overrides_per_hour']['standard'])


# ---- the service: late segments, settle time, verdict once ----
import service


def write_segments(tmp_path, route, rows_list, mode, age_s):
  paths = []
  for n, rows in enumerate(rows_list):
    p = tmp_path / f'{route}--{n}.npz'
    np.savez_compressed(p, rows=rows, mode=json.dumps(mode), mtime=time.time() - age_s, mode_end=-1.0)
    os.utime(p, (time.time() - age_s, time.time() - age_s))
    paths.append((n, p))
  return paths


def new_state(mode='trial', verdicts=()):
  return {'deployed': {'sha': 'abc', 'file': 'm.json'}, 'mode': mode, 'pending_deploy': False, 'trial': {}, 'verdicts': list(verdicts)}


TRIAL = {'mode': 'nnlc', 'reason': 'trial', 'model_sha256': 'abc'}


def test_a_drive_is_not_scored_while_segments_are_still_arriving(tmp_path):
  state = new_state()
  routes = {'r1': write_segments(tmp_path, 'r1', [drive(60)] * 4, TRIAL, age_s=600)}
  assert service.update_trial(state, routes) is False and not state['trial']
  for _, p in routes['r1']:
    os.utime(p, (time.time() - 4 * 3600,) * 2)
  assert service.update_trial(state, routes) is True
  assert state['trial']['r1']['segments'] == 4


def test_a_drive_with_a_hole_waits_unless_the_puller_skipped_it_as_parked(tmp_path, monkeypatch):
  paths = write_segments(tmp_path, 'r1', [drive(60)] * 4, TRIAL, age_s=4 * 3600)
  holed = {'r1': [paths[0], paths[2], paths[3]]}
  monkeypatch.setattr(service, 'parked_segments', lambda: set())
  assert service.update_trial(new_state(), holed) is False        # segment 1 may still be on its way
  monkeypatch.setattr(service, 'parked_segments', lambda: {'r1--1'})
  assert service.update_trial(new_state(), holed) is True         # the car stood still in it: it will never come
  monkeypatch.setattr(service, 'parked_segments', lambda: None)
  assert service.update_trial(new_state(), holed) is True         # no list to check against: the quiet time decides


def test_late_segments_rescore_the_drive(tmp_path):
  state = new_state()
  paths = write_segments(tmp_path, 'r1', [drive(120)] * 6, TRIAL, age_s=4 * 3600)
  service.update_trial(state, {'r1': paths[:2]})
  assert state['trial']['r1']['engaged_min'] == pytest.approx(4.0)
  service.update_trial(state, {'r1': paths})
  assert state['trial']['r1']['engaged_min'] == pytest.approx(12.0)


def many(tmp_path, n_err, s_err, n_presses=0):
  routes = {}
  for i in range(6):
    r = drive(15 * 60, err=n_err)
    for k in range(n_presses):
      press(r, 30 + 40 * k, 1.5)
    routes[f'n{i}'] = write_segments(tmp_path, f'n{i}', [r], TRIAL, age_s=4 * 3600)
    routes[f's{i}'] = write_segments(tmp_path, f's{i}', [drive(15 * 60, err=s_err)], {**TRIAL, 'mode': 'standard'}, age_s=4 * 3600)
  return routes


def test_the_first_verdict_is_applied(tmp_path):
  state = new_state()
  service.update_trial(state, many(tmp_path, 0.030, 0.040))
  assert state['mode'] == 'on' and state['pending_deploy'] and state['verdicts'][-1]['verdict'] == 'on'


def test_a_rescore_after_the_verdict_only_reports(tmp_path):
  # the model was switched off (2026-11-24); the corrected scoring says on: the car must stay off until the driver decides
  state = new_state(mode='off', verdicts=[{'time': 0, 'sha': 'abc', 'verdict': 'off', 'why': 'old rule'}])
  assert service.update_trial(state, many(tmp_path, 0.030, 0.040)) is True
  assert state['last_trial_result']['verdict'] == 'on'
  assert state['mode'] == 'off' and state['pending_deploy'] is False and len(state['verdicts']) == 1


def test_old_scores_are_recomputed_and_not_mixed(tmp_path):
  state = new_state(mode='off', verdicts=[{'time': 0, 'sha': 'abc', 'verdict': 'off', 'why': 'old rule'}])
  routes = many(tmp_path, 0.030, 0.040)
  state['trial'] = {r: {'engaged_min': 4.0, 'overrides': 30, 'saturated_s': 0.0, 'bins': {}, 'mode': 'nnlc'} for r in routes}
  service.update_trial(state, routes)
  assert all(d['score_version'] == score.VERSION for d in state['trial'].values())
  assert state['last_trial_result']['waiting'] == 0


def test_no_trial_no_verdict_nothing_happens(tmp_path):
  state = new_state(mode='on')   # switched on by hand, never judged
  assert service.update_trial(state, many(tmp_path, 0.030, 0.040)) is False


def test_a_failed_state_write_leaves_no_temp_file(tmp_path):
  with pytest.raises(TypeError):
    service.save_json(tmp_path / 'state.json', {'x': object()})
  assert list(tmp_path.iterdir()) == []
