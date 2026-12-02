"""On-road A/B scoring of trial drives: the challenger's drives against the reference's drives of the same trial.

Two kinds of trial (compare(versus=...)):
  'standard'  a first personal model against StarPilot's standard steering: it must track clearly better.
  'current'   a new candidate against the personal model already driving (2026-12-02): the candidate has already
              beaten it on unseen drives offline (learn.gate), so the road only has to confirm it is not worse.
              Drive-by-drive alternation cannot do more: two halves of the SAME model's 14 trial drives differed by
              0.76x to 1.30x in tracking error, so a few per cent between two good models is invisible in a week.
In both the sides are labelled 'nnlc' (challenger) and 'standard' (reference).

Per drive (route): engaged hands-off minutes, tracking error |desired - actual| lateral accel, corrections by the
driver per engaged hour and time at the torque limit. Drives on different roads are compared fairly by weighting the
same speed x curve-strength bins (tracking) and the same speed bins (corrections) for both sides.

A correction (v2, 2026-12-01) is the driver holding the wheel for CORRECTION_S or longer above CORRECTION_MIN_SPEED,
after CORRECTION_QUIET_S hands-off, with no blinker from BLINKER_BEFORE_S before the hold to BLINKER_AFTER_S after it.
v1 counted every 0.5 s of steeringPressed at any speed: on the 2026-11-17..24 trial two thirds of those were under
25 mph (turns, parking lots, pulling out) and only a third lasted 2 s, lane-change nudges counted too, and the rate
was never matched by road type. That count alone switched a model off whose tracking was 18 % better.
"""
import math
import random

import numpy as np

from extract import COL

VERSION = 2                            # a stored drive score of another version is recomputed
SPEED_BINS = (0, 11.2, 22.4, 99)       # m/s: city, suburban, highway
CURVE_BINS = (0, 0.3, 1.0, 1.8, 99)    # |desired lateral accel| m/s^2
MIN_DRIVES, MIN_MINUTES = 5, 45
MAX_TRIAL_DRIVES = 15
BETTER, WORSE = 0.97, 1.03
HZ = 20
CORRECTION_S = 1.0                     # the wheel held this long
LONG_CORRECTION_S = 3.0                # reported next to it: a real takeover of the steering
CORRECTION_QUIET_S = 1.0               # hands-off this long before the hold (a resting hand flickers)
CORRECTION_MIN_SPEED = SPEED_BINS[1]   # 25 mph: under it the driver steers turns, lots and pull-outs anyway
BLINKER_BEFORE_S, BLINKER_AFTER_S = 3.0, 1.0
MIN_BIN_HOURS = 0.2                    # a speed bin counts for corrections once both sides drove it this long
MORE, MANY_MORE = (1.25, 1.0), (1.5, 2.0)   # (factor, plus per hour): more corrections / clearly worse
SURE_Z = 2.0                           # and only when the difference is this many standard errors (about 97.5 %)
# candidate against the current personal model
CLEARLY_WORSE, SURE_WORSE = 1.05, 0.95  # tracking this much worse, in this share of resamples by drive: rejected
RESAMPLES = 400
# health of the model that is on: its latest drives against its first ones
HEALTH_DRIVES, HEALTH_MIN_DRIVES, HEALTH_MIN_MINUTES = 15, 10, 120
HEALTH_WORSE = 1.10


def _runs(flag: np.ndarray) -> list[tuple[int, int]]:
  """[(start, length)] of every run of True."""
  if not len(flag):
    return []
  edges = np.flatnonzero(np.diff(np.concatenate(([0], flag.astype(np.int8), [0]))))
  return [(int(a), int(b - a)) for a, b in zip(edges[::2], edges[1::2])]


def corrections(rows: np.ndarray) -> dict[str, list[float]]:
  """{speed bin: [engaged rows, corrections, long corrections]} for the bins at or above CORRECTION_MIN_SPEED."""
  v = rows[:, COL['v']]
  active, pressed = rows[:, COL['active']] > 0, rows[:, COL['pressed']] > 0
  blinker = rows[:, COL['blinker']] > 0 if rows.shape[1] > COL['blinker'] else np.zeros(len(rows), bool)
  out = {}
  for i in range(len(SPEED_BINS) - 1):
    if SPEED_BINS[i] >= CORRECTION_MIN_SPEED:
      out[str(i)] = [int((active & (v >= SPEED_BINS[i]) & (v < SPEED_BINS[i + 1])).sum()), 0, 0]
  quiet, before, after = int(CORRECTION_QUIET_S * HZ), int(BLINKER_BEFORE_S * HZ), int(BLINKER_AFTER_S * HZ)
  for start, length in _runs(pressed):
    if length < CORRECTION_S * HZ or start == 0 or not active[start - 1] or v[start] < CORRECTION_MIN_SPEED:
      continue
    if pressed[max(start - quiet, 0):start].any() or blinker[max(start - before, 0):start + length + after].any():
      continue
    key = str(int(np.searchsorted(SPEED_BINS, v[start], side='right')) - 1)
    if key in out:
      out[key][1] += 1
      out[key][2] += int(length >= LONG_CORRECTION_S * HZ)
  return out


def drive_stats(rows: np.ndarray) -> dict:
  v, dla, ala = rows[:, COL['v']], rows[:, COL['dla']], rows[:, COL['ala']]
  active, pressed, sat = rows[:, COL['active']] > 0, rows[:, COL['pressed']] > 0, rows[:, COL['saturated']] > 0
  hands_off = active & ~pressed
  bins = {}
  for i in range(len(SPEED_BINS) - 1):
    for j in range(len(CURVE_BINS) - 1):
      m = hands_off & (v >= SPEED_BINS[i]) & (v < SPEED_BINS[i + 1]) & (np.abs(dla) >= CURVE_BINS[j]) & (np.abs(dla) < CURVE_BINS[j + 1])
      if m.any():
        bins[f'{i}{j}'] = [int(m.sum()), float(np.abs(dla[m] - ala[m]).sum())]  # count, error sum
  sport = float((rows[:, COL['steer_mode']] == 1).mean()) if len(rows) else 0.0
  smart = float((rows[:, COL['drive_mode']] == 2).mean()) if len(rows) else 0.0
  corr = corrections(rows)
  return {'engaged_min': float(active.sum() / HZ / 60), 'overrides': int(sum(c[1] for c in corr.values())),
          'saturated_s': float((sat & active).sum() / HZ), 'bins': bins, 'corrections': corr,
          'sport_share': sport, 'smart_share': smart}


def correction_rates(side: dict[str, list[dict]]) -> dict:
  """Corrections per engaged hour for both sides over the speed bins both drove, and how sure the difference is."""
  pooled = {m: {} for m in side}
  for m in side:
    for d in side[m]:
      for k, (rows, count, long_count) in d.get('corrections', {}).items():
        r, c, lc = pooled[m].get(k, (0, 0, 0))
        pooled[m][k] = (r + rows, c + count, lc + long_count)
  hours = {m: {k: r / HZ / 3600 for k, (r, _, _) in pooled[m].items()} for m in side}
  common = [k for k in hours['nnlc'] if min(hours['nnlc'][k], hours['standard'].get(k, 0.0)) >= MIN_BIN_HOURS]
  weight = {k: hours['nnlc'][k] + hours['standard'][k] for k in common}
  total = sum(weight.values())
  if not total:
    return {'per_hour': {m: None for m in side}, 'long_per_hour': {m: None for m in side}, 'z': 0.0, 'counted': {m: 0 for m in side}}
  rate = {m: sum(weight[k] * pooled[m][k][1] / hours[m][k] for k in common) / total for m in side}
  long_rate = {m: sum(weight[k] * pooled[m][k][2] / hours[m][k] for k in common) / total for m in side}
  # a count is Poisson: its variance is the count itself (at least one, so an empty side is not "certain")
  var = {m: sum((weight[k] / hours[m][k]) ** 2 * max(pooled[m][k][1], 1) for k in common) / total ** 2 for m in side}
  z = (rate['nnlc'] - rate['standard']) / math.sqrt(var['nnlc'] + var['standard'])
  return {'per_hour': rate, 'long_per_hour': long_rate, 'z': z, 'counted': {m: sum(pooled[m][k][1] for k in common) for m in side}}


def pooled_bins(drives: list[dict]) -> dict:
  pooled = {}
  for d in drives:
    for k, (count, err_sum) in d['bins'].items():
      c, e = pooled.get(k, (0, 0.0))
      pooled[k] = (c + count, e + err_sum)
  return pooled


def tracking_errors(a: list[dict], b: list[dict]) -> tuple[float, float] | None:
  """Mean tracking error of both sides over the speed x curve bins both drove, weighted the same for both."""
  pa, pb = pooled_bins(a), pooled_bins(b)
  common = [k for k in pa if k in pb and min(pa[k][0], pb[k][0]) >= 200]
  weight = {k: pa[k][0] + pb[k][0] for k in common}
  total = sum(weight.values())
  if not total:
    return None
  return (sum(weight[k] * pa[k][1] / pa[k][0] for k in common) / total,
          sum(weight[k] * pb[k][1] / pb[k][0] for k in common) / total)


def worse_share(a: list[dict], b: list[dict], seed: int = 0) -> float | None:
  """In what share of resamples (whole drives drawn again, with replacement) side a tracks worse than side b."""
  if not a or not b:
    return None
  rng = random.Random(seed)
  worse = done = 0
  for _ in range(RESAMPLES):
    errs = tracking_errors([rng.choice(a) for _ in a], [rng.choice(b) for _ in b])
    if errs is not None and errs[1] > 0:
      done += 1
      worse += errs[0] > errs[1]
  return worse / done if done else None


def compare(drives: list[dict], versus: str = 'standard') -> dict:
  """drives: [{'mode': 'nnlc'|'standard', **drive_stats}]. Returns the trial verdict and numbers ('on': the challenger
  wins). versus: what the reference side is, see the top of this file."""
  side = {m: [d for d in drives if d['mode'] == m] for m in ('nnlc', 'standard')}
  n = {m: len(side[m]) for m in side}
  minutes = {m: sum(d['engaged_min'] for d in side[m]) for m in side}
  errs = tracking_errors(side['nnlc'], side['standard'])
  err = {'nnlc': errs[0], 'standard': errs[1]} if errs else {'nnlc': None, 'standard': None}
  corr = correction_rates(side)
  per_hour = corr['per_hour']
  sat_share = {m: sum(d['saturated_s'] for d in side[m]) / max(minutes[m] * 60, 1e-6) for m in side}
  result = {'drives': n, 'engaged_min': minutes, 'tracking_error': err, 'overrides_per_hour': per_hour,
            'long_overrides_per_hour': corr['long_per_hour'], 'overrides_counted': corr['counted'], 'overrides_z': corr['z'],
            'saturated_share': sat_share, 'score_version': VERSION, 'versus': versus}
  name = 'personal model' if versus == 'standard' else 'new model'
  enough = all(n[m] >= MIN_DRIVES and minutes[m] >= MIN_MINUTES for m in side) and err['standard']
  if not enough:
    too_long = min(n.values()) >= MAX_TRIAL_DRIVES
    result['verdict'] = 'off' if too_long else 'continue'
    result['why'] = 'no clear result after many drives' if too_long else 'collecting'
    return result
  ratio = err['nnlc'] / err['standard']

  def more(rule) -> bool:
    """The challenger's drives needed more corrections, by this margin and beyond chance."""
    if per_hour['nnlc'] is None:
      return False
    return per_hour['nnlc'] > per_hour['standard'] * rule[0] + rule[1] and corr['z'] >= SURE_Z
  sat_ok = sat_share['nnlc'] <= sat_share['standard'] * 1.2 + 0.005
  result['error_ratio'] = ratio
  if versus == 'current':
    share = worse_share(side['nnlc'], side['standard'])
    result['worse_share'] = share
    if ratio >= CLEARLY_WORSE and share is not None and share >= SURE_WORSE:
      result['verdict'], result['why'] = 'off', 'new model tracked clearly worse on the road'
    elif more(MANY_MORE):
      result['verdict'], result['why'] = 'off', 'new model needed clearly more corrections'
    elif ratio <= 1.0 and not more(MORE) and sat_ok:
      result['verdict'], result['why'] = 'on', 'the road confirms the new model: tracking at least as good, no more corrections'
    elif min(n.values()) >= MAX_TRIAL_DRIVES:
      result['verdict'], result['why'] = 'off', 'the road did not confirm the new model after many drives'
    else:
      result['verdict'], result['why'] = 'continue', 'not confirmed by the road yet'
    return result
  if ratio <= BETTER and not more(MORE) and sat_ok:
    result['verdict'], result['why'] = 'on', f'{name} tracked better without more corrections'
  elif ratio >= WORSE or more(MANY_MORE):
    result['verdict'], result['why'] = 'off', (f'{name} tracked worse on the road' if ratio >= WORSE else
                                               f'{name} needed clearly more corrections')
  elif min(n.values()) >= MAX_TRIAL_DRIVES:
    result['verdict'], result['why'] = 'off', 'no clear gain after many drives'
  else:
    result['verdict'], result['why'] = 'continue', 'too close to call yet'
  return result


def health(drives: list[dict]) -> dict | None:
  """How the model that is on is doing lately: its newest drives against its first ones (drives: its scored drives,
  each with 'time'). None until there are enough of both. 'degraded' means clearly worse tracking than when it
  started (tires, alignment, season, a StarPilot update): reported, and the trainer goes back to nightly training."""
  drives = sorted((d for d in drives if d.get('mode') == 'nnlc'), key=lambda d: d.get('time', 0.0))
  if len(drives) < 2 * HEALTH_MIN_DRIVES:
    return None
  n = min(HEALTH_DRIVES, len(drives) // 2)
  first, latest = drives[:n], drives[-n:]
  minutes = {'first': sum(d['engaged_min'] for d in first), 'latest': sum(d['engaged_min'] for d in latest)}
  errs = tracking_errors(latest, first)
  if errs is None or min(minutes.values()) < HEALTH_MIN_MINUTES or not errs[1]:
    return None
  rates = correction_rates({'nnlc': latest, 'standard': first})
  ratio, share = errs[0] / errs[1], worse_share(latest, first)
  return {'drives': n, 'engaged_min': minutes, 'tracking_error': {'latest': errs[0], 'first': errs[1]}, 'ratio': ratio,
          'worse_share': share, 'corrections_per_hour': {'latest': rates['per_hour']['nnlc'], 'first': rates['per_hour']['standard']},
          'degraded': bool(ratio >= HEALTH_WORSE and share is not None and share >= SURE_WORSE)}
