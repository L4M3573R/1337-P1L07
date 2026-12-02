"""Train and score NNLC models with the NNLC-FLM recipe: the one that made the model the car drives.

Until 2026-12-02 this trainer had its own recipe (predict the torque from the car's lateral response); the model on
the car (ba69adfcb19e) came from the PC lab's NNLC-FLM recipe, which scored 32 % better on 46 of 46 held-out drives, so
this trainer could never retrain it. The recipe, as the lab wrote it (/mnt/Projects/nnlc-lab/flm/learn_flm.py):

  1. Inputs are exactly what the car feeds the network (nnlc/feedforward.py): the request for after the delay
     (desiredCurvature * v^2) with its 0.3/0.2/0.1 s history, the logged desired jerk, the plan and roll.
  2. The target is the torque that was actually sent plus what it would have taken to close the remaining gap:
       y = applied(t) + (desired(t) - actual(t + lag)) / latAccelFactor
     so a model that leaves a tracking gap is pulled toward closing it, also on drives it steered itself.
  3. A moment is dropped if the driver touched anything (wheel torque over TOUCH, gas, brake) around it.
  4. The lag is measured on the training drives (the shift at which applied torque best explains the response).
  5. Early stopping validates on whole held-out segments, never on neighbouring moments.
  6. No left/right mirroring, so a pull to one side can be learned.

Model file format matches openpilot/starpilot/lateral/nnlc/model.py (sigmoid hidden layers, identity output).
"""
import hashlib
import json
import math
import time

import numpy as np

from extract import COL, E

G = 9.81
LAF, FRICTION, THRESH, JERK_GAIN = 2.963873863220215, 0.07813665270805359, 0.2, 0.3
HIDDEN = (32, 16)
TOUCH = 50.0            # driver steering torque: the level Hyundai's limiter reacts to, below 'pressed'
TOUCH_BEFORE_S = 1.0
TOUCH_AFTER_S = 1.0
LAGS = np.round(np.arange(0.0, 0.501, 0.05), 2)
CAR_JERK_GAIN = 0.4     # nnlc/feedforward.py JERK_GAIN
# How a candidate is judged (gate()): the same speed x curve bins for both models, every bin counting the same, so
# the long straights (nine tenths of all moments) cannot outvote the curves.
SPEED_BINS = (0.0, 10.0, 20.0, 99.0)   # m/s
CURVE_BINS = (0.0, 0.5, 1.5, 99.0)     # |desired lateral accel| m/s^2
MIN_BIN_MOMENTS = 500
MIN_DRIVE_MOMENTS = 200
T95 = {1: 12.71, 2: 4.30, 3: 3.18, 4: 2.78, 5: 2.57, 6: 2.45, 7: 2.36, 8: 2.31, 9: 2.26, 10: 2.23, 15: 2.13, 20: 2.09, 30: 2.04}


def has_recipe_columns(r) -> bool:
  return r.shape[1] > COL['laf']


# ---------- the formula the car falls back to (the guards' baseline) ----------
def formula_features(r):
  """(torque, lat accel, jerk, roll) at usable moments, from the car's actual response after its own delay: what
  StarPilot's linear feedforward is fitted on (fit_linear). Not the network's training data."""
  if len(r) < 40:
    return None
  t, ala, roll = r[:, COL['t']].astype(np.float64), r[:, COL['ala']], r[:, 3]
  out, v = r[:, COL['out']], r[:, 0]
  lag = float(np.round(np.median(r[:, COL['lag']]) / 0.05) * 0.05)  # the lat_delay the car used
  offs = [lag - 0.05, lag, lag + 0.05]
  ok = (r[:, COL['active']] > 0) & (r[:, COL['pressed']] == 0) & (r[:, COL['saturated']] == 0) & (np.abs(out) < 1.0) & (v > 4) & \
       (r[:, COL['steer_mode']] != 1) & (r[:, COL['drive_mode']] != 2)
  for o in offs:
    j = np.clip(np.searchsorted(t, t + o), 1, len(t) - 1)
    near = np.minimum(np.abs(t[j] - (t + o)), np.abs(t[j - 1] - (t + o)))
    ok &= (near < 0.06) & (t + o <= t[-1]) & (t + o >= t[0])
  if not ok.any():
    return None
  f = {o: np.interp(t + o, t, ala) for o in offs}
  la, jerk = f[lag], (f[lag + 0.05] - f[lag - 0.05]) / 0.1
  return out[ok], la[ok], jerk[ok], np.interp(t + lag, t, roll)[ok]


def linear_baseline(la, jerk, roll, inv_laf=1 / LAF, offset=0.0, friction=FRICTION):
  return (la - roll * G - offset) * inv_laf + np.interp(JERK_GAIN * jerk, [-THRESH, THRESH], [-friction, friction])


def fit_linear(la, jerk, roll, y):
  A = np.column_stack([la - roll * G, np.ones_like(la), np.interp(JERK_GAIN * jerk, [-THRESH, THRESH], [-1.0, 1.0])])
  k, c, fr = np.linalg.lstsq(A, y, rcond=None)[0]
  return k, -c / k, fr


def fit_formula(segments):
  parts = [p for p in (formula_features(r) for r in segments) if p is not None]
  if not parts:
    return 1 / LAF, 0.0, FRICTION
  y, la, jerk, roll = (np.concatenate([p[i] for p in parts]) for i in range(4))
  return tuple(float(c) for c in fit_linear(la, jerk, roll, y))


# ---------- the recipe ----------
def car_inputs(r):
  """The 18 network inputs as the car computes them (the stored first columns keep the delayed setpoint instead)."""
  x = r[:, :E].astype(np.float64).copy()
  x[:, 1] = r[:, COL['fdla']]
  x[:, 2] = CAR_JERK_GAIN * r[:, COL['djerk']]
  x[:, 4], x[:, 5], x[:, 6] = r[:, COL['fdla_30']], r[:, COL['fdla_20']], r[:, COL['fdla_10']]
  return x


def touched(r, before_s, after_s):
  """Any driver input within [t - before_s, t + after_s]."""
  t = r[:, COL['t']].astype(np.float64)
  hit = (r[:, COL['pressed']] > 0) | (np.abs(r[:, COL['driver_torque']]) > TOUCH) | (r[:, COL['gas']] > 0) | (r[:, COL['brake']] > 0)
  csum = np.r_[0, np.cumsum(hit)]
  lo, hi = np.searchsorted(t, t - before_s), np.searchsorted(t, t + after_s, side='right')
  return (csum[hi] - csum[lo]) > 0


def response(r, lag):
  """Actual lateral accel lag seconds later, and whether a sample was close enough to trust it."""
  t, ala = r[:, COL['t']].astype(np.float64), r[:, COL['ala']].astype(np.float64)
  j = np.clip(np.searchsorted(t, t + lag), 1, len(t) - 1)
  near = np.minimum(np.abs(t[j] - (t + lag)), np.abs(t[j - 1] - (t + lag))) < 0.06
  return np.interp(t + lag, t, ala), near & (t + lag <= t[-1])


def clean(r):
  """Engaged, not at the torque limit, moving, and not in Sport (heavier steering) or Smart (unmeasured)."""
  return ((r[:, COL['active']] > 0) & (r[:, COL['saturated']] == 0) & (r[:, 0] > 4) &
          (r[:, COL['steer_mode']] != 1) & (r[:, COL['drive_mode']] != 2))


def measure_lag(segments) -> float:
  """The shift at which the applied torque (plus roll) best explains the response, on the training drives."""
  scores = []
  for lag in LAGS:
    num = den = 0.0
    for r in segments:
      if len(r) < 40:
        continue
      resp, near = response(r, lag)
      ok = clean(r) & near & ~touched(r, TOUCH_BEFORE_S, lag + TOUCH_AFTER_S)
      if ok.sum() < 20:
        continue
      A = np.column_stack([r[ok, COL['applied']], r[ok, 3], np.ones(ok.sum())])
      coef, *_ = np.linalg.lstsq(A, resp[ok], rcond=None)
      res = resp[ok] - A @ coef
      num += float(res @ res)
      den += float(((resp[ok] - resp[ok].mean()) ** 2).sum())
    scores.append(1 - num / den if den else -np.inf)
  return float(LAGS[int(np.argmax(scores))])


def features(r, lag):
  """(car inputs, target, desired accel, desired jerk, roll, speed) for the usable moments of one segment."""
  if len(r) < 40 or not has_recipe_columns(r):
    return None
  resp, near = response(r, lag)
  laf = np.maximum(r[:, COL['laf']].astype(np.float64), 0.5)
  fdla = r[:, COL['fdla']].astype(np.float64)
  y = r[:, COL['applied']] + (fdla - resp) / laf
  ok = clean(r) & near & ~touched(r, TOUCH_BEFORE_S, lag + TOUCH_AFTER_S) & (np.abs(y) < 1.0)
  if not ok.any():
    return None
  x = car_inputs(r)
  return x[ok], y[ok], fdla[ok], r[ok, COL['djerk']].astype(np.float64), r[ok, 3].astype(np.float64), r[ok, 0].astype(np.float64)


def stack(parts):
  parts = [p for p in parts if p is not None]
  return [np.concatenate([p[i] for p in parts]) for i in range(6)] if parts else None


class MLP:
  def __init__(self, sizes, rng):
    self.W = [rng.normal(0, np.sqrt(1 / a), (a, b)) for a, b in zip(sizes[:-1], sizes[1:], strict=True)]
    self.b = [np.zeros(b) for b in sizes[1:]]

  def forward(self, x, keep=False):
    acts = [x]
    for i, (W, b) in enumerate(zip(self.W, self.b, strict=True)):
      x = x @ W + b
      if i < len(self.W) - 1:
        x = 1 / (1 + np.exp(-np.clip(x, -50, 50)))
      acts.append(x)
    return (x[:, 0], acts) if keep else x[:, 0]

  def grads(self, x, y, w):
    pred, acts = self.forward(x, keep=True)
    d = (2 * w * (pred - y) / w.sum())[:, None]
    gW, gb = [], []
    for i in range(len(self.W) - 1, -1, -1):
      gW.insert(0, acts[i].T @ d)
      gb.insert(0, d.sum(0))
      if i:
        d = (d @ self.W[i].T) * acts[i] * (1 - acts[i])
    return gW, gb


def train(x, y, groups, epochs=60, seed=0, log=print, sample_weight=None, hidden=HIDDEN):
  """groups: the segment each moment came from; one tenth of the segments are held out whole for early stopping
  (the same ones for the same groups and seed, whatever the weights or the network size).
  sample_weight: per-moment weight (a newer drive counting more), multiplied with the curve weight."""
  Wv = 1 + 3 * np.minimum(np.abs(x[:, 1]), 2.0)  # curves count more than long straights
  # the held-out segments are always weighed the same, so the losses of differently weighted runs can be compared
  W = Wv * sample_weight if sample_weight is not None else Wv
  mean, std = x.mean(0), x.std(0) + 1e-6
  Xn = (x - mean) / std
  rng = np.random.default_rng(seed)
  uniq = np.unique(groups)
  val_groups = rng.choice(uniq, size=max(1, len(uniq) // 10), replace=False)
  val = np.isin(groups, val_groups)
  net = MLP([x.shape[1], *hidden, 1], rng)
  params = net.W + net.b
  m1 = [np.zeros_like(p) for p in params]
  m2 = [np.zeros_like(p) for p in params]
  step, lr, best, best_state = 0, 3e-3, np.inf, None
  xt, yt, wt = Xn[~val], y[~val], W[~val]
  for ep in range(epochs):
    idx = rng.permutation(len(xt))
    for s in range(0, len(xt), 2048):
      j = idx[s:s + 2048]
      gW, gb = net.grads(xt[j], yt[j], wt[j])
      step += 1
      for k, g in enumerate(gW + gb):
        m1[k] = 0.9 * m1[k] + 0.1 * g
        m2[k] = 0.999 * m2[k] + 0.001 * g * g
        params[k] -= lr * (m1[k] / (1 - 0.9 ** step)) / (np.sqrt(m2[k] / (1 - 0.999 ** step)) + 1e-8)
    if ep in (epochs // 2, epochs * 3 // 4):
      lr *= 0.3
    loss = float(np.sum(Wv[val] * (net.forward(Xn[val]) - y[val]) ** 2) / Wv[val].sum()) if val.any() else 0.0
    if loss < best:
      best, best_state = loss, ([a.copy() for a in net.W], [a.copy() for a in net.b])
    if ep % 20 == 0:
      log(f'  epoch {ep} validation loss {loss:.5f}')
  net.W, net.b = best_state
  return net, mean, std, best


def model_document(net, mean, std, loss):
  layers = [{f'dense_{i}_W': W.T.tolist(), f'dense_{i}_b': b.tolist(), 'activation': 'σ' if i < len(net.W) - 1 else 'identity'}
            for i, (W, b) in enumerate(zip(net.W, net.b, strict=True))]
  return {'input_size': E, 'output_size': 1, 'input_mean': mean.tolist(), 'input_std': std.tolist(), 'model_test_loss': loss,
          'current_date_and_time': time.strftime('%Y-%m-%d_%H-%M-%S'), 'layers': layers}


def encode(doc) -> tuple[bytes, str]:
  raw = json.dumps(doc).encode()
  return raw, hashlib.sha256(raw).hexdigest()


def predict(doc, x):
  """Evaluate a model document exactly like the car does (minus the on-car guards)."""
  v = (x - np.ravel(doc['input_mean'])) / np.ravel(doc['input_std'])
  for layer in doc['layers']:
    W = np.asarray(next(val for k, val in layer.items() if k.endswith('_W'))).T
    b = np.ravel(next(val for k, val in layer.items() if k.endswith('_b')))
    v = v @ W + b
    if layer['activation'] != 'identity':
      v = 1 / (1 + np.exp(-np.clip(v, -50, 50)))
  return v[:, 0]


def guarded(pred, baseline, la):
  """The on-car guards (nnlc/feedforward.py): never weaker in tight curves, within 0.3 of the baseline."""
  blend = np.interp(np.abs(la), [1.5, 2.2], [0.0, 1.0])
  s = np.sign(la + 1e-12)
  weaker = baseline * s > pred * s
  pred = np.where(weaker, pred + blend * (baseline - pred), pred)
  return np.clip(np.clip(pred, baseline - 0.3, baseline + 0.3), -1, 1)


def on_car(doc, x, la, jerk, roll, formula):
  """What the car would send with this model: the network inside the guards around the fitted formula."""
  base = np.clip(linear_baseline(la, jerk, roll, *formula), -1, 1)
  return guarded(predict(doc, x), base, la), base


def median_miss(y, p):
  return float(np.median(np.abs(y - p)))


# ---------- judging a candidate ----------
def _t95(df: int) -> float:
  if df < 1:
    return float('inf')
  return T95.get(df) or T95[max(k for k in T95 if k <= df)]


def bin_of(v, la):
  """Speed x curve bin number of every moment."""
  return (np.searchsorted(SPEED_BINS, v, side='right') - 1) * 10 + (np.searchsorted(CURVE_BINS, np.abs(la), side='right') - 1)


def gate(test_drives, candidate, current, formula, accept_gain=0.02, worst_bin=1.05):
  """Is the candidate better than the current model on drives neither has trained on?

  test_drives: {route: stacked features()}. Both models are scored inside the car's guards against the recipe's
  target. Three things must hold:
    1. over the speed x curve bins with enough moments, each bin counting the same, the candidate's median miss is
       at least accept_gain lower (geometric mean of the per-bin ratios);
    2. no such bin is more than worst_bin worse (a gain on straights must not be paid for in curves);
    3. it is not chance: per drive, the curve-weighted miss is lower on average with 95 % confidence.
  Returns the numbers and 'accepted'. Without a current model the candidate must beat the formula the same way."""
  rows = {'cand': [], 'cur': [], 'bins': [], 'w': [], 'drive': []}
  for i, (_, f) in enumerate(sorted(test_drives.items())):
    if f is None or len(f[1]) < MIN_DRIVE_MOMENTS:
      continue
    x, y, la, jerk, roll, v = f
    cand, base = on_car(candidate, x, la, jerk, roll, formula)
    cur = on_car(current, x, la, jerk, roll, formula)[0] if current is not None else base
    rows['cand'].append(np.abs(cand - y))
    rows['cur'].append(np.abs(cur - y))
    rows['bins'].append(bin_of(v, la))
    rows['w'].append(1 + 3 * np.minimum(np.abs(la), 2.0))
    rows['drive'].append(np.full(len(y), i))
  if not rows['cand']:
    return {'accepted': False, 'why': 'no test drive with enough clean moments', 'drives': 0}
  cand, cur, bins, w, drive = (np.concatenate(rows[k]) for k in ('cand', 'cur', 'bins', 'w', 'drive'))
  per_bin = {}
  for b in np.unique(bins):
    m = bins == b
    if m.sum() >= MIN_BIN_MOMENTS:
      per_bin[f'{int(b):02d}'] = {'moments': int(m.sum()), 'candidate': float(np.median(cand[m])), 'current': float(np.median(cur[m]))}
  ratios = [b['candidate'] / max(b['current'], 1e-9) for b in per_bin.values()]
  balanced = float(np.exp(np.mean(np.log(ratios)))) if ratios else float('nan')
  diffs = []
  for d in np.unique(drive):
    m = drive == d
    diffs.append(float(np.sum(w[m] * (cand[m] - cur[m])) / np.sum(w[m])))
  diffs = np.array(diffs)
  n = len(diffs)
  half = _t95(n - 1) * diffs.std(ddof=1) / math.sqrt(n) if n > 1 else float('inf')
  result = {'drives': n, 'moments': int(len(cand)), 'balanced_ratio': balanced, 'bins': per_bin,
            'worst_bin_ratio': float(max(ratios)) if ratios else float('nan'),
            'per_drive_mean_change': float(diffs.mean()), 'per_drive_ci95': [float(diffs.mean() - half), float(diffs.mean() + half)],
            'better_drives': int((diffs < 0).sum()), 'median_miss': {'candidate': float(np.median(cand)), 'current': float(np.median(cur))}}
  if not ratios:
    result.update(accepted=False, why='no speed and curve bin with enough moments')
  elif not balanced <= 1 - accept_gain:
    result.update(accepted=False, why=f'gain {100 * (1 - balanced):.1f} % is under {100 * accept_gain:.0f} %')
  elif result['worst_bin_ratio'] > worst_bin:
    result.update(accepted=False, why=f"one speed and curve bin got {100 * (result['worst_bin_ratio'] - 1):.0f} % worse")
  elif not diffs.mean() + half < 0:
    result.update(accepted=False, why='the gain is not consistent across drives (could be chance)')
  else:
    result.update(accepted=True, why=f'{100 * (1 - balanced):.1f} % lower miss, better on {result["better_drives"]} of {n} drives')
  return result
