"""Self-learning fuel efficiency, the judging half: which variant of each experiment (experiment.py) used the least fuel.

Fuel is the BlueDriver's measured gallons per stretch, adjusted for the hybrid battery (charge used is fuel spent
earlier, charge gained is fuel banked: ledger.GAL_PER_BATTERY_KWH), then corrected for the road and the speed change:
the fuel a stretch spent (or saved) climbing (its height change, from the pitch) and changing speed (half the change of
speed squared) is removed, at costs fitted on every stored stretch (fuel = a * metres + b * climb + c * speed change), so
a variant is not flattered by happening to run slightly downhill or by ending slower. Two ways of scoring a variant:
  - steady situations (hills, cruise, Pulse and Glide, following, EV): gallons per mile over its stretches;
  - launches and speeding up: gallons per mile over a fixed distance from where each episode began (WINDOW_M), so a
    gentle start is not flattered by covering less road in the same time.
Fair comparisons (2026-11-15):
  - season: only runs from the same outside-temperature band as the newest drive count (SEASON_BANDS, the BlueDriver's
    ambient reading), so summer runs are never weighed against winter ones;
  - curves: each variant's fuel and time are taken per curve class (straight / gentle curves / curvy, from the yaw
    rate) and weighted alike for every variant, over the classes every variant has driven;
  - climate (2026-11-16): the same for the climate band (off / heat / cool / mild, from the car's setpoint against the
    outside temperature, car_signals.climate_band), crossed with the curve class, so a variant that happened to run
    with the heat on is not weighed against one that ran with it off. Stretches recorded before the band are 'unknown'
    climate and keep their curve class alone.
A variant qualifies when every variant has enough measurements (MIN_MILES / MIN_EPISODES), it beats the baseline (the
comma's normal driving) by MIN_GAIN and stays ahead of it in CONFIDENCE of bootstrap resamples. Which qualifying variant
is used weighs fuel against time: time-free savings always, then the driver's budget (experiment.TIME_BUDGET_S_PER_H)
is spent across all situations on the steps that save the most fuel per extra minute, so the minutes go where they
pay most and a dearer step that adds little is left out (diminishing returns). A step must also save at least
MIN_GAL_PER_MINUTE per extra minute, budget left or not: below that the time is not worth the fuel.
The winners go to <efficiency>/experiments.json, which the planner's experimenter reads at the start of each drive.
"""
from __future__ import annotations

import json
import math
import random
import statistics
from pathlib import Path
from typing import NamedTuple

import numpy as np

from openpilot.starpilot.efficiency.dials import (ACCELERATE_CONTEXTS, DIALS, EXPLOIT, Situation, blocked_by_veto, decode,
                                                  encode, is_dial_variant, new_situation, normalized,
                                                  pulse_glide_band_allowed, season_state, state_doc, step_back,
                                                  vetoed_values)
from openpilot.starpilot.efficiency.experiment import (ACCELERATE_ENGINE, ACCELERATE_EV, CATEGORIES, MPH, POOLED,
                                                       POOLED_CONTEXT, TIME_BUDGET_S_PER_H, VETO_LIMIT, load_vetoes,
                                                       outside_band)
from openpilot.starpilot.efficiency.ledger import BATTERY_KWH, GAL_PER_BATTERY_KWH
from openpilot.starpilot.efficiency.learner import REGEN_ROUND_TRIP, WHEEL_J_PER_GAL

METERS_PER_MILE = 1609.344
MIN_MILES = 3.0          # per variant, steady situations
MIN_EPISODES = 8         # per variant, launches and speeding up
MIN_GAIN = 0.03          # 3 % less fuel than the baseline
CONFIDENCE = 0.8
RESAMPLES = 400
WINDOW_M = {'launch': 400.0, 'accelerate': 600.0}
# Stops are judged per stop, on the energy the car measured, not on fuel per mile (2026-11-25): a stop covers ~0.03 mi
# (6 mi a side was ~200 stops per setting), it burns almost no fuel either way, and what a stop setting changes lands in
# the battery, which the coarse charge reading (2.5 % steps) cannot resolve. Per stop: the energy lost on the way from
# first sight to standstill = the kinetic energy at the start + what the powertrain pushed + the climb, less what regen
# put back after the battery round trip, in gallons at the wheels.
PER_EPISODE = set(WINDOW_M) | {'stop', 'approach'}
# Closing on a slower car is scored the same way over a fixed stretch of road from where it began (lifting early ends
# the approach later, so the episode itself is not a fair length): the energy lost over the first APPROACH_WINDOW_M.
APPROACH_WINDOW_M = 500.0
# physics fallback for the corrections (until enough stretches to fit them): a 1450 kg car at 30 % engine-to-wheel
MASS_KG, G, ETA, J_PER_GAL = 1450.0, 9.81, 0.30, 121.3e6
DEFAULT_CLIMB = MASS_KG * G / (ETA * J_PER_GAL)   # gallons per metre climbed (about 0.0004)
DEFAULT_SPEED = MASS_KG / (ETA * J_PER_GAL)       # gallons per (m/s)^2 of half-speed-squared gained
MIN_FIT_STRETCHES = 300
SEASON_BANDS = ((10.0, 'cold'), (22.0, 'mild'), (math.inf, 'warm'))   # outside temperature, C: upper bound, name
STRATUM_MIN_MILES = 0.5   # a curve class counts only when every variant drove at least this much of it
STRATUM_MIN_EPISODES = 2
# Speed is part of the road too (2026-12-01): since the situations were pooled over every speed (11-25) a setting that
# happened to run less at 70+ mph looked like a saving. The first dial "win" (hold d0.50: 8.5 % less fuel, 99 % sure)
# was 2.1 % on the 60-70 mph both sides drove: the normal side had 3.2 mi at 70+ (2.44 gal/100 mi against 1.90), the
# probe none. Steady stretches are classed by their own speed, speeding up, stops and approaches by the speed they
# began at; a launch always begins at rest. Tests whose setting is itself a speed (SETS_SPEED, each learned per speed
# band already) are not classed: driving slower is what they try.
SETS_SPEED = ('cruise', 'uphill', 'downhill')
SPEED_CLASSES = ((30.0, '<30'), (45.0, '30-45'), (60.0, '45-60'), (70.0, '60-70'), (math.inf, '70+'))   # mph: upper bound, name
JUDGE_FROM = '20261118'  # road tests count from this drive date: the first with the zeroed pitch, veto bounds and carried budget
MIN_GAL_PER_MINUTE = 0.02  # a minute must save at least this much fuel (~6-7 cents at $3.20/gal, ~$4 per hour of time)
# A dial only moves on evidence from several drives, resampled drive by drive at a higher bar: stretches of one drive
# share its wind, traffic and warm-up, and resampling them one by one called identical driving a win 21 % of the time
# (review 2026-11-17), 44 % counting every look. With these three (measured on the same 45 miles of real stretches,
# random labels): 5 % at the last look, 7 % at any.
DIAL_MIN_DRIVES = 4
DIAL_CONFIDENCE = 0.95
DIAL_MIN_MILES = 4.0
DIAL_MIN_EPISODES = 12
# A probe has lost (and its dial's step may halve) only when it is unlikely to reach MIN_GAIN: fewer than this share
# of the resamples show it. Until 2026-12-01 "under 3 % so far" counted as lost whatever the scatter, so a probe at
# +2.9 % on five noisy miles halved the step: hold went 1.0 -> 0.5 mph, the launch 15 % -> 5 %, Pulse and Glide
# 2 -> 0.5 mph, each to an effect that needs hundreds of miles to see, with 97 % of the time budget unused.
LOST_BELOW = 0.10
MAX_JUDGE_ROUNDS = 6      # a move or a halved step is judged on with the driving already stored, not one per drive
# The test plan (testing_plan): how the on-road testing time is spent.
PROBE_SHARE_LEADING = 0.7   # a probe is ahead and nearly sure: resolve it
PROBE_SHARE_SETTLED = 0.2   # every probe lost at the finest step: the learned setting drives, the rest is still checked
LEADING_CONFIDENCE = 0.8
PARK_AFTER_H = 30.0         # a probe would need more engaged hours than this for its minimum driving: parked this season
PARK_MIN_HOURS = 3.0        # nothing is parked before the season has this much comma driving to go by
SETTLED_WEIGHT = 0.3
MIN_WEIGHT = 0.02
# The pitch signal reads nose-up all the time (0.93 deg over the first week: every round trip "climbed"), so a third
# of the driving counted as uphill and the climb correction took 46 % of the fuel. Its long-run mean is the zero.
PITCH_ZERO_MIN_MILES = 30.0
PITCH_ZERO_MAX = 0.05


class Run(NamedTuple):
  gal: float
  metres: float
  seconds: float = 0.0
  curve: str = 'straight'
  season: str | None = None
  climate: str | None = None
  drive: int = -1   # which stored drive it came from
  speed: str | None = None   # SPEED_CLASSES name; None: not classed (launches, stretches stored without a speed)


def speed_class(v) -> str | None:
  """The SPEED_CLASSES name of a speed in m/s."""
  if not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0:
    return None
  return next(name for top, name in SPEED_CLASSES if v / MPH < top)


def _stretch_speed(stretch: dict) -> float | None:
  """A stretch's mean speed, m/s: from its recorded start and end speed, else its metres over its seconds."""
  v0, v1 = stretch.get('v0'), stretch.get('v1')
  if isinstance(v0, (int, float)) and isinstance(v1, (int, float)):
    return (v0 + v1) / 2.0
  m, dur = stretch.get('m'), stretch.get('dur')
  return m / dur if isinstance(m, (int, float)) and isinstance(dur, (int, float)) and dur > 0 else None


def season_of(ambient_c) -> str | None:
  if not isinstance(ambient_c, (int, float)) or not math.isfinite(ambient_c):
    return None
  return next(name for top, name in SEASON_BANDS if ambient_c < top)


def current_season(drives: list[list[dict]]) -> str | None:
  """The temperature band of the newest drive that has a temperature reading."""
  for stretches in reversed(drives):
    temps = [s['ambient_c'] for s in stretches if isinstance(s, dict) and isinstance(s.get('ambient_c'), (int, float))]
    if temps:
      return season_of(statistics.median(temps))
  return None


def _curve(stretch: dict) -> str:
  ctx = stretch.get('ctx')
  return str(ctx[2]) if isinstance(ctx, (list, tuple)) and len(ctx) > 2 else 'straight'


def pitch_zero(drives: list[list[dict]]) -> float:
  """The pitch signal's constant offset (rad): its distance-weighted mean over all driving, which real hills cancel
  out of on roads driven both ways. 0 until there is enough driving."""
  total = metres = 0.0
  for stretches in drives:
    for s in stretches:
      pitch, m = (s.get('pitch'), s.get('m') or 0.0) if isinstance(s, dict) else (None, 0.0)
      if isinstance(pitch, (int, float)) and math.isfinite(pitch) and m > 0:
        total, metres = total + pitch * m, metres + m
  if metres / METERS_PER_MILE < PITCH_ZERO_MIN_MILES:
    return 0.0
  return min(max(total / metres, -PITCH_ZERO_MAX), PITCH_ZERO_MAX)


def climb_m(stretch: dict, zero: float = 0.0) -> float:
  pitch, metres = stretch.get('pitch'), stretch.get('m') or 0.0
  return metres * math.sin(pitch - zero) if isinstance(pitch, (int, float)) and math.isfinite(pitch) else 0.0


def speed_change(stretch: dict) -> float:
  v0, v1 = stretch.get('v0'), stretch.get('v1')
  return (v1 * v1 - v0 * v0) / 2.0 if isinstance(v0, (int, float)) and isinstance(v1, (int, float)) else 0.0


def fit_corrections(drives: list[list[dict]]) -> dict:
  """Fuel per metre climbed and per unit of speed gained, fitted on every stored stretch with measured fuel (least
  squares, fuel = a * metres + b * climb + c * speed change); physics defaults when too few or not physical."""
  zero = pitch_zero(drives)
  rows = [(s.get('m') or 0.0, climb_m(s, zero), speed_change(s), g) for d in drives for s in d
          if (g := adjusted_gal(s)) is not None and (s.get('m') or 0.0) > 50.0]
  out = {'climb': DEFAULT_CLIMB, 'speed': DEFAULT_SPEED, 'source': 'physics', 'stretches': len(rows),
         'pitch_zero': round(zero, 5)}
  with_speed = [r for r in rows if r[2] != 0.0]
  if len(rows) < MIN_FIT_STRETCHES:
    return out
  x = np.array([[r[0], r[1], r[2]] for r in rows])
  y = np.array([r[3] for r in rows])
  if len(with_speed) < MIN_FIT_STRETCHES:
    x = x[:, :2]
  coef, *_ = np.linalg.lstsq(x, y, rcond=None)
  climb = float(coef[1])
  speed = float(coef[2]) if len(coef) > 2 else DEFAULT_SPEED
  # a fit far from physics (noise, too little hill data) is not trusted
  if 0.25 * DEFAULT_CLIMB <= climb <= 4 * DEFAULT_CLIMB:
    out.update(climb=climb, source='fitted')
  if len(coef) > 2 and 0.25 * DEFAULT_SPEED <= speed <= 4 * DEFAULT_SPEED:
    out.update(speed=speed)
  return out


def corrected_gal(stretch: dict, corrections: dict) -> float | None:
  gal = adjusted_gal(stretch)
  if gal is None:
    return None
  return (gal - corrections['climb'] * climb_m(stretch, corrections.get('pitch_zero', 0.0))
          - corrections['speed'] * speed_change(stretch))


def adjusted_gal(stretch: dict) -> float | None:
  gal = stretch.get('obd_gal')
  if not isinstance(gal, (int, float)) or gal < 0:
    return None
  soc_d = stretch.get('soc_d')
  battery = (soc_d / 100.0) * BATTERY_KWH * GAL_PER_BATTERY_KWH if isinstance(soc_d, (int, float)) else 0.0
  return gal - battery   # charge used (soc_d < 0) adds the fuel it stands for


def wheel_energy(stretch: dict, zero: float = 0.0) -> tuple[float, float] | None:
  """(pushed, regen) joules of a stretch on the pitch zero in force now, or None when either is missing.

  The ledger works these out from the pitch. Drives recorded before 2026-12-02 used the raw pitch, later ones the
  zero stored as the drive began (the record's 'pz'). Where that differs from today's zero, the recorded slope
  overstated the push the wheels needed by weight x sin(difference) x metres. To first order that much was not pushed;
  what is left over once the push is used up was braking the record missed, regen in the share the stretch's own
  braking went to regen. Exact for a stretch that only pushed or only braked inside the regen limits; an estimate
  for a mixed one. It makes old and new drives comparable; it does not make old ones as good as new."""
  prop, regen = stretch.get('prop_j'), stretch.get('regen_j')
  if not isinstance(prop, (int, float)) or not isinstance(regen, (int, float)):
    return None
  recorded = stretch.get('pz')
  recorded = recorded if isinstance(recorded, (int, float)) and not isinstance(recorded, bool) else 0.0
  shift = MASS_KG * G * math.sin(zero - recorded) * (stretch.get('m') or 0.0)   # joules of push that were never there
  if shift == 0.0:
    return prop, regen
  friction = stretch.get('fric_j')
  friction = friction if isinstance(friction, (int, float)) and friction > 0 else 0.0
  regen_share = regen / (regen + friction) if regen + friction > 0 else 1.0
  if shift > 0:
    less = min(prop, shift)
    return prop - less, regen + (shift - less) * regen_share
  less = min(regen + friction, -shift)   # the other way round: less was braked, and what is left over was pushed
  return prop + (-shift - less), regen - less * regen_share


def stop_loss(stretches: list[dict], zero: float = 0.0, end_speed: bool = False) -> tuple[float, float, float] | None:
  """(gallons lost, metres, seconds) over one stop episode's stretches, or None when an energy figure is missing.
  end_speed: the run does not end stopped, so the speed left at its end is taken off (an approach window)."""
  if not stretches or not isinstance(stretches[0].get('v0'), (int, float)):
    return None
  joules = 0.5 * MASS_KG * stretches[0]['v0'] ** 2
  if end_speed:
    v1 = stretches[-1].get('v1')
    if not isinstance(v1, (int, float)):
      return None
    joules -= 0.5 * MASS_KG * v1 ** 2
  metres = seconds = 0.0
  for s in stretches:
    energy = wheel_energy(s, zero)
    if energy is None:
      return None
    prop, regen = energy
    # Height gained on the way to the stop is energy kept, not lost (and height given up had to be braked away).
    # Until 2026-12-02 the sign was the other way: a stop on a climb was costed above the same stop on the level.
    joules += prop - REGEN_ROUND_TRIP * regen - MASS_KG * G * climb_m(s, zero)
    metres += s.get('m') or 0.0
    seconds += s.get('dur') or 0.0
  return max(joules, 0.0) / WHEEL_J_PER_GAL, metres, seconds


def _stretch_outside_band(category: str, context: str, stretch: dict) -> bool:
  """The stretch's mean speed is clearly outside the band its test was labelled with."""
  v0, v1 = stretch.get('v0'), stretch.get('v1')
  if not isinstance(v0, (int, float)) or not isinstance(v1, (int, float)):
    return False
  return outside_band(category, context, (v0 + v1) / 2.0)


def situation_context(category: str, context: str, first: dict) -> str:
  """The context a stored run is judged under today: older per-band runs join the pooled situation, and speeding up
  stored before its engine/electric split goes by what the engine was doing as it began (its first stretch)."""
  if category in POOLED:
    return POOLED_CONTEXT
  if category == 'accelerate' and context not in ACCELERATE_CONTEXTS:
    share = first.get('engine')
    return ACCELERATE_EV if isinstance(share, (int, float)) and share < 0.5 else ACCELERATE_ENGINE
  return context


def samples(drives: list[list[dict]], corrections: dict | None = None,
            season: str | None = None) -> dict[tuple[str, str, str], list[Run]]:
  """(category, context, variant) -> runs per stretch (steady) or per episode window (launches): gallons corrected for
  climb and speed change, metres, seconds, curve class and season. With season, runs of other bands are left out."""
  corrections = corrections or {'climb': 0.0, 'speed': 0.0}
  out: dict[tuple[str, str, str], list[Run]] = {}
  for drive, stretches in enumerate(drives):
    prev_tag = None
    for i, s in enumerate(stretches):
      tag = s.get('exp')
      new_episode = tag != prev_tag
      prev_tag = tag
      if not isinstance(tag, str) or tag.count('|') != 2:
        continue
      category, context, variant = tag.split('|')
      if category not in CATEGORIES or (variant not in CATEGORIES[category] and not is_dial_variant(category, variant)):
        continue
      variant = normalized(category, variant)   # a setting stored before a dial was added is that dial at its start
      context = situation_context(category, context, s)
      run_season = season_of(s.get('ambient_c'))
      if season is not None and run_season != season:
        continue
      if category == 'stop':
        if not new_episode:
          continue
        episode = []
        for nxt in stretches[i:]:
          if nxt.get('exp') != tag:
            break
          episode.append(nxt)
        loss = stop_loss(episode, corrections.get('pitch_zero', 0.0))
        if loss is not None and loss[1] > 0:
          out.setdefault((category, context, variant), []).append(
            Run(*loss, _curve(s), run_season, s.get('climate'), drive, speed_class(s.get('v0'))))
        continue
      if category == 'approach':
        if not new_episode:
          continue
        window, metres = [], 0.0
        for nxt in stretches[i:]:
          window.append(nxt)
          metres += nxt.get('m') or 0.0
          if metres >= APPROACH_WINDOW_M:
            break
        loss = stop_loss(window, corrections.get('pitch_zero', 0.0), end_speed=True) if metres >= APPROACH_WINDOW_M else None
        if loss is not None:
          out.setdefault((category, context, variant), []).append(
            Run(*loss, _curve(s), run_season, s.get('climate'), drive, speed_class(s.get('v0'))))
        continue
      if category in WINDOW_M:
        if not new_episode:
          continue
        gal, metres, seconds = 0.0, 0.0, 0.0
        for nxt in stretches[i:]:
          g, m = corrected_gal(nxt, corrections), nxt.get('m') or 0.0
          if g is None:
            gal = None
            break
          gal, metres, seconds = gal + g, metres + m, seconds + (nxt.get('dur') or 0.0)
          if metres >= WINDOW_M[category]:
            break
        if gal is not None and metres >= WINDOW_M[category]:
          out.setdefault((category, context, variant), []).append(
            Run(gal, metres, seconds, _curve(s), run_season, s.get('climate'), drive,
                speed_class(s.get('v0')) if category == 'accelerate' else None))
      else:
        if _stretch_outside_band(category, context, s):
          continue   # stored before tests ended on leaving their band: this fuel belongs to another speed
        g, m = corrected_gal(s, corrections), s.get('m') or 0.0
        if g is not None and m > 0:
          out.setdefault((category, context, variant), []).append(
            Run(g, m, s.get('dur') or 0.0, _curve(s), run_season, s.get('climate'), drive,
                None if category in SETS_SPEED else speed_class(_stretch_speed(s))))
  return out


def gal_per_100mi(rows) -> float:
  metres = sum(r[1] for r in rows)
  return 100.0 * sum(r[0] for r in rows) / (metres / METERS_PER_MILE) if metres > 0 else float('inf')


def enough(category: str, rows) -> bool:
  if category in PER_EPISODE:
    return len(rows) >= MIN_EPISODES
  return sum(r[1] for r in rows) / METERS_PER_MILE >= MIN_MILES


def _common_strata(category: str, rows: dict[str, list]) -> dict[str, float]:
  """Stratum (curve class, with the climate band) -> weight, over the strata every variant has driven enough of
  (weights: all variants' metres)."""
  classes = set.intersection(*[{_run_curve(r) for r in rs} for rs in rows.values()]) if rows else set()
  keep = {}
  for c in classes:
    per = [[r for r in rs if _run_curve(r) == c] for rs in rows.values()]
    ok = (all(len(p) >= STRATUM_MIN_EPISODES for p in per) if category in PER_EPISODE else
          all(sum(r[1] for r in p) / METERS_PER_MILE >= STRATUM_MIN_MILES for p in per))
    if ok:
      keep[c] = sum(r[1] for p in per for r in p)
  total = sum(keep.values())
  return {c: m / total for c, m in keep.items()} if total > 0 else {}


def _run_curve(r) -> str:
  """The run's stratum: its curve class, its climate band when one was recorded and its speed class when it has one
  ('straight', 'straight/heat', 'straight/heat@60-70')."""
  curve = r[3] if len(r) > 3 else 'straight'
  climate = r[5] if len(r) > 5 else None
  speed = r[7] if len(r) > 7 else None
  return (f'{curve}/{climate}' if climate else curve) + (f'@{speed}' if speed else '')


def _rates(rows: list, strata: dict[str, float]) -> tuple[float, float]:
  """(gallons per 100 mi, minutes per 100 mi) weighted over the curve classes."""
  gal = minutes = 0.0
  for c, w in strata.items():
    part = [r for r in rows if _run_curve(r) == c]
    miles = sum(r[1] for r in part) / METERS_PER_MILE
    if miles <= 0:
      return float('inf'), float('inf')
    gal += w * 100.0 * sum(r[0] for r in part) / miles
    minutes += w * 100.0 * sum((r[2] if len(r) > 2 else 0.0) for r in part) / 60.0 / miles
  return gal, minutes


def _resample(rows: list, rng: random.Random) -> list:
  by_curve: dict[str, list] = {}
  for r in rows:
    by_curve.setdefault(_run_curve(r), []).append(r)
  return [rng.choice(part) for part in by_curve.values() for _ in part]


def judge(data: dict, rng: random.Random | None = None, *, situation_miles_per_hour: dict[str, float] | None = None,
          budget_min_per_hr: float = TIME_BUDGET_S_PER_H / 60.0) -> dict[str, dict]:
  """'category|context' -> {'winner': variant or None, 'gal_per_100mi', 'min_per_100mi', 'status', ...}.

  situation_miles_per_hour: how many miles an engaged hour spends in each situation (the time budget is spent by fuel
  saved per extra minute across situations); without it every situation is given the whole budget."""
  rng = rng or random.Random(0)
  results, options = {}, {}
  for category, variants in CATEGORIES.items():
    for context in sorted({k[1] for k in data if k[0] == category}):
      key = f'{category}|{context}'
      rows = {v: data.get((category, context, v), []) for v in variants}
      entry = {'winner': None, 'gal_per_100mi': {}, 'min_per_100mi': {},
               'measured': {v: (len(r) if category in PER_EPISODE else round(sum(x[1] for x in r) / METERS_PER_MILE, 2))
                            for v, r in rows.items()}}
      results[key] = entry
      missing = [v for v in variants if not enough(category, rows[v])]
      strata = _common_strata(category, rows) if not missing else {}
      if missing or not strata:
        entry['status'] = (f"collecting ({', '.join(missing)} need more)" if missing else
                           'collecting (no curve class every variant has driven enough)')
        continue
      rates = {v: _rates(r, strata) for v, r in rows.items()}
      entry['gal_per_100mi'] = {v: round(g, 3) for v, (g, _) in rates.items()}
      entry['min_per_100mi'] = {v: round(t, 2) for v, (_, t) in rates.items()}
      entry['curves'] = {c: round(w, 2) for c, w in strata.items()}
      boots = []
      for _ in range(RESAMPLES):
        boots.append({v: _rates(_resample(r, rng), strata)[0] for v, r in rows.items()})
      base = variants[0]
      base_gal, base_min = rates[base]
      candidates = []
      for v in variants[1:]:
        gal, minutes = rates[v]
        gain = 1.0 - gal / base_gal if base_gal > 0 else 0.0
        confidence = sum(b[v] < b[base] for b in boots) / RESAMPLES
        if gain >= MIN_GAIN and confidence >= CONFIDENCE:
          candidates.append((v, base_gal - gal, max(0.0, minutes - base_min), gain, confidence))
      best = min(rates, key=lambda v: rates[v][0])
      entry['confidence'] = round(sum(all(b[best] <= b[v] for v in variants) for b in boots) / RESAMPLES, 2)
      if not candidates:
        if best == base and entry['confidence'] >= CONFIDENCE:
          entry['winner'], entry['status'] = base, 'normal driving is best'
        elif best == base:
          entry['status'] = 'no clear winner yet'
        else:
          gain = 1.0 - rates[best][0] / base_gal if base_gal > 0 else 0.0
          entry['status'] = f'{best} leads by {100 * gain:.1f}% but not yet sure'
        continue
      # the frontier: cheapest first, each dearer variant only if it saves more
      frontier, top = [], 0.0
      for c in sorted(candidates, key=lambda c: (c[2], -c[1])):
        if c[1] > top:
          frontier.append(c)
          top = c[1]
      options[key] = frontier
      entry['winner'] = base
  _spend_budget(results, options, situation_miles_per_hour, budget_min_per_hr)
  return results


def _spend_budget(results: dict, options: dict, miles_per_hour: dict[str, float] | None, budget: float) -> None:
  """Time-free savings first, then the budget on the steps with the most fuel saved per extra minute."""
  chosen: dict[str, tuple] = {}
  for key, frontier in options.items():
    free = [c for c in frontier if c[2] <= 0.0]
    if free:
      chosen[key] = max(free, key=lambda c: c[1])
  left = budget
  while True:
    steps = []
    for key, frontier in options.items():
      cur = chosen.get(key)
      saved, cost = (cur[1], cur[2]) if cur else (0.0, 0.0)
      nxt = next((c for c in frontier if c[2] > cost and c[1] > saved), None)
      if nxt is None:
        continue
      share = (miles_per_hour or {}).get(key)
      per_hr = (nxt[2] - cost) * share / 100.0 if share is not None else 0.0   # minutes per engaged hour
      ratio = (nxt[1] - saved) / (nxt[2] - cost)   # gal/100 mi over min/100 mi: gallons per extra minute
      if ratio >= MIN_GAL_PER_MINUTE:
        steps.append((ratio, per_hr, key, nxt))
    affordable = [st for st in steps if st[1] <= left + 1e-9]
    if not affordable:
      break
    ratio, per_hr, key, nxt = max(affordable)
    chosen[key] = nxt
    left -= per_hr
  for key, frontier in options.items():
    entry = results[key]
    best = max(frontier, key=lambda c: c[1])
    if key in chosen:
      v, saved, cost, gain, confidence = chosen[key]
      entry['winner'] = v
      value = 'no extra time' if cost <= 0 else f'{cost:.1f} min/100 mi, {saved / cost:.3f} gal per extra minute'
      entry['status'] = f'{v} saves {100 * gain:.1f}% ({saved:.2f} gal/100 mi) for {value}'
      if best[0] != v:
        entry['status'] += f'; {best[0]} saves more but the extra minutes pay less'
    elif best[2] > 0 and best[1] / best[2] < MIN_GAL_PER_MINUTE:
      entry['status'] = (f'{best[0]} saves {100 * best[3]:.1f}% but only {best[1] / best[2]:.3f} gal per extra minute: '
                         + 'not worth the time')
    else:
      entry['status'] = (f'{best[0]} saves {100 * best[3]:.1f}% but costs {best[2]:.1f} min/100 mi: '
                         + 'the time budget saves more fuel elsewhere')
  results['_budget'] = {'budget_min_per_hr': round(budget, 2), 'left_min_per_hr': round(left, 2)}


UNDECIDED = 0.5   # a 'chance it saves MIN_GAIN' that neither wins nor counts as lost


def _drive_of(r) -> int:
  return r[6] if len(r) > 6 else -1


def _resample_drives(rows: list, rng: random.Random) -> list:
  """Whole drives drawn with replacement: a drive's stretches share its conditions and are not separate evidence."""
  by_drive: dict[int, list] = {}
  for r in rows:
    by_drive.setdefault(_drive_of(r), []).append(r)
  drives = list(by_drive.values())
  return [r for _ in drives for r in rng.choice(drives)]


def _short(category: str, rows: list) -> bool:
  """Too little driving for a dial verdict, or from fewer than DIAL_MIN_DRIVES drives."""
  short = (len(rows) < DIAL_MIN_EPISODES if category in PER_EPISODE else
           sum(r[1] for r in rows) / METERS_PER_MILE < DIAL_MIN_MILES)
  return short or len({_drive_of(r) for r in rows}) < DIAL_MIN_DRIVES


def _pair(category: str, center_rows: list, probe_rows: list, rng: random.Random):
  """(center gal, center min, probe gal, probe min per 100 mi, confidence the probe uses less, confidence it uses
  MIN_GAIN less) on the roads both drove, or None while either side is short (too little driving, or from fewer than
  DIAL_MIN_DRIVES drives)."""
  if any(_short(category, rs) for rs in (center_rows, probe_rows)):
    return None
  rows = {'center': center_rows, 'probe': probe_rows}
  strata = _common_strata(category, rows)
  if not strata:
    return None
  # the comparison only uses the roads, weather and speeds both sides drove: the minimums count there, not on driving
  # that is left out (2026-12-01: 12 approaches a side could have been judged on the 2 and 4 that matched)
  center_rows, probe_rows = ([r for r in rs if _run_curve(r) in strata] for rs in (center_rows, probe_rows))
  if any(_short(category, rs) for rs in (center_rows, probe_rows)):
    return None
  (cg, cm), (pg, pm) = _rates(center_rows, strata), _rates(probe_rows, strata)
  wins = gains = counted = 0
  for _ in range(RESAMPLES):
    probe_draw, center_draw = _resample_drives(probe_rows, rng), _resample_drives(center_rows, rng)
    # A draw of whole drives can miss a road class that only one or two drives covered. Until 2026-12-02 that side
    # then read as infinite fuel: a center without the class was an automatic win for the probe, and both without it
    # still counted as a 3 % gain (inf <= inf * 0.97), about a third of all draws with four drives. Now each draw is
    # compared on the classes both of its sides have, and a draw with none in common is left out.
    have = [{_run_curve(r) for r in rs if r[1] > 0} for rs in (probe_draw, center_draw)]
    both = {c: w for c, w in strata.items() if c in have[0] and c in have[1]}
    if not both:
      continue
    total = sum(both.values())
    both = {c: w / total for c, w in both.items()}
    probe, center = _rates(probe_draw, both)[0], _rates(center_draw, both)[0]
    counted += 1
    wins += probe < center
    gains += probe <= center * (1.0 - MIN_GAIN)
  if counted < RESAMPLES // 2:
    return cg, cm, pg, pm, 0.0, UNDECIDED   # too few comparable draws: neither a win nor a likely loss
  return cg, cm, pg, pm, wins / counted, gains / counted


def judge_dials(data: dict, state: dict[str, Situation], vetoes: dict[str, int], rng: random.Random | None = None, *,
                situation_miles_per_hour: dict[str, float] | None = None,
                budget_min_per_hr: float = TIME_BUDGET_S_PER_H / 60.0) -> tuple[dict[str, Situation], dict[str, dict]]:
  """Move each situation's dials (dials.py): a probe that beats the center becomes it, both sides of a dial losing
  halves its step, and a second move the same way doubles it again (up to the dial's first step). Moves that cost
  time must fit the budget across every situation's center. Returns the new state and a report per situation."""
  rng = rng or random.Random(0)
  share = situation_miles_per_hour or {}
  keys = sorted({f'{k[0]}|{k[1]}' for k in data if k[0] in DIALS} | set(state))
  new = {k: s.copy() for k, s in state.items()}
  used = sum(max(s.cost_min_per_100mi, 0.0) * share.get(k, 0.0) / 100.0 for k, s in new.items())
  report: dict[str, dict] = {}
  pending = []   # (gal per extra minute or inf, key, probe values, saved, extra minutes, gain)
  for key in keys:
    category, context = key.split('|')
    sit = new.setdefault(key, new_situation(category))
    center = encode(category, sit.center)
    center_rows = data.get((category, context, center), [])
    entry = report[key] = {'center': center, 'step': dict(sit.step), 'probes': {}}
    vetoed = vetoed_values(category, context, vetoes, VETO_LIMIT)
    if blocked_by_veto(category, sit.center, vetoed):
      # the driver pressed on at this setting or a faster one: back toward normal until it is under that bound
      sit.center = step_back(category, sit.center, sit.step, vetoed)
      entry['status'] = 'vetoed by the driver: stepped back toward normal'
      continue
    lost: dict[str, set] = {}
    best = None
    probes = sit.probes(category, context)
    # Settings measured earlier that lie between the center and a probe (a finer step once tried, 2026-12-01): they
    # are not driven as probes, but what the car already measured there can still move the dial; it never counts as
    # a loss for the step.
    probed, dials_probed = {v for v, _, _ in probes}, {dial for _, dial, _ in probes}
    reach = []
    for (c, ctx, variant) in sorted(data):
      values = decode(category, variant) if (c, ctx) == (category, context) and variant not in probed else None
      if values is None:
        continue
      moved = [k for k in values if abs(values[k] - sit.center[k]) > 1e-9]
      if category == 'pulse_glide' and not pulse_glide_band_allowed(context, values):
        continue   # a band whose glide never stops the engine (driven before 2026-12-03) is no setting to move to
      if len(moved) == 1 and moved[0] in dials_probed and abs(values[moved[0]] - sit.center[moved[0]]) < sit.step[moved[0]] - 1e-9:
        reach.append((variant, moved[0], 0))
    for variant, dial, direction in probes + reach:
      earlier = direction == 0
      if blocked_by_veto(category, decode(category, variant), vetoed):
        if not earlier:
          entry['probes'][variant] = 'vetoed by the driver'   # as slow as, or slower than, a setting the driver refused
          lost.setdefault(dial, set()).add(direction)
        continue
      result = _pair(category, center_rows, data.get((category, context, variant), []), rng)
      if result is None:
        if not earlier:
          entry['probes'][variant] = 'collecting'
        continue
      cg, cm, pg, pm, confidence, sure_gain = result
      gain = 1.0 - pg / cg if cg > 0 else 0.0
      extra = pm - cm
      entry.setdefault('numbers', {})[variant] = {'gain': round(gain, 4), 'sure': round(confidence, 3),
                                                   'sure_gain': round(sure_gain, 3)}
      ratio = (cg - pg) / extra if extra > 0 else math.inf   # gallons saved per extra minute (inf: costs no time)
      entry['probes'][variant] = (f'{100 * gain:+.1f}% fuel, {extra:+.2f} min/100 mi'
                                  + (f', {ratio:.3f} gal per extra minute' if extra > 0 else '') + f', {confidence:.0%} sure')
      if gain >= MIN_GAIN and confidence >= DIAL_CONFIDENCE:
        if ratio < MIN_GAL_PER_MINUTE:
          entry['probes'][variant] += ': not worth the time'
        # time-free savings first, then the most fuel per extra minute (the fuel-to-time ratio), then the most fuel
        elif best is None or (ratio, cg - pg) > (best[0], best[3]):
          best = (ratio, key, variant, cg - pg, extra, gain)
      elif sure_gain < LOST_BELOW and not earlier:
        lost.setdefault(dial, set()).add(direction)   # unlikely to ever reach MIN_GAIN: this side of the dial is done
    if best is not None:
      pending.append(best)
      continue
    for d in DIALS[category]:
      sides = {direction for _, dial, direction in probes if dial == d.key}
      if sides and lost.get(d.key, set()) >= sides:
        sit.step[d.key] = max(d.finest, sit.step[d.key] / 2.0)
        sit.last.pop(d.key, None)   # closing in: the next move starts a new run, it does not stride out
    # settled: every step is at its finest and every probe lost. A probe that is ahead but not yet sure is still
    # being searched (2026-12-01: a launch probe 13.5 % ahead at 90 % read "settled", its step starts at the finest)
    all_lost = all(lost.get(dial, set()) >= {direction} for _, dial, direction in sit.probes(category, context))
    settled = all_lost and all(sit.step[d.key] <= d.finest + 1e-9 for d in DIALS[category])
    entry['status'] = ('settled' if settled and not any(v == 'collecting' for v in entry['probes'].values())
                       else 'collecting' if not center_rows else 'searching')
  # time-free moves first, then the budget on the moves that save the most fuel per extra minute
  for _ratio, key, variant, _saved, extra, gain in sorted(pending, key=lambda p: (p[4] > 0, -p[0])):
    category = key.split('|')[0]
    per_hr = max(extra, 0.0) * share.get(key, 0.0) / 100.0
    if extra > 0 and used + per_hr > budget_min_per_hr + 1e-9:
      report[key]['status'] = f'{variant} saves {100 * gain:.1f}% but the time budget is used'
      continue
    sit = new[key]
    target = decode(category, variant)
    for d in DIALS[category]:
      moved = target[d.key] - sit.center[d.key]
      if abs(moved) <= 1e-9:
        continue
      direction = 1 if moved > 0 else -1
      if abs(moved) < sit.step[d.key] - 1e-9:
        # a win found inside the step (a setting measured earlier): the search goes on at that finer distance
        sit.step[d.key] = max(d.finest, abs(moved))
      elif sit.last.get(d.key) == direction:
        # the second move in a row the same way: the best setting is further on, so stride out. Until 2026-12-02 a
        # step only ever shrank, and a dial that had closed in early crept toward a far optimum at its finest step,
        # each move needing its own miles of evidence. Never past the dial's first step.
        sit.step[d.key] = min(d.step, sit.step[d.key] * 2.0)
      sit.last[d.key] = direction
    sit.center = dict(target)
    # never below zero: a windowed start that measured "faster" in traffic must not bank minutes for a later move
    sit.cost_min_per_100mi = max(0.0, sit.cost_min_per_100mi + extra)
    sit.moves += 1
    used += per_hr
    report[key]['status'] = (f'moved to {variant}: {100 * gain:.1f}% less fuel'
                             + (f', {extra:+.2f} min/100 mi, {_ratio:.3f} gal per extra minute' if extra > 0 else ', no extra time'))
  report['_budget'] = {'budget_min_per_hr': round(budget_min_per_hr, 2), 'used_min_per_hr': round(used, 2)}
  return new, report


def engine(root: Path) -> str:
  """experiment.json "engine": 'dials' (the dials drive), 'shadow' (fixed variants drive, the dials only log what
  they would try: the default until the driver has checked them), or 'presets'."""
  try:
    value = json.loads((root / 'experiment.json').read_text()).get('engine')
  except (OSError, ValueError, TypeError, AttributeError):
    return 'shadow'
  return value if value in ('dials', 'shadow', 'presets') else 'shadow'


def situation_miles(drives: list[list[dict]], season: str | None = None) -> dict[str, float]:
  """'category|context' -> miles per engaged hour spent in it (comma-driven stretches of the same season)."""
  hours, use = situation_use(drives, season)
  return {k: u['miles'] / hours for k, u in use.items()} if hours > 0 else {}


def situation_use(drives: list[list[dict]], season: str | None = None) -> tuple[float, dict[str, dict[str, float]]]:
  """(comma-driven hours, 'category|context' -> {'miles', 'episodes', 'gal'}) of the season's driving, under today's
  contexts (situation_context)."""
  hours, use = 0.0, {}
  for stretches in drives:
    prev_tag, key = None, None
    for s in stretches:
      if not isinstance(s, dict):
        continue
      tag = s.get('exp')
      new_episode, prev_tag = tag != prev_tag, tag
      if s.get('mode') == 'driver' or (season is not None and season_of(s.get('ambient_c')) != season):
        continue
      hours += (s.get('dur') or 0.0) / 3600.0
      if not isinstance(tag, str) or tag.count('|') != 2:
        continue
      category, context, _ = tag.split('|')
      if new_episode or key is None:
        key = f'{category}|{situation_context(category, context, s)}'
      entry = use.setdefault(key, {'miles': 0.0, 'episodes': 0.0, 'gal': 0.0})
      entry['miles'] += (s.get('m') or 0.0) / METERS_PER_MILE
      entry['episodes'] += new_episode
      entry['gal'] += s.get('obd_gal') or 0.0
  return hours, use


def testing_plan(drives: list[list[dict]], season: str | None, state: dict[str, Situation], report: dict[str, dict]) -> dict:
  """How the on-road testing time is spent, per situation (read by the experimenter, experiment.DialExperimenter):
    probe_share  how often a probe is driven instead of the center: more while a probe is ahead and nearly sure, less
                 once every probe has lost (the learned setting drives, the others are still checked now and then);
    parked       a probe could not get its minimum driving within PARK_AFTER_H engaged hours at the rate this season
                 offers the situation: no probes, and no level-cruising turns, until the season changes;
    weight       its share of the level-cruising turns: the share of the comma's fuel burned in it, less once settled.
  Until 2026-12-01 every test took an equal turn and half of every situation's episodes were probes: after two weeks
  Pulse and Glide under 60 mph had under 2 miles a side and the electric test 1.6 minutes."""
  hours, use = situation_use(drives, season)
  fuel = sum(u['gal'] for u in use.values())
  plan = {}
  for key in sorted(set(state) | {k for k in report if not k.startswith('_')}):
    category = key.split('|')[0]
    if category not in DIALS:
      continue
    entry = report.get(key, {})
    u = use.get(key, {'miles': 0.0, 'episodes': 0.0, 'gal': 0.0})
    share = u['gal'] / fuel if fuel > 0 else 0.0
    settled = entry.get('status') == 'settled'
    picked = 'chosen from' in str(entry.get('status', ''))   # its speed is picked from the measured MPG, no probes
    sit = state.get(key) or new_situation(category)
    probes = max(len(sit.probes(category, key.split('|', 1)[1])), 1)
    per_episode = category in PER_EPISODE
    rate = (u['episodes'] if per_episode else u['miles']) / hours if hours > 0 else 0.0
    need = DIAL_MIN_EPISODES if per_episode else DIAL_MIN_MILES
    hours_to_verdict = need / (rate * (1.0 - EXPLOIT) / probes) if rate > 0 else math.inf
    numbers = entry.get('numbers', {})
    leading = any(n['gain'] >= MIN_GAIN and n['sure'] >= LEADING_CONFIDENCE for n in numbers.values())
    parked = (not picked and not settled and not numbers and hours >= PARK_MIN_HOURS and hours_to_verdict > PARK_AFTER_H)
    plan[key] = {'probe_share': 0.0 if parked else PROBE_SHARE_LEADING if leading else PROBE_SHARE_SETTLED if settled
                 else round(1.0 - EXPLOIT, 2),
                 'parked': parked, 'weight': 0.0 if parked else round(max(share, MIN_WEIGHT) * (SETTLED_WEIGHT if settled else 1.0), 4),
                 'fuel_share': round(share, 4),
                 'hours_to_verdict': None if not math.isfinite(hours_to_verdict) else round(hours_to_verdict, 1)}
  return {'hours': round(hours, 2), 'season': season, 'situations': plan}


def load_drives(root: Path, since: str | None = None) -> list[list[dict]]:
  """Stored drives, oldest first; with since (YYYYMMDD), only drives from that date on (undated ones are kept)."""
  from openpilot.starpilot.efficiency.store import rescale
  drives = []
  for path in sorted((root / 'drives').glob('*.json'), key=lambda p: p.stat().st_mtime):
    try:
      doc = rescale(json.loads(path.read_text()))
      day = str(doc.get('drive', ''))[:8]
      if since is not None and day.isdigit() and len(day) == 8 and day < since:
        continue
      drives.append(list(doc.get('stretches', [])))
    except (OSError, ValueError, TypeError, AttributeError):
      continue
  return drives


def update(root: Path) -> dict:
  """Judge every stored drive and write <root>/experiments.json (the winners the experimenter reads)."""
  all_drives = load_drives(root)
  corrections = fit_corrections(all_drives)   # the road and speed costs: every drive is physics
  drives = load_drives(root, since=JUDGE_FROM)        # the road tests: only drives under the current variants
  season = current_season(drives)
  data = samples(drives, corrections, season)
  miles_per_hour = situation_miles(drives, season)
  results = judge(data, situation_miles_per_hour=miles_per_hour)
  budget = results.pop('_budget', None)
  # the dials of this season (2026-12-02): its own state when it has one, else where the last season ended up, at the
  # first steps; the other seasons' states are kept in the file for when they come round again
  state, seasons = season_state(root / 'experiments.json', season)
  dial_report = {}
  if engine(root) == 'dials':
    vetoes, moves = load_vetoes(root / 'vetoes.json'), {}
    for _ in range(MAX_JUDGE_ROUNDS):
      before = state_doc(state)
      state, dial_report = judge_dials(data, state, vetoes, situation_miles_per_hour=miles_per_hour)
      moves.update({k: r['status'] for k, r in dial_report.items() if str(r.get('status', '')).startswith('moved to')})
      if state_doc(state) == before:
        break
    for key, text in moves.items():   # a later round reports the new center: keep what moved it there
      dial_report[key].setdefault('moved', text)
  # cruising, uphill and downhill speeds are not dials any more: they are picked from the car's measured MPG at each
  # speed in that grade and condition (speed_curve.py), every stored drive, whoever drove
  from openpilot.starpilot.efficiency import speed_curve
  from openpilot.starpilot.efficiency.dials import start_values
  picked = ('cruise', 'uphill', 'downhill')   # experiment.SPEED_PICKS
  for key in [k for k in state if k.split('|')[0] in picked]:
    state[key] = new_situation(key.split('|')[0])
  for key in [k for k in dial_report if k.split('|')[0] in picked]:
    dial_report[key] = {'status': 'chosen from the measured MPG by speed', 'center': encode(key.split('|')[0], start_values(key.split('|')[0]))}
  doc = {'version': 1, 'winners': {k: r['winner'] for k, r in results.items() if r['winner']}, 'results': results,
         'corrections': corrections, 'season': season, 'budget': budget, 'dials': state_doc(state, season, seasons),
         'dial_results': dial_report, 'testing': testing_plan(drives, season, state, dial_report),
         'speeds': speed_curve.condition_tables(all_drives, corrections, current_season(all_drives),
                                                speed_curve.current_climate(all_drives),
                                                mode=speed_curve.current_mode(all_drives))}
  from openpilot.starpilot.efficiency.store import _atomic_write
  _atomic_write(root / 'experiments.json', doc)   # synced: the comma loses power the moment the car turns off
  return doc


def main() -> None:
  """python -m openpilot.starpilot.efficiency.experiment_learn <efficiency root>: judge the stored drives now.
  efficiencyd runs this beside itself as a drive starts (the end of a drive is a power cut, nothing runs there)."""
  import os
  import sys
  try:
    os.nice(19)
    from openpilot.starpilot.vision_cpu import LITTLE_CORES
    os.sched_setaffinity(0, set(LITTLE_CORES))
  except (OSError, AttributeError, ImportError):
    pass
  update(Path(sys.argv[1]))


if __name__ == '__main__':
  main()


def report_lines(doc: dict) -> list[str]:
  c = doc.get('corrections') or {}
  lines = ['Fuel experiments (BlueDriver, battery-adjusted, corrected for climb and speed change'
           + (f": {c.get('climb', 0) * 1000:.2f} gal per km climbed, {c.get('source', '?')})" if c else ')')]
  if doc.get('season'):
    lines.append(f"  season: {doc['season']} drives only (outside temperature band)")
  b = doc.get('budget') or {}
  if b:
    lines.append(f"  time budget: {b.get('budget_min_per_hr', 0):g} min/hr, {b.get('left_min_per_hr', 0):g} left after the chosen variants")
  plan = (doc.get('testing') or {}).get('situations') or {}
  for key, r in sorted((doc.get('dial_results') or {}).items()):
    if not key.startswith('_'):
      t = plan.get(key) or {}
      how = ('' if not t or 'chosen from' in str(r.get('status')) else '  parked this season' if t.get('parked') else
             f"  probes {100 * t.get('probe_share', 0):.0f}% of the time, {100 * t.get('fuel_share', 0):.0f}% of the fuel")
      lines.append(f"  dials {key:16s} {r.get('status', '?')}  [center {r.get('center')}]{how}"
                   + (f"  ({r['moved']})" if r.get('moved') and r.get('moved') != r.get('status') else ''))
  for key, r in sorted(doc.get('results', {}).items()):
    scores = ', '.join(f'{v} {x:.2f}' for v, x in r['gal_per_100mi'].items())
    lines.append(f"  {key:22s} {r['status']}  [gal/100mi: {scores}]")
  return lines
