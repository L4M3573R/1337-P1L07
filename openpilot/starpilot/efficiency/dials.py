"""Self-learning fuel efficiency with dials: instead of a few fixed variants, each situation has settings it tunes on
its own, starting from the comma's normal driving and closing in on what saves the most fuel (the driver, 2026-11-17:
"I wanted it to dial in on its own savings"; steady driving should find how far to let the speed dip before it
gets back on the throttle, and when Pulse and Glide is worth it at all).

Per situation (category|context, as in experiment.py) there is a center (the best setting found so far, starting at
normal) and a step per dial. An episode drives either the center or a probe: the center with one dial moved one step
up or down. experiment_learn judges each probe against the center on the same roads (curve class, climate, season,
corrected for climb and speed change); a probe that saves at least MIN_GAIN with CONFIDENCE becomes the new center
(so it keeps moving the way that pays; a second move the same way doubles the step again, up to its first size), and
once both directions of a dial have been measured without beating the center, that dial's step halves (it closes in)
until it reaches its finest step. A dial at its finest step with neither side winning is settled. Each season
(outside-temperature band) keeps its own centers and steps. Moves that cost time are only accepted while the whole set of centers stays within
the driver's 4 minutes per engaged hour (experiment.TIME_BUDGET_S_PER_H); each episode's time also counts against
that drive's budget, and probes that cost time are not drawn once it is used.

A variant is written as its dial values, e.g. 'a0.85' or 'b2.0p1.2g0', so the fuel ledger records exactly what ran.
The driver's limits are dial ranges: dips and sags at most 2 mph under the set speed, downhill carry at most 3 over,
the Pulse and Glide band at most 5 mph, never a shorter following distance (following only shapes acceleration).
"""
from __future__ import annotations

import json
import re
from dataclasses import dataclass, field
from pathlib import Path

MPH = 0.44704
EXPLOIT = 0.5            # an episode drives the center this often, a probe otherwise
PULSE_GLIDE_ON_MPH = 0.75   # a Pulse and Glide band under this is off
# The Pulse and Glide band is not searched in small steps from zero: a band whose glide ends before the engine has
# stopped (coast.MIN_GLIDE_S) is gas-and-lift with the engine running, worse than steady cruise, and the search used
# to halve its way down into exactly those (2 mph, then 1, then 0.5, which is "off" under another name: that probe,
# identical to its center, read 4.9 % better at 89 % on 2026-12-02). From off, the probe is the smallest band that
# pays at the speed the situation stands for; from there the band moves by its step and never back under that.
# Highway only (the driver, 2026-12-03: "it's only for this speed band, I can't speak on others"): the engine's
# stopping time is measured at 55 mph and up, the slower situations search their band as before.
PULSE_GLIDE_REFERENCE_MPH = {'60+': 65.0}
PULSE_GLIDE_GRID_MPH = 0.5
# Dial definitions; a state file of another epoch starts over. 2 (2026-12-01): the steps had been halved by probes
# that only looked like losses (under 3 % on a few noisy miles, at unmatched speeds) down to effects too small to
# measure; they start again at the first step and the stored drives are judged again under the new rules.
DIALS_EPOCH = 2
# Each season (experiment_learn.SEASON_BANDS; cold is under 10 C) keeps its own centers and steps (2026-12-02): the
# judge only weighs the current season's driving, but the state was one for the whole year, so the warm season's
# centers and its narrowed steps carried straight into the cold. In experiments.json the season in force stays where
# it always was ('dials': {'category|context': ...}, what the experimenter reads), named by '_season'; every season's
# state is kept under '_seasons'. A file without them is the current season's state.
SEASON_KEY, SEASONS_KEY = '_season', '_seasons'
ANY_SEASON = 'any'   # no outside temperature reading yet
# Situations learned once for every speed (experiment.POOLED, 2026-11-25): their older per-band states are dropped, so
# they start over from normal (the stop dials had also been halved down to untestable steps by false vetoes).
POOLED = ('follow', 'hold', 'stop', 'approach')
# Speeding up is learned apart for an engine that is already running and for electric driving (2026-12-01): the same
# 600 m burned 2.57 gal/100 mi from an engine start against 1.80 from an electric one, so one pooled setting was
# judged mostly on which of the two a probe happened to get.
ACCELERATE_CONTEXTS = ('engine', 'ev')


@dataclass(frozen=True)
class Dial:
  key: str        # one letter, as written in the variant
  name: str
  low: float
  high: float
  start: float    # the comma's normal driving
  step: float     # first probe distance
  finest: float   # the step it stops halving at
  slower: int     # +1: a higher value is slower driving, -1: a lower value is, 0: neither (no time cost, no veto)
  digits: int = 2
  probe_low: float | None = None   # probes stay at or above this; the range under it is only ever chosen from measurement

  def clamp(self, x: float) -> float:
    return min(self.high, max(self.low, x))

  def fmt(self, x: float) -> str:
    return f'{x:.{self.digits}f}'


# category -> its dials. Acceleration shares are of the planner's own cruise acceleration at that speed.
DIALS: dict[str, tuple[Dial, ...]] = {
  'launch': (Dial('a', 'take-off strength', 0.5, 1.0, 1.0, 0.15, 0.05, -1),),
  'accelerate': (Dial('a', 'acceleration strength', 0.5, 1.0, 1.0, 0.15, 0.05, -1),
                 Dial('e', 'ease off before the set speed (mph)', 0.0, 6.0, 0.0, 2.0, 0.5, +1, 1)),
  # g (2026-12-01): following is 47 % of the comma's fuel and 44 % of what its braking throws away; the car copies
  # every speed change of the car ahead. With g the gap may open this far beyond where the planner settles before
  # the car speeds up after it (braking is never touched). Old variants without it read as g 0.
  'follow': (Dial('a', 'speed-up strength behind a car', 0.4, 1.0, 1.0, 0.2, 0.05, -1),
             Dial('g', 'the gap may open this many seconds before closing up (0 = normal)', 0.0, 1.5, 0.0, 0.5, 0.25, +1)),
  'ev': (Dial('a', 'acceleration strength in EV range', 0.25, 1.0, 1.0, 0.25, 0.05, -1),),
  'stop': (Dial('r', 'stopping rate (m/s2; lower starts slowing earlier and gentler)', 0.3, 2.0, 2.0, 0.5, 0.1, -1),),
  'approach': (Dial('h', 'lift off this many seconds before catching a slower car (0 = normal)', 0.0, 20.0, 0.0, 6.0,
                    2.0, +1, 1),),
  'pulse_glide': (Dial('b', 'Pulse and Glide band (mph; 0 = off)', 0.0, 5.0, 0.0, 2.0, 0.5, +1, 1),
                  Dial('p', 'pulse strength (share of the normal pulse)', 0.6, 1.4, 1.0, 0.2, 0.05, 0),
                  Dial('g', 'glide regen (m/s2 beyond the plain coast; 0 = coast)', 0.0, 0.6, 0.0, 0.2, 0.05, 0)),
  # negative is over the set speed: never probed, only chosen from the car's measured MPG by speed (speed_curve.py),
  # and only as far as experiment.json's cruise_over_mph allows (0 unless the driver sets it)
  'cruise': (Dial('u', 'cruise under the set speed (mph; negative: over)', -2.0, 2.0, 0.0, 1.0, 0.25, +1, probe_low=0.0),),
  'hold': (Dial('d', 'dip allowed before the throttle comes back (mph)', 0.0, 2.0, 0.0, 1.0, 0.25, +1),
           Dial('k', 'recovery strength after a dip', 0.3, 1.0, 1.0, 0.25, 0.05, -1)),
  'uphill': (Dial('s', 'sag on uphills (mph)', 0.0, 2.0, 0.0, 1.0, 0.25, +1),),
  'downhill': (Dial('c', 'carry over the set speed downhill (mph)', 0.0, 3.0, 0.0, 1.5, 0.25, 0),),
}

LATER_DIALS = {'follow': ('g',)}   # dials added after variants of the category were already stored

_PART = re.compile(r'([a-z])(-?\d+(?:\.\d+)?)')


def start_values(category: str) -> dict[str, float]:
  return {d.key: d.start for d in DIALS[category]}


def encode(category: str, values: dict[str, float]) -> str:
  return ''.join(d.key + d.fmt(d.clamp(values.get(d.key, d.start))) for d in DIALS[category])


def decode(category: str, variant: str) -> dict[str, float] | None:
  """Dial values of a variant string, or None when it is not a valid one for this category (an old named variant)."""
  if category not in DIALS or not isinstance(variant, str):
    return None
  parts = _PART.findall(variant)
  if ''.join(k + v for k, v in parts) != variant:
    return None
  values = {k: float(v) for k, v in parts}
  dials = {d.key: d for d in DIALS[category]}
  if not values or not set(values) <= set(dials) or len(parts) != len(values):
    return None
  # a dial added later (LATER_DIALS) is at its start in variants written before it; any other dial must be there
  if any(d.key not in values and d.key not in LATER_DIALS.get(category, ()) for d in DIALS[category]):
    return None
  values = {d.key: values.get(d.key, d.start) for d in DIALS[category]}
  if any(not dials[k].low - 1e-9 <= x <= dials[k].high + 1e-9 for k, x in values.items()):
    return None
  return values


def normalized(category: str, variant: str) -> str:
  """A dial variant as it is written today (an older one gains the dials added since); anything else unchanged."""
  values = decode(category, variant)
  return encode(category, values) if values is not None else variant


def is_dial_variant(category: str, variant: str) -> bool:
  return decode(category, variant) is not None


def pulse_glide_pays(context: str | None, set_mps: float, values: dict[str, float]) -> bool:
  """This Pulse and Glide setting is off, the situation is not the highway, or its glide from this set speed lasts
  long enough for the engine to stop."""
  from openpilot.starpilot.controllers.coast import glide_pays
  band = values.get('b', 0.0)
  if band < PULSE_GLIDE_ON_MPH or context not in PULSE_GLIDE_REFERENCE_MPH:
    return True
  return glide_pays(set_mps, band * MPH, values.get('g', 0.0))


def first_band_mph(context: str | None, high: float = 5.0) -> float | None:
  """The smallest Pulse and Glide band (on the half-mph grid) whose glide pays at the speed this situation stands
  for; None when even the driver's largest band does not (then there is nothing to try)."""
  set_mph = PULSE_GLIDE_REFERENCE_MPH.get(context or '')
  if set_mph is None:
    return None
  band = PULSE_GLIDE_GRID_MPH * 2
  while band <= high + 1e-9:
    if pulse_glide_pays(context, set_mph * MPH, {'b': band}):
      return band
    band += PULSE_GLIDE_GRID_MPH
  return None


def pulse_glide_band_allowed(context: str | None, values: dict[str, float]) -> bool:
  """Off, or a band at or above the first one that pays in this situation."""
  band = values.get('b', 0.0)
  if band < PULSE_GLIDE_ON_MPH:
    return band < 1e-9   # "on" under the switch-on band is off under another name: not a setting of its own
  if context not in PULSE_GLIDE_REFERENCE_MPH:
    return True   # only the highway is held to a first band
  first = first_band_mph(context)
  return first is not None and band >= first - 1e-9


# ---------- per-situation state (center and steps), stored in experiments.json ----------
@dataclass
class Situation:
  center: dict[str, float]
  step: dict[str, float]
  cost_min_per_100mi: float = 0.0   # the center's extra time over normal driving
  moves: int = 0
  # dial key -> the direction (+1 / -1) of its last move, until its step next halves: a second move the same way
  # doubles the step (experiment_learn.judge_dials)
  last: dict[str, int] = field(default_factory=dict)

  def probes(self, category: str, context: str | None = None) -> list[tuple[str, str, int]]:
    """(variant, dial key, direction) for every one-step move of one dial that stays in range. With the situation's
    context the Pulse and Glide band keeps to bands whose glide pays (first_band_mph): from off straight to the
    smallest such band, never under it again, and back to off from it."""
    out = []
    ladder = category == 'pulse_glide' and context in PULSE_GLIDE_REFERENCE_MPH
    first = first_band_mph(context) if ladder else None
    for d in DIALS[category]:
      if category == 'pulse_glide' and d.key in ('p', 'g') and self.center['b'] < PULSE_GLIDE_ON_MPH:
        continue   # with Pulse and Glide off its pulse and glide change nothing: only the band is worth probing
      for direction in (+1, -1):
        x = d.clamp(self.center[d.key] + direction * self.step[d.key])
        if d.probe_low is not None:
          x = max(x, d.probe_low)
        if ladder and d.key == 'b':
          off = self.center['b'] < PULSE_GLIDE_ON_MPH
          if first is None:
            x = d.start if not off else self.center['b']        # no band pays here: only ever back to off
          elif off:
            x = first if direction > 0 else self.center['b']    # off: the one probe is the first band that pays
          elif x < first - 1e-9:
            x = d.start                                         # under the first band is off
        if abs(x - self.center[d.key]) > 1e-9:
          out.append((encode(category, {**self.center, d.key: x}), d.key, direction))
    return out

  def as_doc(self) -> dict:
    return {'center': self.center, 'step': self.step, 'cost_min_per_100mi': round(self.cost_min_per_100mi, 3),
            'moves': self.moves, **({'last': self.last} if self.last else {})}

  def copy(self) -> Situation:
    return Situation(dict(self.center), dict(self.step), self.cost_min_per_100mi, self.moves, dict(self.last))


def new_situation(category: str) -> Situation:
  return Situation(start_values(category), {d.key: d.step for d in DIALS[category]})


def _situations(dials: dict) -> dict[str, Situation]:
  """'category|context' -> Situation out of one stored state (keys that are not a situation of today are left out)."""
  out = {}
  for key, s in dials.items():
    category = key.split('|')[0]
    if key.startswith('_') or category not in DIALS or not isinstance(s, dict):
      continue
    if category in POOLED and key != f'{category}|all':
      continue   # a per-band state from before the pooling
    if category == 'accelerate' and key.split('|', 1)[1] not in ACCELERATE_CONTEXTS:
      continue
    center = decode(category, encode(category, s.get('center', {})))
    step = s.get('step', {})
    if center is None or not isinstance(step, dict):
      continue
    steps = {d.key: min(d.step, max(d.finest, float(step.get(d.key, d.step)))) for d in DIALS[category]}
    last = s.get('last') if isinstance(s.get('last'), dict) else {}
    out[key] = Situation(center, steps, float(s.get('cost_min_per_100mi', 0.0)), int(s.get('moves', 0)),
                         {d.key: int(last[d.key]) for d in DIALS[category] if last.get(d.key) in (1, -1)})
  return out


def _dials_doc(path: Path | None) -> dict | None:
  """The 'dials' part of experiments.json, or None when there is no valid one of this DIALS_EPOCH."""
  try:
    doc = json.loads(path.read_text()) if path is not None else {}
    dials = doc.get('dials', {}) if isinstance(doc, dict) else {}
    return dials if isinstance(dials, dict) and dials.get('_epoch') == DIALS_EPOCH else None
  except (OSError, ValueError, TypeError, AttributeError):
    return None


def load_state(path: Path | None) -> dict[str, Situation]:
  """'category|context' -> Situation of the season in force (what the experimenter drives); {} (start over) when
  there is no valid state of this DIALS_EPOCH."""
  try:
    dials = _dials_doc(path)
    return _situations(dials) if dials is not None else {}
  except (ValueError, TypeError, AttributeError):
    return {}


def load_seasons(path: Path | None) -> tuple[str | None, dict[str, dict[str, Situation]]]:
  """(the season the stored state in force belongs to, season -> its state). A file from before the seasons were
  kept apart has neither: (None, {}), and its state (load_state) is taken as the current season's."""
  try:
    dials = _dials_doc(path) or {}
    seasons = dials.get(SEASONS_KEY)
    named = dials.get(SEASON_KEY)
    return (named if isinstance(named, str) else None,
            {k: _situations(v) for k, v in seasons.items() if isinstance(k, str) and isinstance(v, dict)}
            if isinstance(seasons, dict) else {})
  except (ValueError, TypeError, AttributeError):
    return None, {}


def from_other_season(state: dict[str, Situation]) -> dict[str, Situation]:
  """A season with no state of its own yet starts where another season ended up (a sensible first guess), but
  searches from there at the first steps again: what was narrowed down in the warm is not known in the cold."""
  return {key: Situation(dict(s.center), {d.key: d.step for d in DIALS[key.split('|')[0]]}, s.cost_min_per_100mi)
          for key, s in state.items()}


def season_state(path: Path | None, season: str | None) -> tuple[dict[str, Situation], dict[str, dict[str, Situation]]]:
  """(the state to judge this season from, every season's stored state). The season's own state when it has one; a
  file without seasons is this season's; otherwise the state in force (another season's) as a starting point."""
  season = season or ANY_SEASON
  current = load_state(path)
  named, seasons = load_seasons(path)
  if named is not None:
    seasons[named] = current   # the state in force is the newest word on its season
  if season in seasons:
    return {k: s.copy() for k, s in seasons[season].items()}, seasons
  if named is None:
    return current, seasons
  return from_other_season(current), seasons


def state_doc(state: dict[str, Situation], season: str | None = None,
              seasons: dict[str, dict[str, Situation]] | None = None) -> dict:
  """The 'dials' part of experiments.json: the state in force and, with a season, every season's state (this one's
  replaced by `state`)."""
  doc = {'_epoch': DIALS_EPOCH, **{k: s.as_doc() for k, s in sorted(state.items())}}
  if season is not None or seasons:
    season = season or ANY_SEASON
    kept = {**(seasons or {}), season: state}
    doc[SEASON_KEY] = season
    doc[SEASONS_KEY] = {name: {k: s.as_doc() for k, s in sorted(st.items())} for name, st in sorted(kept.items())}
  return doc


# ---------- what a setting does to the plan, and what it costs in time ----------
def slower_than(category: str, values: dict[str, float], other: dict[str, float]) -> bool:
  """values drives slower than other on at least one dial (so it can cost time / be vetoed)."""
  return any(d.slower and (values[d.key] - other[d.key]) * d.slower > 1e-9 for d in DIALS[category])


def costs_time(category: str, values: dict[str, float]) -> bool:
  return slower_than(category, values, start_values(category))


def vetoed_values(category: str, context: str, vetoes: dict[str, int], limit: int) -> list[dict[str, float]]:
  """The dial settings the driver pressed on during in this situation (slower-than-normal ones only)."""
  prefix = f'{category}|{context}|'
  out = []
  for key, count in vetoes.items():
    if count >= limit and key.startswith(prefix):
      values = decode(category, key[len(prefix):])
      if values is not None and costs_time(category, values):
        out.append(values)
  return out


def too_fast_values(category: str, context: str, vetoes: dict[str, int], limit: int) -> list[dict[str, float]]:
  """The faster-than-normal settings the driver turned the set speed down during, in this situation."""
  prefix = f'{category}|{context}|'
  out = []
  for key, count in vetoes.items():
    if count >= limit and key.startswith(prefix):
      values = decode(category, key[len(prefix):])
      if values is not None and faster_than_normal(category, values):
        out.append(values)
  return out


def faster_than_normal(category: str, values: dict[str, float]) -> bool:
  start = start_values(category)
  return any(d.slower and (values[d.key] - start[d.key]) * d.slower < -1e-9 for d in DIALS[category]) and \
    not costs_time(category, values)


def blocked_as_too_fast(category: str, values: dict[str, float], refused: list[dict[str, float]]) -> bool:
  """What was too fast for the driver rules out every setting that is as fast or faster on every dial."""
  slow = [d for d in DIALS.get(category, ()) if d.slower]
  return bool(slow) and any(all((values[d.key] - v[d.key]) * d.slower <= 1e-9 for d in slow) for v in refused)


def blocked_by_veto(category: str, values: dict[str, float], vetoed: list[dict[str, float]]) -> bool:
  """A veto is a bound, not one setting: what was too slow for the driver rules out every setting that is as slow or
  slower on every dial (2026-11-17 review: with 1 mph under vetoed, 2 mph under was still drawn)."""
  slow = [d for d in DIALS.get(category, ()) if d.slower]
  return bool(slow) and any(all((values[d.key] - v[d.key]) * d.slower >= -1e-9 for d in slow) for v in vetoed)


def step_back(category: str, center: dict[str, float], step: dict[str, float], vetoed: list[dict[str, float]]) -> dict[str, float]:
  """The center, moved toward normal driving on every slower dial until no veto covers it."""
  center = dict(center)
  for _ in range(64):
    if not blocked_by_veto(category, center, vetoed):
      break
    moved = False
    for d in DIALS[category]:
      if d.slower and (center[d.key] - d.start) * d.slower > 1e-9:
        x = center[d.key] - d.slower * max(step.get(d.key, d.finest), d.finest)
        center[d.key] = d.clamp(max(x, d.start) if d.slower > 0 else min(x, d.start))
        moved = True
    if not moved:
      break
  return center


@dataclass(frozen=True)
class Effect:
  target_offset_mps: float = 0.0      # under (negative) or over (positive, downhill) the set speed, ramped in
  accel_max: float | None = None      # cap on the cruise acceleration
  stop_rate: float | None = None      # a stop: hold one steady slowdown at this rate from first sight
  pulse_glide: tuple[float, float, float] | None = None   # band (m/s), pulse scale, glide extra: Pulse and Glide on
  pulse_glide_off: bool = False       # Pulse and Glide explicitly off (band 0)


def effect(category: str, values: dict[str, float], *, v_ego: float, v_target: float, normal: float,
           below_target_mps: float, climbing: bool = False, closing_s: float = float('inf'), coast: float = 0.0) -> Effect:
  """What a setting does now. normal: the planner's own cruise acceleration at this speed; below_target_mps: how far
  the car is under the speed it is being asked for (its own target, an experiment's offset included); climbing: a hold
  already used its dip and is winning the speed back (the experimenter keeps that state, so the edge cannot flicker);
  closing_s: seconds until the car would catch the slower car ahead; coast: the car's lift-off deceleration now."""
  if category == 'approach':
    return Effect(accel_max=coast if values['h'] > 0 and closing_s < values['h'] else None)
  if category in ('launch', 'follow', 'ev'):
    return Effect(accel_max=values['a'] * normal if values['a'] < 1.0 - 1e-9 else None)
  if category == 'accelerate':
    a = values['a'] * normal
    ease = values['e'] * MPH
    if ease > 0 and below_target_mps < ease:
      a *= 0.35 + 0.65 * max(below_target_mps, 0.0) / ease   # tapers toward the set speed instead of arriving hard
    return Effect(accel_max=a if a < normal - 1e-9 else None)
  if category == 'stop':
    return Effect(stop_rate=values['r'] if values['r'] < 2.0 - 1e-9 else None)
  if category == 'pulse_glide':
    if values['b'] < PULSE_GLIDE_ON_MPH:
      return Effect(pulse_glide_off=True)
    return Effect(pulse_glide=(values['b'] * MPH, values['p'], values['g']))
  if category == 'cruise':
    return Effect(target_offset_mps=-values['u'] * MPH)
  if category == 'hold':
    dip = values['d'] * MPH
    if dip > 0 and not climbing and below_target_mps < dip:
      return Effect(accel_max=0.0)   # the throttle stays where it is: the speed may dip this far before it acts
    if values['k'] < 1.0 - 1e-9 and below_target_mps > 0:
      return Effect(accel_max=values['k'] * normal)   # and climbs back this gently
    return Effect()
  if category == 'uphill':
    return Effect(target_offset_mps=-values['s'] * MPH)
  if category == 'downhill':
    return Effect(target_offset_mps=values['c'] * MPH)
  return Effect()


def episode_time_s(category: str, values: dict[str, float], *, v_ego: float, v_target: float, normal_at) -> float:
  """Extra seconds an episode starting now costs over normal driving, for the ones whose cost is known up front
  (speeding up: dv / 2a longer at a lower rate). The ongoing costs (under the set speed, dips, Pulse and Glide, stops)
  are counted per second by the experimenter."""
  if category not in ('launch', 'accelerate'):
    return 0.0
  dv = max(v_target - v_ego, 0.0)
  if dv <= 0:
    return 0.0
  normal = normal_at(v_ego + dv / 2.0)
  a = max(values['a'], 0.05) * normal
  extra = dv / 2.0 * (1.0 / a - 1.0 / normal)
  if category == 'accelerate' and values['e'] > 0:
    ease = min(values['e'] * MPH, dv)
    extra += ease / 2.0 * (1.0 / (0.675 * a) - 1.0 / a)   # the taper averages about two thirds of the rate
  return max(extra, 0.0)


def capped_accel_time_s(cap: float, normal: float, v: float, v_target: float, dt: float) -> float:
  """Extra seconds per dt while a setting caps the acceleration below the normal one and the car is under the speed
  it is heading for (v_target: the set speed, or a slower car ahead's): the share of the acceleration taken away
  times how far under that speed the car still is. 2026-12-02: softer acceleration behind a car (follow a), to stay
  electric (ev a) and a gentler climb back with no dip allowed (hold k, d 0) were charged no time at all, so their
  minutes never counted against the driver's 4 per hour."""
  if not (normal > 0 and v_target > v and cap < normal):
    return 0.0
  return dt * (1.0 - max(cap, 0.0) / normal) * (v_target - v) / max(v_target, 1.0)


def ongoing_time_s(category: str, values: dict[str, float], v_target: float, dt: float) -> float:
  """Extra seconds per dt of driving under the set speed: distance at a lower speed takes v_set / v longer."""
  if v_target <= 1.0:
    return 0.0
  under = {'cruise': values.get('u', 0.0), 'uphill': values.get('s', 0.0),
           'hold': values.get('d', 0.0) / 2.0,                      # a dip averages about half its allowance
           'pulse_glide': values.get('b', 0.0) / 2.0 if values.get('b', 0.0) >= PULSE_GLIDE_ON_MPH else 0.0}.get(category, 0.0)
  if under <= 0:
    return 0.0
  return dt * (v_target / max(v_target - under * MPH, 1.0) - 1.0)
