"""Self-learning fuel efficiency: while the comma controls speed it tries different ways of driving, the BlueDriver
measures each one, and the winner is kept per situation.

Each CATEGORY applies in one situation (a launch, a hill, cruising, following a car, ...) and has variants. When the car
enters that situation (an episode) one variant is drawn: each variant until it has been tried, then the learned winner
4 times in 5 and another one 1 time in 5, so a change (season, tires) is still noticed. A variant only shapes the plan
through limits the planner already takes the minimum of: a lower cruise target, a lower acceleration cap, Pulse and
Glide on or off. Holding the pedal flat while cruising ('hold'/'flat') is such a cap too: no added throttle to win back
a small speed loss, until the car is HOLD_BAND_MPH under the set speed (every cruising band, including 60+ mph where
Pulse and Glide is off). The one exception is the downhill carry, up to DOWNHILL_CARRY_MPH over the set speed (the
driver's allowance). Variants that cost time are not drawn once the drive has used its time budget (TIME_BUDGET_S_PER_H).
Following a car, Force Stop, curve speed and the driver's pedals always come first: the planner applies these limits
after its own, and every episode ends the moment the driver touches a pedal.

plannerd calls Experimenter.sample() every plan; efficiencyd tags the fuel ledger with tag() of the episode in force;
experiment_learn turns the tagged stretches into the winners file read here (load_winners).
"""
from __future__ import annotations

import json
import math
import random
from dataclasses import dataclass, field
from pathlib import Path

MPH = 0.44704
TIME_BUDGET_S_PER_H = 240.0    # at most 4 extra minutes per engaged hour, 2 per half hour (the driver, 2026-11-15)
BUDGET_GRACE_S = 30.0          # what the very first drive may spend before its engaged minutes have earned it
# The budget is kept across drives (review 2026-11-17: counted per ignition with the grace never repaid, short drives
# were allowed 13 min/hr): engaged and spent seconds carry over in <efficiency>/budget.json, scaled down to the last
# BUDGET_WINDOW_S of engaged driving, so an overspend is paid back by the next drives.
BUDGET_WINDOW_S = 2 * 3600.0
BUDGET_FILE = 'budget.json'
UPFRONT_COST = ('launch', 'accelerate')   # their whole cost is charged when the episode starts
EXPLORE = 0.2                  # after learning, a non-winning variant is still tried this often
EPISODE_M = 1000.0             # cruising and following episodes are redrawn every kilometre
GRADE_ENTER = 0.025            # a hill episode starts past 2.5 % grade...
GRADE_EXIT = 0.015             # ...and lasts until the grade is back under 1.5 %
MIN_EPISODE_S = 15.0           # an episode lasts at least this long (unless a pedal, a stop or disengaging ends it):
                               # shorter ones cannot be measured (the BlueDriver reads fuel about once a second)
CRUISE_MIN_MPS = 25 * MPH      # hill, cruise and Pulse and Glide experiments run above this
PULSE_GLIDE_MAX_MPS = 60 * MPH # above 60 mph Pulse and Glide measured 5 % worse than steady cruise (2026-11-14)
EV_MAX_MPS = 40 * MPH          # the hybrid's electric cruising range (the learner's EV cut-off refines it later)
EV_MIN_SOC = 45.0              # battery %: below this the engine runs anyway, so the EV experiment would only cost time
LAUNCH_END_MPS = 20 * MPH
LAUNCH_MAX_S = 20.0
FOLLOW_GAP_S = 3.0             # a car ahead within this time gap starts "following"...
FOLLOW_EXIT_GAP_S = 4.5        # ...which lasts until the gap opens past this
RAMP_MPS2 = 0.3                # how fast a speed offset is put on or taken off
DOWNHILL_CARRY_MPH = 3.0      # the driver's allowance over the set speed on downhills (was 2 until 2026-11-15)
# Launches and speeding up: a share of the planner's own acceleration at that speed ('normal': the planner's). A fixed
# 0.5 m/s2 (a third of normal at 11 mph) was far too slow on 2026-11-14 and the driver had to press on.
ACCEL_VARIANTS = {'gentle': 0.75, 'moderate': 0.9}
NORMAL_ACCEL_BP = (0.0, 10.0, 25.0, 40.0)   # m/s: the planner's A_CRUISE_MAX table
NORMAL_ACCEL_V = (1.6, 1.2, 0.8, 0.6)
VETO_LIMIT = 2                 # the driver pressed the gas during a slower variant this many times: never offer it there
SLOWER_VARIANTS = {'gentle', 'moderate', 'smooth', 'sag3', 'under2', 'under4', 'flat', 'regen', 'lift'}
ACCELERATE_GAP_MPS = 3 * MPH   # the set speed this far above the car's speed: an "accelerate" episode...
ACCELERATE_MIN_ACCEL = 0.1     # ...once the car is actually speeding up (not still slowing behind a car or into a turn)
FOLLOW_SMOOTH_ACCEL = 0.6
EV_GENTLE_ACCEL = 0.3
STOP_REGEN_DECEL = 1.0         # m/s2 of braking the hybrid can still put back into the battery at speed (~30 kW, energy.py)
STOP_ENTER_DECEL = 0.3         # a stop episode starts once stopping needs this much: early enough to coast into it
                               # (0.5 until 2026-11-25: the slowest stop setting then could only start braking late)
STOP_MAX_DECEL = 1.6           # a stop first seen needing more than this is no experiment: it brakes as it must
STOP_MIN_MPS = 6.0
STOP_GAP_M = 6.0               # a stopped car ahead: the stop is this far behind it (the planner's standstill gap)
# A gas press counts against a slower setting only while that setting was holding the car back (within this long
# before the press): its lower target kept the car under the set speed, its acceleration cap was what the car was
# accelerating at, its glide had the car under the set speed, or its stop slowdown was asking the car to slow.
# 2026-11-23 17:31: a stopped "car" the radar saw 107 m out that was not there made the planner brake; the driver
# pressed on, and the gentle stop setting in force (not even braking yet) was blocked for good. Every gentler stop,
# speed-up and following setting ended up blocked by presses like that, and the learner never moved (2026-11-25).
VETO_WINDOW_S = 1.0
LIMIT_SPEED_MARGIN_MPS = 0.5 * MPH
LIMIT_ACCEL_MARGIN = 0.15      # m/s^2: the car accelerating within this of the cap means the cap is what holds it
# Situations whose setting is learned once for every speed (2026-11-25): split four ways by speed band, none of them
# collected enough driving in a week to judge a single setting.
POOLED = ('follow', 'hold', 'stop', 'approach')
POOLED_CONTEXT = 'all'
# Speeding up: one setting for an engine that is already running, one for electric driving (dials.ACCELERATE_CONTEXTS)
ACCELERATE_ENGINE, ACCELERATE_EV = 'engine', 'ev'
# The gap float behind a car (the follow dial g): the car holds its speed instead of speeding up after the car ahead
# while the gap is less than g seconds over where the planner had settled. Never below FOLLOW_FLOAT_MIN_MPS (slow
# traffic: an open gap there is an invitation), never while the car ahead is clearly leaving, and once the float is
# used the car closes all the way back up before it floats again (no flicker at the edge, as the hold).
FOLLOW_FLOAT_MIN_MPS = 25 * MPH
FOLLOW_FLOAT_LEAVING_MPS = 1.5    # the car ahead pulling away faster than this: follow it
FOLLOW_FLOAT_CLOSED_S = 0.1       # closed up again within this of the settled gap
FOLLOW_SETTLED_MPS, FOLLOW_SETTLED_ACCEL = 0.3, 0.15   # speeds matched and steady: the gap now is the planner's own
FOLLOW_SETTLE_TAU_S = 3.0
FOLLOW_SETTLED_MAX_GAP_S = 3.5    # matched speeds further back than this are not a settled gap (replay 12-01: 6 s)
# Closing on a slower car ahead ('approach'): lift off and coast early instead of holding speed and braking late.
APPROACH_MIN_CLOSING_MPS = 2.0   # closing at least this fast on a moving car...
APPROACH_END_CLOSING_MPS = 0.5   # ...until the speeds about match
APPROACH_MAX_D_M = 150.0
APPROACH_TARGET_GAP_S = 1.8      # where the planner settles behind it (time gap plus the standstill gap)
APPROACH_TARGET_GAP_M = 6.0
APPROACH_LIFT_S = 8.0            # the fixed 'lift' variant: coast once catching up would take less than this
HOLD_BAND_MPH = 2.0            # 'flat': hold the throttle (no acceleration) until this far under the set speed (the driver's allowance)
# 1337 (2026-11-20 drive, 21:05:33): a hold switched the throttle cap 0 <-> off right at the dip edge, so a car riding
# the edge got 0 / +0.46 m/s^2 two or three times a second ("gas gas gas"). Once the dip is used the hold now climbs
# all the way back to within HOLD_RECOVERED_MPH of its target before it lets the speed dip again, and the throttle
# comes back in at HOLD_RESUME_JERK instead of in one step.
HOLD_RECOVERED_MPH = 0.2
HOLD_RESUME_JERK = 0.5         # m/s^3
HOLD_RAMP_MAX = 2.0            # m/s^2: past this the ramp no longer limits anything
SPEED_BANDS = ((30 * MPH, '25-30'), (45 * MPH, '30-45'), (60 * MPH, '45-60'), (math.inf, '60+'))

# category -> variants (the first is the baseline: the comma's normal driving)
CATEGORIES: dict[str, tuple[str, ...]] = {
  'launch': ('normal', 'moderate', 'gentle'),
  'accelerate': ('normal', 'moderate', 'gentle'),
  'follow': ('normal', 'smooth'),
  'uphill': ('hold', 'sag3'),
  'downhill': ('hold', 'carry3'),
  'ev': ('normal', 'gentle'),
  'pulse_glide': ('steady', 'pg'),
  'cruise': ('set', 'under2', 'under4'),
  'hold': ('normal', 'flat'),   # level cruising: correct small speed losses (normal) or hold the pedal flat
  'stop': ('normal', 'regen'),  # a stop ahead: the planner's own stop, or one steady regen-rate slowdown from first sight
  'approach': ('normal', 'lift'),  # closing on a slower car: hold speed and brake late, or lift off and coast early
}
# ('follow', 'smooth') and ('ev', 'gentle') joined on 2026-12-02: both cap the acceleration (they were already counted
# as slower for the driver's veto) but were drawn with the time budget used up and charged nothing.
COSTS_TIME = {('launch', 'gentle'), ('launch', 'moderate'), ('accelerate', 'gentle'), ('accelerate', 'moderate'),
              ('uphill', 'sag3'), ('pulse_glide', 'pg'), ('cruise', 'under2'), ('cruise', 'under4'), ('hold', 'flat'),
              ('stop', 'regen'), ('approach', 'lift'), ('follow', 'smooth'), ('ev', 'gentle')}
UNDER_MPH = {'sag3': 3.0, 'under2': 2.0, 'under4': 4.0}


def normal_accel(v: float) -> float:
  """About the planner's own cruise acceleration limit at speed v (its A_CRUISE_MAX table)."""
  bp, val = NORMAL_ACCEL_BP, NORMAL_ACCEL_V
  if v <= bp[0]:
    return val[0]
  for (x0, y0), (x1, y1) in zip(zip(bp, val, strict=True), zip(bp[1:], val[1:], strict=True), strict=False):
    if v <= x1:
      return y0 + (y1 - y0) * (v - x0) / (x1 - x0)
  return val[-1]


def band(v: float) -> str:
  return next(name for top, name in SPEED_BANDS if v < top)


def context_of(category: str, v: float, engine_on: bool | None = None) -> str:
  """The situation's context: one for every speed (POOLED), the engine's state for speeding up (an unknown state
  counts as running: the cautious side for fuel), else the speed band."""
  if category == 'accelerate':
    return ACCELERATE_EV if engine_on is False else ACCELERATE_ENGINE
  return POOLED_CONTEXT if category in POOLED else band(v)


def coast_accel(v: float, grade: float | None) -> float:
  """Lifting off: the car's natural coasting deceleration at v on this grade (light regen on the Elantra)."""
  from openpilot.starpilot.controllers.coast import G, regen_glide_accel
  g = grade if type(grade) in (int, float) and math.isfinite(grade) else 0.0
  return regen_glide_accel(v) - G * g / math.sqrt(1.0 + g * g)


# A test is learned for one speed band, so it ends once the car has left that band (traffic slowed, the road opened up):
# its fuel would otherwise be filed under the wrong speed (2026-11-18: a "60+ mph" follow test ran on at 56 mph). The
# margin stops a test flapping at a band edge; Pulse and Glide swings up to its 5 mph band by design, so it gets that too.
BAND_EXIT_MPS = 1.5 * MPH
PULSE_GLIDE_SWING_MPS = 5.0 * MPH
PULSE_GLIDE_EV_CONTEXTS = ('60+',)   # as dials.PULSE_GLIDE_REFERENCE_MPH: every glide here counts its band from EV
SPEED_BAND_CATEGORIES = ('follow', 'uphill', 'downhill', 'cruise', 'hold', 'pulse_glide')


def band_limits(context: str) -> tuple[float, float] | None:
  """(low, high) m/s of a speed band context, as band() assigns it; None for contexts that are not speed bands."""
  low = 0.0
  for top, name in SPEED_BANDS:
    if name == context:
      return low, top
    low = top
  return None


def outside_band(category: str, context: str, v: float) -> bool:
  """The speed is clearly outside the band this test is learned for (categories keyed by the car's own speed only)."""
  if category not in SPEED_BAND_CATEGORIES:
    return False
  limits = band_limits(context)
  if limits is None or not math.isfinite(v):
    return False
  margin = BAND_EXIT_MPS + (PULSE_GLIDE_SWING_MPS if category == 'pulse_glide' else 0.0)
  return not (limits[0] - margin <= v < limits[1] + margin)


@dataclass(frozen=True)
class Frame:
  t: float                      # monotonic seconds
  v_ego: float                  # m/s
  v_set: float                  # the driver's set speed, m/s (wheel speed)
  long_active: bool
  gas: bool = False
  brake: bool = False
  standstill: bool = False
  grade: float | None = None    # rise over run (pitch), None when unknown
  lead_gap_s: float = math.inf  # time gap to the car ahead
  stop_ahead: bool = False      # Force Stop, the model's stop, or a stopping lead
  soc: float | None = None      # hybrid battery %, from the BlueDriver
  pulse_glide_by_driver: bool = False  # the driver chose Pulse and Glide on or off this drive: leave it alone
  a_ego: float = 0.0            # m/s^2: a speed-up episode only starts while the car is actually speeding up
  blinker: bool = False         # a turn signal is on: a turn or lane change is coming, no experiment
  stop_distance_m: float | None = None  # metres to a stop ahead (Force Stop's line, or behind a stopped car)
  engine_warm: bool = True      # the engine can stop by itself: Pulse and Glide and electric-only need it (host: coolant)
  lead_d_m: float = math.inf    # metres to the car ahead
  lead_v: float | None = None   # its speed, m/s
  engine_on: bool | None = None # the engine is running (BlueDriver rpm); None without a reading


@dataclass(frozen=True)
class Plan:
  speed_ceiling_mps: float | None = None   # lower the cruise target to this
  speed_bonus_mps: float = 0.0             # downhill carry: raise an un-limited cruise target by this
  accel_max: float | None = None           # cap the cruise acceleration
  pulse_glide: bool | None = None          # turn Pulse and Glide on / off (None: leave it)
  tag: str | None = None                   # 'category|context|variant' for the fuel ledger
  pulse_glide_tuning: tuple | None = None   # dials: band (m/s), pulse scale, glide extra regen, the speed group


@dataclass
class Episode:
  category: str
  context: str
  variant: str
  start_t: float
  start_m: float
  number: int

  def tag(self) -> str:
    return f'{self.category}|{self.context}|{self.variant}'


STATUS_PATH = Path('/dev/shm/starpilot_efficiency_experiment.json')
STATUS_MAX_AGE_S = 2.0


def write_status(doc: dict, path: Path = STATUS_PATH) -> None:
  """plannerd -> efficiencyd: the episode in force (atomic replace; a missing /dev/shm just skips it)."""
  try:
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(doc, separators=(',', ':')))
    tmp.replace(path)
  except OSError:
    pass


def load_budget(path: Path | None) -> tuple[float, float] | None:
  """(engaged s, spent s) carried in from earlier drives, scaled to the budget window; None without a valid file."""
  try:
    doc = json.loads(path.read_text()) if path is not None else None
    engaged, spent = float(doc['engaged_s']), float(doc['spent_s'])
    if not (math.isfinite(engaged) and math.isfinite(spent)) or engaged < 0 or spent < 0:
      return None
    scale = min(1.0, BUDGET_WINDOW_S / engaged) if engaged > 0 else 1.0
    return engaged * scale, spent * scale
  except (OSError, ValueError, TypeError, KeyError, AttributeError):
    return None


def read_budget_totals(now: float, path: Path = STATUS_PATH) -> tuple[float, float] | None:
  """plannerd's running (engaged s, spent s) inside the budget window, for efficiencyd to keep on disk."""
  try:
    doc = json.loads(path.read_text())
    if isinstance(doc, dict) and isinstance(doc.get('t'), (int, float)) and 0 <= now - doc['t'] <= STATUS_MAX_AGE_S:
      engaged, spent = doc.get('total_engaged_s'), doc.get('total_spent_s')
      if isinstance(engaged, (int, float)) and isinstance(spent, (int, float)):
        return float(engaged), float(spent)
  except (OSError, ValueError, TypeError):
    pass
  return None


def read_tag(now: float, path: Path = STATUS_PATH) -> str | None:
  """The experiment tag in force, or None when plannerd's status is missing or stale (monotonic clock)."""
  try:
    doc = json.loads(path.read_text())
    if isinstance(doc, dict) and isinstance(doc.get('t'), (int, float)) and 0 <= now - doc['t'] <= STATUS_MAX_AGE_S:
      tag = doc.get('tag')
      return tag if isinstance(tag, str) and tag.count('|') == 2 else None
  except (OSError, ValueError, TypeError):
    pass
  return None


VETO_EPOCH = 3  # vetoes saved under an older epoch are ignored once: 2 (2026-11-15) after the variants were redefined;
                # 3 (2026-11-25) after a press had to hold the setting back to count: of epoch 2 only the set-speed-down
                # vetoes of faster settings are kept (those never depended on the press rule)


def load_vetoes(path: Path | None) -> dict[str, int]:
  """{'category|context|variant': times the driver pressed on during it} across drives (this VETO_EPOCH only)."""
  try:
    doc = json.loads(path.read_text()) if path is not None else {}
    vetoes = {k: int(v) for k, v in doc.get('vetoes', {}).items() if isinstance(k, str) and k.count('|') == 2}
    if doc.get('epoch') == VETO_EPOCH:
      return vetoes
    if doc.get('epoch') == 2:
      from openpilot.starpilot.efficiency.dials import decode, faster_than_normal
      def too_fast(key: str) -> bool:
        category, _, variant = key.split('|')
        values = decode(category, variant)
        return values is not None and faster_than_normal(category, values)
      return {k: v for k, v in vetoes.items() if too_fast(k)}
    return {}
  except (OSError, ValueError, TypeError, AttributeError):
    return {}


def save_vetoes(path: Path, vetoes: dict[str, int], background: bool = False) -> None:
  """Synced before the rename: a power cut must not leave an empty veto file. background: from plannerd's 20 Hz
  loop (experiment_host), where that sync must not make the planner wait (tens of milliseconds on the comma's
  storage): the text is made here and written by starpilot/background_io's thread."""
  text = json.dumps({'version': 1, 'epoch': VETO_EPOCH, 'vetoes': vetoes}, indent=1)
  from openpilot.starpilot.background_io import save_later, write_synced
  if background:
    save_later(path, text)
    return
  try:
    write_synced(path, text)
  except OSError:
    pass


def load_winners(path: Path | None) -> dict[str, str]:
  """{'category|context': variant} learned so far; {} when there is no (valid) file yet."""
  try:
    if path is None:
      return {}
    doc = json.loads(path.read_text())
    winners = doc.get('winners', {}) if isinstance(doc, dict) else {}
    return {k: v for k, v in winners.items() if isinstance(k, str) and isinstance(v, str) and
            k.split('|')[0] in CATEGORIES and v in CATEGORIES[k.split('|')[0]]}
  except (OSError, ValueError, TypeError, AttributeError):
    return {}


@dataclass
class Experimenter:
  winners: dict[str, str] = field(default_factory=dict)
  tried: dict[str, int] = field(default_factory=dict)   # 'category|context|variant' -> episodes this drive
  rng: random.Random = field(default_factory=random.Random)
  episode: Episode | None = None
  distance_m: float = 0.0
  engaged_s: float = 0.0
  spent_s: float = 0.0           # estimated extra trip time from experiments this drive
  offset_mps: float = 0.0        # applied speed offset (negative: under the set speed), ramped
  stop_decel: float = STOP_REGEN_DECEL  # the steady slowdown a 'regen' stop holds (the gentlest that still makes it)
  limiting_t: float | None = None   # last time the setting in force was holding the car back (see VETO_WINDOW_S)
  episodes: int = 0
  last_t: float | None = None
  was_standstill: bool = False
  cruise_turn: int = 0           # rotates the cruising experiments: Pulse and Glide, cruise speed, holding flat
  vetoes: dict[str, int] = field(default_factory=dict)   # 'category|context|variant' -> driver gas presses (all drives)
  vetoed_episode: int = 0        # the episode a veto was already counted for
  pulse_glide_max_mps: float = PULSE_GLIDE_MAX_MPS   # Pulse and Glide is only tried below this
  carry_engaged_s: float = 0.0   # engaged and spent seconds of earlier drives still inside the budget window
  carry_spent_s: float = 0.0
  grace_s: float = BUDGET_GRACE_S
  frame: Frame | None = None     # the frame being sampled (a draw may need the set speed)
  hold_climbing: bool = False    # a hold used its dip and is winning the speed back (see HOLD_RECOVERED_MPH)
  hold_ramp: float = 0.0         # the throttle cap easing back in while it climbs

  def _hold_throttle(self, below_mps: float, dip_mps: float, dt: float, active: bool) -> float | None:
    """A hold's throttle cap now: 0.0 while the speed dips (until it is dip_mps under its target), then a cap rising
    at HOLD_RESUME_JERK (None once it no longer limits) until the car is back within HOLD_RECOVERED_MPH of the target.
    Not active (no hold, pedals, not engaged): None, and the next hold starts dipping."""
    if not active or not dip_mps > 0 or not math.isfinite(below_mps):
      self.hold_climbing, self.hold_ramp = False, 0.0
      return None
    if below_mps >= dip_mps:
      self.hold_climbing = True
    elif below_mps <= HOLD_RECOVERED_MPH * MPH:
      self.hold_climbing = False
    if not self.hold_climbing:
      self.hold_ramp = 0.0
      return 0.0
    self.hold_ramp = min(self.hold_ramp + HOLD_RESUME_JERK * dt, HOLD_RAMP_MAX)
    return self.hold_ramp if self.hold_ramp < HOLD_RAMP_MAX else None

  # ---------- budget ----------
  def budget_left_s(self) -> float:
    return (self.grace_s + TIME_BUDGET_S_PER_H * (self.carry_engaged_s + self.engaged_s) / 3600.0
            - self.carry_spent_s - self.spent_s)

  # ---------- situations ----------
  def situation(self, f: Frame) -> tuple[str, str] | None:
    """(category, context) the car is in now, or None (no experiment applies)."""
    if not f.long_active or f.gas or f.brake or f.blinker:
      return None
    ep = self.episode
    if ep is not None and ep.category == 'stop':
      return (ep.category, ep.context) if f.stop_distance_m is not None and not f.standstill else None
    if (stop := self._stop_entry(f)) is not None:
      return stop
    if f.stop_ahead:
      return None
    if ep is not None and self._continues(ep, f):
      return ep.category, ep.context
    return self._enter(f)

  @staticmethod
  def _stop_decel_needed(f: Frame) -> float | None:
    d = f.stop_distance_m
    if d is None or not math.isfinite(d) or d <= 0.5 or not math.isfinite(f.v_ego):
      return None
    return f.v_ego * f.v_ego / (2.0 * d)

  def _stop_entry(self, f: Frame) -> tuple[str, str] | None:
    need = self._stop_decel_needed(f)
    if need is None or f.v_ego < STOP_MIN_MPS or not STOP_ENTER_DECEL <= need <= STOP_MAX_DECEL:
      return None
    return 'stop', context_of('stop', f.v_ego)

  def _own_target(self, f: Frame) -> float:
    """The speed the car is actually being asked for: the set speed less what an experiment is still taking off it
    (a gap an experiment made itself is ramped away, never treated as a speed-up to experiment on)."""
    return f.v_set + min(self.offset_mps, 0.0)

  @staticmethod
  def _heading_for(f: Frame) -> float:
    """The speed the car is heading for: the set speed, or the speed of a slower car ahead while it is close enough
    to be followed (what a capped acceleration delays reaching, dials.capped_accel_time_s)."""
    if f.lead_v is not None and math.isfinite(f.lead_v) and f.lead_gap_s < FOLLOW_EXIT_GAP_S:
      return min(f.v_set, max(f.lead_v, 0.0))
    return f.v_set

  def _ev_ok(self, f: Frame, margin: float = 0.0) -> bool:
    return (5.0 < f.v_ego < EV_MAX_MPS + margin and f.soc is not None and f.soc >= EV_MIN_SOC and
            abs(f.v_ego - f.v_set) < 3.0 + margin)

  def _continues(self, ep: Episode, f: Frame) -> bool:
    if ep.category == 'launch':
      return f.v_ego < LAUNCH_END_MPS and f.t - ep.start_t < LAUNCH_MAX_S
    if f.standstill:
      return False
    if ep.category == 'accelerate':
      return self._own_target(f) - f.v_ego > 1.0
    if ep.category == 'approach':
      return self._approaching(f, APPROACH_END_CLOSING_MPS)
    if outside_band(ep.category, ep.context, f.v_ego):
      return False   # even inside the minimum length: a short test is dropped, a mislabelled one would mislead
    dwell = f.t - ep.start_t < MIN_EPISODE_S
    if ep.category == 'follow':
      return dwell or f.lead_gap_s < FOLLOW_EXIT_GAP_S
    if ep.category == 'uphill':
      return dwell or (f.grade is not None and f.grade > GRADE_EXIT)
    if ep.category == 'downhill':
      return dwell or (f.grade is not None and f.grade < -GRADE_EXIT)
    if ep.category == 'ev':
      return dwell or self._ev_ok(f, margin=1.0)
    # cruising (Pulse and Glide, cruise speed): until the road tilts into a hill or the speed drops away
    return dwell or (f.v_ego >= CRUISE_MIN_MPS - 2.0 and (f.grade is None or abs(f.grade) < GRADE_ENTER))

  def _pulse_glide_worth_a_turn(self, f: Frame, context: str) -> bool:
    return True

  def _enter(self, f: Frame) -> tuple[str, str] | None:
    if self.was_standstill and not f.standstill and f.v_ego < 3.0:
      return 'launch', 'launch'
    if f.standstill:
      return None
    if f.v_ego > 5.0 and self._approaching(f, APPROACH_MIN_CLOSING_MPS):
      return 'approach', context_of('approach', f.v_ego)
    if f.lead_gap_s < FOLLOW_GAP_S and f.v_ego > 5.0:
      return 'follow', context_of('follow', f.v_ego)
    if f.v_ego > 5.0 and f.a_ego > ACCELERATE_MIN_ACCEL and self._own_target(f) - f.v_ego > ACCELERATE_GAP_MPS:
      return 'accelerate', context_of('accelerate', f.v_set, f.engine_on)
    if f.v_ego >= CRUISE_MIN_MPS and f.grade is not None and f.grade > GRADE_ENTER:
      return 'uphill', band(f.v_ego)
    if f.v_ego >= CRUISE_MIN_MPS and f.grade is not None and f.grade < -GRADE_ENTER:
      return 'downhill', band(f.v_ego)
    # level cruising: the experiments take turns
    options = []
    if f.v_ego >= CRUISE_MIN_MPS and f.v_set >= CRUISE_MIN_MPS:
      # a cold engine keeps running through the glide (warm-up): Pulse and Glide then only adds speed swings
      if (not f.pulse_glide_by_driver and f.v_ego < self.pulse_glide_max_mps and f.engine_warm and
          self._pulse_glide_worth_a_turn(f, band(f.v_ego))):
        options.append(('pulse_glide', band(f.v_ego)))
      options.append(('cruise', band(f.v_ego)))
      options.append(('hold', context_of('hold', f.v_ego)))
    if self._ev_ok(f) and f.engine_warm:
      options.append(('ev', 'ev'))
    if not options:
      return None
    return self._take_turn(options)

  def _take_turn(self, options: list[tuple[str, str]]) -> tuple[str, str]:
    """Which of the level-cruising experiments runs next: each in turn."""
    return options[self.cruise_turn % len(options)]

  def draw(self, category: str, context: str) -> str:
    variants = CATEGORIES[category]
    allowed = [v for v in variants if ((category, v) not in COSTS_TIME or self.budget_left_s() > 0) and
               self.vetoes.get(f'{category}|{context}|{v}', 0) < VETO_LIMIT]
    if len(allowed) == 1:
      return allowed[0]
    winner = self.winners.get(f'{category}|{context}')
    if winner is None or winner not in allowed:
      # still learning: the least-tried variant this drive (ties at random), so every variant gets measured
      fewest = min(self.tried.get(f'{category}|{context}|{v}', 0) for v in allowed)
      return self.rng.choice([v for v in allowed if self.tried.get(f'{category}|{context}|{v}', 0) == fewest])
    if self.rng.random() < EXPLORE:
      return self.rng.choice([v for v in allowed if v != winner])
    return winner

  # ---------- per plan ----------
  def sample(self, f: Frame) -> Plan:
    try:
      return self._sample(f)
    except Exception as e:  # an experiment must never disturb the plan
      self.episode = None
      self.offset_mps = 0.0
      from openpilot.starpilot.diagnostics.features import log_error
      log_error('efficiency_experiment', e, where='sample')
      return Plan()

  def _sample(self, f: Frame) -> Plan:
    dt = 0.0 if self.last_t is None else min(max(f.t - self.last_t, 0.0), 0.5)
    self.last_t = f.t
    self.frame = f
    ep = self.episode
    if f.gas and ep is not None and self._is_slower(ep) and self.vetoed_episode != ep.number and self._veto_counts(ep, f):
      # the driver pressed on during a slower variant: it was not acceptable here
      self.vetoed_episode = ep.number
      key = ep.tag()
      self.vetoes[key] = self.vetoes.get(key, 0) + 1
      self._vetoed(ep)
    if f.long_active:
      self.engaged_s += dt
      self.distance_m += max(f.v_ego, 0.0) * dt
    where = self.situation(f)
    ep = self.episode
    out_of_minutes = (ep is not None and ep.category not in UPFRONT_COST and self._is_slower(ep) and
                      self.budget_left_s() <= 0)   # the budget ran out during a slower episode: it ends here
    if where is None or ep is None or (where[0], where[1]) != (ep.category, ep.context) or out_of_minutes or \
       (ep.category in ('follow', 'pulse_glide', 'cruise', 'hold', 'ev') and self.distance_m - ep.start_m >= EPISODE_M):
      if ep is not None and ep.category in ('pulse_glide', 'cruise', 'hold', 'ev'):
        self.cruise_turn += 1
      self.episode = ep = None
      if where is not None:
        variant = self.draw(*where)
        self.episodes += 1
        self.episode = ep = Episode(where[0], where[1], variant, f.t, self.distance_m, self.episodes)
        self.limiting_t = None
        key = ep.tag()
        self.tried[key] = self.tried.get(key, 0) + 1
        self._started(ep, f)
    self.was_standstill = f.standstill
    return self._plan(f, ep, dt)

  def _vetoed(self, ep: Episode) -> None:
    """Hook: the driver pressed on during this slower episode (its veto is already counted)."""

  def _veto_counts(self, ep: Episode, f: Frame) -> bool:
    """A gas press is held against the setting only if that setting was holding the car back just then: a press while
    the planner brakes on its own (a phantom stop), behind a car, or to pass says nothing about the setting."""
    return self.limiting_t is not None and f.t - self.limiting_t <= VETO_WINDOW_S

  def _note_limiting(self, f: Frame, ceiling: float | None, accel_max: float | None, pulse_glide: bool | None) -> None:
    if self.episode is None or not f.long_active:
      return
    under_set = f.v_ego < f.v_set - LIMIT_SPEED_MARGIN_MPS
    held = ceiling is not None and ceiling < f.v_set - 0.1 and f.v_ego > ceiling - LIMIT_SPEED_MARGIN_MPS
    capped = accel_max is not None and f.a_ego > accel_max - LIMIT_ACCEL_MARGIN and (under_set or accel_max < 0.0)
    if held or capped or (bool(pulse_glide) and under_set):
      self.limiting_t = f.t

  def _closing_s(self, f: Frame) -> float:
    """Seconds until the car would reach where it settles behind a slower car ahead at today's closing speed."""
    if f.lead_v is None or not math.isfinite(f.lead_d_m):
      return math.inf
    closing = f.v_ego - f.lead_v
    if closing <= 0.1:
      return math.inf
    return max(f.lead_d_m - (APPROACH_TARGET_GAP_S * f.lead_v + APPROACH_TARGET_GAP_M), 0.0) / closing

  def _approaching(self, f: Frame, closing_min: float) -> bool:
    return (f.lead_v is not None and f.lead_v > 1.0 and f.lead_d_m < APPROACH_MAX_D_M and
            f.v_ego - f.lead_v > closing_min and f.lead_gap_s >= FOLLOW_GAP_S)

  def _is_slower(self, ep: Episode) -> bool:
    """The episode drives slower than normal (a gas press during it counts as the driver's veto)."""
    return ep.variant in SLOWER_VARIANTS

  def _started(self, ep: Episode, f: Frame) -> None:
    if ep.category == 'stop':
      self.stop_decel = max(STOP_REGEN_DECEL, self._stop_decel_needed(f) or STOP_REGEN_DECEL)
    if ep.category in ('launch', 'accelerate') and ep.variant in ACCEL_VARIANTS:
      # speeding up by dv at a takes dv / (2 a) longer than being at speed: the extra over the normal rate
      dv = max(min(f.v_set, LAUNCH_END_MPS) if ep.category == 'launch' else f.v_set - f.v_ego, 0.0)
      normal = normal_accel(f.v_ego + dv / 2.0)
      self.spent_s += dv / 2.0 * (1.0 / (ACCEL_VARIANTS[ep.variant] * normal) - 1.0 / normal)

  def _plan(self, f: Frame, ep: Episode | None, dt: float) -> Plan:
    target_offset = 0.0
    accel_max = None
    pulse_glide = None
    if ep is not None:
      v = ep.variant
      if v in UNDER_MPH:
        target_offset = -UNDER_MPH[v] * MPH
      elif ep.category == 'downhill' and v == 'carry3':
        target_offset = DOWNHILL_CARRY_MPH * MPH
      elif ep.category in ('launch', 'accelerate') and v in ACCEL_VARIANTS:
        accel_max = ACCEL_VARIANTS[v] * normal_accel(f.v_ego)
      elif (ep.category, v) in (('follow', 'smooth'), ('ev', 'gentle')):
        accel_max = FOLLOW_SMOOTH_ACCEL if ep.category == 'follow' else EV_GENTLE_ACCEL
        if f.long_active:   # 2026-12-02: a softer acceleration is time too (it was charged none)
          from openpilot.starpilot.efficiency.dials import capped_accel_time_s
          self.spent_s += capped_accel_time_s(accel_max, normal_accel(f.v_ego), f.v_ego, self._heading_for(f), dt)
      elif ep.category == 'approach' and v == 'lift' and self._closing_s(f) < APPROACH_LIFT_S:
        accel_max = coast_accel(f.v_ego, f.grade)
        self.spent_s += dt * self._lift_cost(f)
      elif ep.category == 'hold' and v == 'flat':
        # the pedal stays where it is: speed may sag, braking and slowing stay the planner's
        accel_max = self._hold_throttle(f.v_set - f.v_ego, HOLD_BAND_MPH * MPH, dt,
                                        f.long_active and not f.gas and not f.brake)
      if ep.category == 'pulse_glide' and not f.pulse_glide_by_driver:
        pulse_glide = v == 'pg'
    if ep is None or ep.category != 'hold' or ep.variant != 'flat':
      self._hold_throttle(0.0, 0.0, dt, False)
    step = RAMP_MPS2 * dt
    self.offset_mps = min(max(target_offset, self.offset_mps - step), self.offset_mps + step)
    if f.gas or f.brake or not f.long_active:
      self.offset_mps = 0.0
    if self.offset_mps < 0 and f.v_set > 0:
      # time cost of driving under the set speed: distance at the lower speed takes v_set / v longer
      lower = max(f.v_set + self.offset_mps, 1.0)
      self.spent_s += dt * (f.v_set / lower - 1.0)
    if pulse_glide:
      self.spent_s += dt * 0.04  # Pulse and Glide averages about half its band under the set speed
    if ep is not None and ep.category == 'hold' and ep.variant == 'flat' and f.v_set > 1.0:
      self.spent_s += dt * (f.v_set / max(f.v_set - HOLD_BAND_MPH * MPH / 2.0, 1.0) - 1.0)  # about half the band under
    ceiling = f.v_set + self.offset_mps if self.offset_mps < 0 else None
    if ep is not None and ep.category == 'stop' and ep.variant == 'regen' and f.stop_distance_m is not None:
      # one steady slowdown to the stop: the speed from which stop_decel stops the car in the distance left
      stop_ceiling = math.sqrt(2.0 * self.stop_decel * max(f.stop_distance_m, 0.0))
      ceiling = stop_ceiling if ceiling is None else min(ceiling, stop_ceiling)
      if stop_ceiling < f.v_ego:
        self.spent_s += dt * min(1.0, f.v_ego / max(stop_ceiling, 1.0) - 1.0)   # slowing earlier than the planner would
        self.limiting_t = f.t
    bonus = self.offset_mps if self.offset_mps > 0 else 0.0
    self._note_limiting(f, ceiling, accel_max, pulse_glide)
    return Plan(ceiling, bonus, accel_max, pulse_glide, ep.tag() if ep is not None else None)

  @staticmethod
  def _lift_cost(f: Frame) -> float:
    """Extra seconds per second of coasting early behind a slower car: about half the closing speed is given up."""
    return 0.5 * max(f.v_ego - (f.lead_v or f.v_ego), 0.0) / max(f.v_ego, 1.0)

  def status(self) -> dict:
    ep = self.episode
    return {'tag': ep.tag() if ep is not None else None, 'episode': ep.number if ep is not None else 0,
            'spent_s': round(self.spent_s, 1), 'budget_left_s': round(self.budget_left_s(), 1),
            'engaged_min': round(self.engaged_s / 60.0, 1),
            'total_engaged_s': round(self.carry_engaged_s + self.engaged_s, 1),
            'total_spent_s': round(self.carry_spent_s + self.spent_s, 1)}


# situations whose speed is picked from the car's measured MPG by speed: category -> (grade table, dial, dial sign for
# "mph under the set speed")
SPEED_PICKS = {'cruise': ('flat', 'u', +1), 'uphill': ('uphill', 's', +1), 'downhill': ('downhill', 'c', -1)}


@dataclass
class DialExperimenter(Experimenter):
  """The same situations and safety rules, but each draws a dial setting (dials.py): the learned center, or one dial
  moved a step from it. The time budget, the driver's vetoes and the pedals work as for the fixed variants."""
  state: dict = field(default_factory=dict)   # 'category|context' -> dials.Situation
  # Pulse and Glide is tried at every speed (band 0 = off is where it starts): the dials find where it pays
  pulse_glide_max_mps: float = math.inf
  # The car's measured MPG by speed per grade and condition (speed_curve.condition_tables, from experiments.json). With
  # it (even empty) level cruising, uphills and downhills pick their speed from the measurement instead of probing a
  # dial: None keeps the plain dials.
  speeds: dict | None = None
  cruise_over_mph: float = 0.0   # how far over the set speed a measured-better speed may be driven (the driver's choice)
  ep_set_mps: float = 0.0        # the set speed when the episode began
  # The judge's test plan (experiments.json 'testing', experiment_learn.testing_plan): per 'category|context' how often
  # a probe is driven instead of the center, whether the test is parked (it cannot finish this season: the center
  # only) and how much of the level-cruising turns it gets. Without an entry: half probes, an equal turn.
  testing: dict = field(default_factory=dict)
  turns: dict[str, int] = field(default_factory=dict)   # 'category|context' -> episodes started this drive
  gap_ref: float | None = None   # the gap (s) the planner had settled at behind the car ahead
  gap_closing: bool = False      # the gap float was used up: closing back to the settled gap
  gap_over: float = 0.0          # the furthest the float let the gap open while following (its time, charged once)

  def _testing(self, category: str, context: str) -> dict:
    entry = self.testing.get(f'{category}|{context}') if isinstance(self.testing, dict) else None
    return entry if isinstance(entry, dict) else {}

  def _take_turn(self, options: list[tuple[str, str]]) -> tuple[str, str]:
    """The level-cruising experiments take turns in proportion to their weight (where the fuel is and a verdict is
    still open); parked ones only when nothing else applies."""
    def weight(option) -> float:
      w = self._testing(*option).get('weight', 1.0)
      return float(w) if isinstance(w, (int, float)) and not isinstance(w, bool) and math.isfinite(w) and w > 0 else 0.0
    live = [o for o in options if weight(o) > 0]
    if not self.testing or not live:
      return options[self.cruise_turn % len(options)]   # no plan yet (or all parked): each in turn
    # the option furthest behind its share of the turns so far (ties: the order they are listed in)
    return max(live, key=lambda o: weight(o) / (1.0 + self.turns.get(f'{o[0]}|{o[1]}', 0)))

  def _follow_float(self, f: Frame, g: float, dt: float, following: bool) -> float | None:
    """The gap float's throttle cap: 0.0 (hold the speed, do not speed up after the car ahead) while the gap is less
    than g seconds over the gap the planner had settled at, None otherwise. The settled gap is learned only while
    nothing holds the car back (speeds matched and steady), so the float cannot walk it outward. Braking is the
    planner's, always."""
    gap = f.lead_gap_s
    if not following or not f.long_active or f.gas or f.brake or f.lead_v is None or not math.isfinite(gap):
      self.gap_ref, self.gap_closing, self.gap_over = None, False, 0.0
      return None
    floating = g > 0 and self.gap_ref is not None and not self.gap_closing
    if not floating:
      if abs(f.v_ego - f.lead_v) < FOLLOW_SETTLED_MPS and abs(f.a_ego) < FOLLOW_SETTLED_ACCEL and gap <= FOLLOW_SETTLED_MAX_GAP_S:
        self.gap_ref = gap if self.gap_ref is None else self.gap_ref + (gap - self.gap_ref) * min(dt / FOLLOW_SETTLE_TAU_S, 1.0)
      if self.gap_ref is None or g <= 0:
        self.gap_closing = False
        return None
    over = gap - self.gap_ref
    if over >= g:
      self.gap_closing = True
    elif over <= FOLLOW_FLOAT_CLOSED_S:
      self.gap_closing = False
    if f.lead_v - f.v_ego > FOLLOW_FLOAT_LEAVING_MPS:
      # The car ahead is pulling away: close up, and keep closing until the gap is back. Until 2026-12-02 this was
      # asked anew every frame: a lead pulling away at about the limit switched the hold on and off each second, and
      # the car went gas, nothing, gas (bookmarked 17:37:51 at 69 mph: "it keeps gassing and stopping").
      self.gap_closing = True
    if self.gap_closing or f.v_ego < FOLLOW_FLOAT_MIN_MPS:
      return None
    if over > self.gap_over:
      self.spent_s += over - self.gap_over   # a gap one second longer is one second later, once
      self.gap_over = over
    return 0.0

  def situation_state(self, category: str, context: str):
    from openpilot.starpilot.efficiency.dials import new_situation
    return self.state.get(f'{category}|{context}') or new_situation(category)

  def _pulse_glide_worth_a_turn(self, f: Frame, context: str) -> bool:
    """On the highway Pulse and Glide takes a turn only where a band can be driven whose glide outlasts the engine
    (coast.MIN_GLIDE_S) from this set speed: the learned band, or the next one to try. Elsewhere on the highway its
    turns go to the other experiments."""
    from openpilot.starpilot.efficiency.dials import (PULSE_GLIDE_ON_MPH, PULSE_GLIDE_REFERENCE_MPH, Situation, decode,
                                                      pulse_glide_pays)
    if context not in PULSE_GLIDE_REFERENCE_MPH:
      return True
    sit = self.situation_state('pulse_glide', context)
    tries = [sit.center] + [decode('pulse_glide', v) for v, _, _ in Situation(sit.center, sit.step).probes('pulse_glide', context)]
    return any(v is not None and v['b'] >= PULSE_GLIDE_ON_MPH and pulse_glide_pays(context, f.v_set, v) for v in tries)

  def draw(self, category: str, context: str) -> str:
    from openpilot.starpilot.efficiency.dials import (EXPLOIT, Situation, blocked_by_veto, costs_time, decode, encode,
                                                      pulse_glide_pays, slower_than, start_values, step_back,
                                                      vetoed_values)
    key = f'{category}|{context}'
    if category in SPEED_PICKS and self.speeds is not None and self.frame is not None:
      return self._draw_speed(category, context)
    sit = self.situation_state(category, context)
    budget_ok = self.budget_left_s() > 0
    vetoed = vetoed_values(category, context, self.vetoes, VETO_LIMIT)
    values = step_back(category, sit.center, sit.step, vetoed)   # never a setting a veto covers, judged yet or not
    if not budget_ok and costs_time(category, values):
      values = start_values(category)   # out of minutes: normal driving
    # on the highway a Pulse and Glide band whose glide from this set speed ends before the engine has stopped is
    # not driven
    pays = ((lambda v: pulse_glide_pays(context, self.frame.v_set, v)) if category == 'pulse_glide' and self.frame is not None
            else (lambda v: True))
    if not pays(values):
      values = start_values(category)
    center = encode(category, values)
    probes = [v for v, _, _ in Situation(values, sit.step).probes(category, context)
              if not blocked_by_veto(category, decode(category, v), vetoed) and pays(decode(category, v)) and
              (budget_ok or not slower_than(category, decode(category, v), values))]
    plan = self._testing(category, context)
    share = plan.get('probe_share')
    share = 1.0 - EXPLOIT if not isinstance(share, (int, float)) or isinstance(share, bool) else min(max(float(share), 0.0), 0.9)
    if plan.get('parked'):
      share = 0.0   # this test cannot finish this season: its time goes to the ones that can
    if probes and self.rng.random() >= 1.0 - share:
      fewest = min(self.tried.get(f'{key}|{v}', 0) for v in probes)
      return self.rng.choice([v for v in probes if self.tried.get(f'{key}|{v}', 0) == fewest])
    return center

  def _draw_speed(self, category: str, context: str) -> str:
    """Drive the speed this car measures best inside the driver's window around the set speed, in this grade and
    condition, or, half the time, a speed in the window that this condition has not driven enough to judge: it learns
    the car instead of assuming slower is cheaper. Slower still needs minutes in the budget and no gas-press veto;
    faster on the level needs cruise_over_mph and no set-speed-turned-down veto."""
    from openpilot.starpilot.efficiency.dials import (EXPLOIT, blocked_as_too_fast, blocked_by_veto, encode,
                                                      too_fast_values, vetoed_values)
    from openpilot.starpilot.efficiency.speed_curve import OVER_MAX_MPH, UNDER_MAX_MPH, choose, thin
    grade, dial, sign = SPEED_PICKS[category]
    under, over = {'cruise': (UNDER_MAX_MPH, min(max(self.cruise_over_mph, 0.0), OVER_MAX_MPH)), 'uphill': (UNDER_MAX_MPH, 0),
                   'downhill': (0, DOWNHILL_CARRY_MPH)}[category]
    levels = self.speeds.get(grade) if isinstance(self.speeds, dict) else None
    levels = levels if isinstance(levels, list) else []
    budget_ok = self.budget_left_s() > 0
    too_slow = vetoed_values(category, context, self.vetoes, VETO_LIMIT)
    too_fast = too_fast_values(category, context, self.vetoes, VETO_LIMIT)

    def variant(u: float) -> str:
      return encode(category, {dial: sign * u})   # u: mph under the set speed (negative: over)

    def allowed(u: float) -> bool:
      if u > 0:
        return budget_ok and not blocked_by_veto(category, {dial: sign * u}, too_slow)
      return u == 0 or not blocked_as_too_fast(category, {dial: sign * u}, too_fast)

    set_mph = self.frame.v_set / MPH
    learn = [u for u in thin(levels, set_mph, over, under) if allowed(u)]
    if learn and self.rng.random() >= EXPLOIT:
      key = f'{category}|{context}'
      fewest = min(self.tried.get(f'{key}|{variant(u)}', 0) for u in learn)
      return variant(next(u for u in learn if self.tried.get(f'{key}|{variant(u)}', 0) == fewest))
    return variant(choose(levels, set_mph, over, allowed, under))

  def _is_slower(self, ep: Episode) -> bool:
    from openpilot.starpilot.efficiency.dials import costs_time, decode
    values = decode(ep.category, ep.variant)
    return values is not None and costs_time(ep.category, values)

  def _vetoed(self, ep: Episode) -> None:
    """One gas press during a slower dial setting means it was too slow there (the driver, 2026-11-17): never offer
    it again, and if it was the center, step every slower dial one notch faster for the rest of the drive (the
    end-of-drive judge does the same from the saved center, so the next drive starts there too)."""
    from openpilot.starpilot.efficiency.dials import Situation, decode, step_back, vetoed_values
    self.vetoes[ep.tag()] = max(self.vetoes.get(ep.tag(), 0), VETO_LIMIT)
    key = f'{ep.category}|{ep.context}'
    sit = self.situation_state(ep.category, ep.context)
    if decode(ep.category, ep.variant) is None:
      return
    # the veto is a bound: the center moves toward normal until it is faster than what was just refused
    center = step_back(ep.category, sit.center, sit.step, vetoed_values(ep.category, ep.context, self.vetoes, VETO_LIMIT))
    if center != sit.center:
      self.state[key] = Situation(center, dict(sit.step), sit.cost_min_per_100mi, sit.moves, dict(sit.last))

  def _started(self, ep: Episode, f: Frame) -> None:
    from openpilot.starpilot.efficiency.dials import decode, episode_time_s
    values = decode(ep.category, ep.variant)
    self.ep_set_mps = f.v_set
    key = f'{ep.category}|{ep.context}'
    self.turns[key] = self.turns.get(key, 0) + 1
    if values is None:
      return
    if ep.category == 'stop':
      self.stop_decel = max(values['r'], self._stop_decel_needed(f) or 0.0)   # the gentlest steady slowdown that makes it
    target = min(f.v_set, LAUNCH_END_MPS) if ep.category == 'launch' else f.v_set
    self.spent_s += episode_time_s(ep.category, values, v_ego=f.v_ego, v_target=target, normal_at=normal_accel)

  def _plan(self, f: Frame, ep: Episode | None, dt: float) -> Plan:
    from openpilot.starpilot.efficiency.dials import Effect, capped_accel_time_s, decode, effect, ongoing_time_s
    values = decode(ep.category, ep.variant) if ep is not None else None
    if values is not None and ep.category == 'cruise' and values['u'] < 0 and f.v_set < self.ep_set_mps - 0.5 * MPH:
      # the driver turned the set speed down while it ran over it: too fast here, never offered again (a bound, as
      # the gas press is for slower), and the episode is over
      self.vetoes[ep.tag()] = max(self.vetoes.get(ep.tag(), 0), VETO_LIMIT)
      self.episode = ep = values = None
    own_target = f.v_set + min(self.offset_mps, 0.0)
    eff = Effect()
    hold_cap = None
    if values is not None and ep.category == 'hold':
      hold_cap = self._hold_throttle(own_target - f.v_ego, values['d'] * MPH, dt,
                                     f.long_active and not f.gas and not f.brake)
    else:
      self._hold_throttle(0.0, 0.0, dt, False)
    following = values is not None and ep.category == 'follow'
    float_cap = self._follow_float(f, values['g'] if following else 0.0, dt, following)
    if values is not None:
      eff = effect(ep.category, values, v_ego=f.v_ego, v_target=f.v_set, normal=normal_accel(f.v_ego),
                   below_target_mps=own_target - f.v_ego, climbing=self.hold_climbing,
                   closing_s=self._closing_s(f), coast=coast_accel(f.v_ego, f.grade))
      if ep.category == 'approach' and eff.accel_max is not None and f.long_active:
        self.spent_s += dt * self._lift_cost(f)
      # 2026-12-02: a softer acceleration behind a car (follow a) or to stay electric (ev a), and a gentler climb back
      # to the target with no dip allowed (hold k with d 0), were charged no time. Not while the gap float holds the
      # speed (its gap growth is charged by _follow_float) and not for a hold with a dip (ongoing_time_s charges that).
      softer = ep.category in ('follow', 'ev') or (ep.category == 'hold' and values['d'] <= 0)
      if softer and eff.accel_max is not None and float_cap is None and f.long_active:
        self.spent_s += capped_accel_time_s(eff.accel_max, normal_accel(f.v_ego), f.v_ego,
                                            min(self._heading_for(f), own_target), dt)
    step = RAMP_MPS2 * dt
    self.offset_mps = min(max(eff.target_offset_mps, self.offset_mps - step), self.offset_mps + step)
    if f.gas or f.brake or not f.long_active:
      self.offset_mps = 0.0
    if values is not None and f.long_active:
      if ep.category == 'pulse_glide' and eff.pulse_glide is not None:
        # a glide that counts its band from where the engine stopped (every highway glide, and a lifting glide at
        # any speed) runs further under the set speed than half the band: the time is charged by the speed driven
        self.spent_s += dt * max(f.v_set / max(f.v_ego, 1.0) - 1.0, 0.0) if f.v_set > 1.0 else 0.0
      else:
        self.spent_s += ongoing_time_s(ep.category, values, f.v_set, dt)
    ceiling = f.v_set + self.offset_mps if self.offset_mps < 0 else None
    if eff.stop_rate is not None and f.stop_distance_m is not None:
      stop_ceiling = math.sqrt(2.0 * self.stop_decel * max(f.stop_distance_m, 0.0))
      ceiling = stop_ceiling if ceiling is None else min(ceiling, stop_ceiling)
      if stop_ceiling < f.v_ego:
        self.spent_s += dt * min(1.0, f.v_ego / max(stop_ceiling, 1.0) - 1.0)   # slowing earlier than the planner would
        self.limiting_t = f.t
    bonus = self.offset_mps if self.offset_mps > 0 else 0.0
    pulse_glide = tuning = None
    if ep is not None and ep.category == 'pulse_glide' and not f.pulse_glide_by_driver and values is not None:
      pulse_glide = eff.pulse_glide is not None
      # every glide is part of its speed group's lift test (lift_test.py): the host draws each one lift or no lift
      tuning = (*eff.pulse_glide, ep.context) if eff.pulse_glide is not None else None
    accel_max = eff.accel_max
    for cap in (hold_cap, float_cap):
      if cap is not None:
        accel_max = cap if accel_max is None else min(accel_max, cap)
    self._note_limiting(f, ceiling, accel_max, pulse_glide)
    return Plan(ceiling, bonus, accel_max, pulse_glide, ep.tag() if ep is not None else None, tuning)
