"""1337: roll up behind a queue car that moved forward while we are held at a stop (2026-11-30).

At a red light the stop is held by the driving model, the committed light stop or Force Stop ("Enhanced Stop"), not
by the follow planner, so when the car ahead rolls forward and stops again we stayed put and the gap grew. The
driver: "people move forward and we don't, leaving massive gaps". Bookmarked 2026-11-30 12:39:57 (drive 00000103
seg 7): stopped 8.6 m behind the lead, the lead moved up 9.8 m at up to 3.4 m/s and stopped, we sat 18.4 m back.

While a stop is held and a radar car that the camera agrees on is ahead, this lets the car roll up to the standing
gap behind the place where that car last STOOD, and to go with it for a few meters while it creeps forward slowly
(FOLLOW_MAX_M at up to FOLLOW_MAX_LEAD_MPS, see below). A lead that drives off does not pull us along: from behind
a car waiting at the line we do not follow it away (that is the departure release's decision,
conditional_mode/stop_release.py), and we never pass the lead or release the light.

Limits: a lead that comes to rest more than HOP_MAX_M past its last resting place is not followed for the rest of
this stop (from a standing start that far usually means into the intersection); stop signs and manual Force Stops
are left alone (their stop point is a line); the driver's pedals end it at once.

The radar's sideways position is not used as a gate beyond a loose bound: in the recording it read 0.9 to 1.8 m and
jumped to -1.0 m for a car straight ahead. The camera match (modelProb) is what says the car is in our path.
"""
import math
from dataclasses import dataclass

START_OVER_M = 1.0         # start once the resting lead is this much past the standing gap (3 ft)
DONE_OVER_M = 0.3          # arrived: the hold takes over again
REST_MPS = 0.3             # the lead stands
MAX_LEAD_M = 25.0          # a car resting further ahead than this is not the queue in front of us
HOP_MAX_M = 12.0           # one move of the lead, rest to rest, that we still follow (40 ft)
MAX_LATERAL_M = 2.5        # loose sanity bound only, see above
MIN_PROB = 0.95            # the camera's lead matches this radar track
MAX_SPEED_MPS = 2.0        # 4.5 mph
MAX_EGO_MPS = 3.0
STANDING_NOISE_MPS = 0.2   # a speed reading this far under zero is the car standing still
GAIN = 0.4                 # target speed per meter still to go
ACCEL_MAX = 0.5
DECEL_MAX = -1.0
DWELL_NS = 500_000_000     # the opening must last this long before we move
# Following a lead that creeps forward without standing again (2026-12-02). Bookmarked 17:14:53 and 17:20:06: the car
# ahead eased forward for five seconds or more, never quite standing, and we sat where we were until the driver
# pressed the gas ("didn't move forward", "again didn't pull up"). A lead moving no faster than FOLLOW_MAX_LEAD_MPS is
# the queue creeping, and we go with it at the standing gap plus FOLLOW_HEADWAY_S of its speed. But only FOLLOW_MAX_M
# from where we stood when it last stood: if it is the first car at a red light and rolls on over the line, that
# leaves us short of the line (we stood a standing gap plus its own length behind the line), and we wait there.
# A lead that pulls away faster than that is driving off: following it is the departure release's decision.
FOLLOW_MAX_LEAD_MPS = 3.0  # 6.7 mph
FOLLOW_HEADWAY_S = 1.0
FOLLOW_MAX_M = 5.0
# A lead that has shown it is part of a queue is followed further (2026-12-03). Bookmarked 17:22:22 and 17:25:08 (drive
# 00000112 seg 22 and 25): stopped behind the car ahead, it crept off at 3-6 mph and on for 14 and 22 m; we went our
# 5 m with it, stopped, and sat 14-15 m back until the driver pressed the gas ("didn't move for the car that crept
# up"). Both times the lead had already slowed down again in the middle of a creep, which the first car at a red line
# rolling on over it does not do: it slows and creeps because there is a car in front of it. Once the lead has slowed
# by SLOWING_MPS from a creep of at least CREEP_MPS, it is a queue car for the rest of this stop: followed up to
# QUEUE_FOLLOW_MAX_M from where it last stood, and rolled up behind a rest up to QUEUE_HOP_MAX_M away.
CREEP_MPS = 0.8            # 1.8 mph: a real creep, not a lead settling
SLOWING_MPS = 0.4          # 0.9 mph slower than the fastest of its creep
QUEUE_FOLLOW_MAX_M = 25.0
QUEUE_HOP_MAX_M = 25.0
MAX_GAP_NS = 150_000_000   # samples further apart than this start over
# Full-time Experimental (2026-12-17 merge, CEM retired upstream): the stop is now the driving model's own shouldStop,
# not CEM's committed light hold, and the model lets go of it the moment the car moves. A roll-up that ended with the
# hold went a few inches, the model's braking toward its own (farther back) stop point took over, the car stood, the
# model held again, and again: "goes for like a few inches then brakes, then moves up a few inches then brakes"
# (driver, 2026-12-18). The hold now only STARTS a roll-up; one under way runs to the standing gap through the model's
# flicker, handing back to the planner only when the lead drives off (faster than a creep) or the planner itself
# wants to go faster.
# Finishing the approach in one go (2026-12-21). The driving model stops 6-8 m behind a standing car, so at nearly every
# light we came to a full stop, waited out DWELL_NS and lurched forward 2-4 m: "it still stops then moves up a tiny bit,
# stops ... instead of just moving up" (drive 00000154 seg 7, 8, 10, 11, 42). Behind a car that already stands the
# roll-up now takes over while we still roll at ROLL_IN_MPS or less: it lets the car coast on at the speed it has down to
# the standing gap (faster only when that would take too long, ROLL_IN_GAIN). Only from the model's gentle braking (ROLL_IN_MAX_BRAKE: harder has a reason), and
# never above the follow planner's own acceleration.
ROLL_IN_MPS = 1.8          # 4 mph
ROLL_IN_MIN_MPS = 0.3      # slower than this it stops first; the start from standing follows
ROLL_IN_MAX_BRAKE = -1.2
ROLL_IN_JERK = 1.5         # m/s3: letting go of the brake
# Far back it may speed up again: bookmarked 2026-12-22 17:01:22 (drive 00000159 seg 8), the model crawled to a stop at
# 1 mph 15 m behind the car ahead. Coasting on at that speed would take half a minute.
ROLL_IN_GAIN = 0.25        # the speed it may take per meter to go as it takes over (4 m: 2 mph, 8 m and more: 4.5 mph)
# From standing the command went from the full brake hold to ACCEL_MAX in one step and the car surged at 1.0-1.4 m/s2.
START_ACCEL = 0.15
START_JERK = 0.6


@dataclass(frozen=True)
class Frame:
  now_ns: int
  hold: bool                 # the planner is holding a stop that is not Force Stop or a stop sign
  v_ego: float
  standstill: bool
  drive_gear: bool
  pedal: bool                # gas or brake pressed
  engaged: bool              # enabled and long active, CAN healthy
  lead_present: bool
  lead_radar: bool
  lead_prob: float
  lead_m: float
  lead_mps: float
  lead_lateral_m: float
  stand_gap_m: float
  line_hold: bool = False    # a stop sign or a manual Force Stop holds at a line: never rolled past
  plan_accel: float = 0.0    # what the planner asks for now
  mpc_accel: float | None = None   # the follow planner's own acceleration; None: no rolling in
  roll_in: bool = False      # nothing but the model's stop is slowing us (no Force Stop, no collision warning)


class QueueCreep:
  def __init__(self):
    self.reset()

  def reset(self):
    self.active = False
    self.since_ns = self.last_ns = 0
    self.rest_m = None         # meters from us to where the lead last stood
    self.advanced_m = 0.0      # how far we have rolled since it last stood
    self.refused = False       # the lead jumped too far: not followed until this stop ends
    self.lead_peak = 0.0       # the lead's fastest since it last stood
    self.queue = False         # the lead slowed down again in a creep: a queue car, for the rest of this stop
    self.accel = 0.0           # the last roll-up command: the next one rises from it by the jerk limit
    self.coast_mps = None      # rolling in: the speed not to be exceeded, set as we took over
    self.reason = 'idle'

  def _stop(self, reason, *, forget=False):
    self.active = False
    self.since_ns = 0
    self.coast_mps = None
    if forget:
      self.rest_m, self.refused, self.advanced_m = None, False, 0.0
      self.lead_peak, self.queue = 0.0, False
    self.reason = reason
    return None

  def update(self, f: Frame) -> float | None:
    """The acceleration to roll up with, or None: the hold stays as it is."""
    values = (f.v_ego, f.lead_prob, f.lead_m, f.lead_mps, f.lead_lateral_m, f.stand_gap_m, f.plan_accel,
              0.0 if f.mpc_accel is None else f.mpc_accel)
    if type(f.now_ns) is not int or not all(type(v) in (int, float) and math.isfinite(v) for v in values):
      return self._stop('bad input', forget=True)
    dt_ns = f.now_ns - self.last_ns
    self.last_ns = f.now_ns
    if not 0 < dt_ns <= MAX_GAP_NS:
      self._stop('stale', forget=True)
      dt_ns = 0
    if f.line_hold:
      return self._stop('line hold', forget=True)
    rolling_in = (f.roll_in and f.mpc_accel is not None and ROLL_IN_MIN_MPS <= f.v_ego <= ROLL_IN_MPS and
                  ROLL_IN_MAX_BRAKE <= f.plan_accel < 0.0 and abs(f.lead_mps) < REST_MPS)
    if not f.hold and not self.active and not rolling_in:
      return self._stop('no hold', forget=True)
    if not f.engaged or f.pedal or not f.drive_gear:
      return self._stop('driver or not engaged', forget=True)
    # Standing still the speed reads a hair either side of zero. A reading just under it used to count as "moving"
    # and forget where the lead stood, twice a second, for as long as the car stood (2026-12-02 17:03, 2.2 m behind
    # a stopped car: the log flipped between "moving" and "at the standing gap" the whole stop).
    if not -STANDING_NOISE_MPS <= f.v_ego <= MAX_EGO_MPS:
      return self._stop('moving', forget=True)
    if not (f.lead_present and f.lead_radar and f.lead_prob >= MIN_PROB) or abs(f.lead_lateral_m) > MAX_LATERAL_M:
      return self._stop('no confirmed radar lead', forget=True)
    if f.lead_mps < -REST_MPS:
      return self._stop('lead backing up')
    if self.rest_m is not None:
      step = max(f.v_ego, 0.0) * dt_ns * 1e-9
      self.rest_m -= step          # we moved toward it
      self.advanced_m += step
    resting = abs(f.lead_mps) < REST_MPS
    if resting:
      self.lead_peak = 0.0
    else:
      self.lead_peak = max(self.lead_peak, f.lead_mps)
      if self.lead_peak >= CREEP_MPS and self.lead_peak - f.lead_mps >= SLOWING_MPS:
        self.queue = True
    hop_max = QUEUE_HOP_MAX_M if self.queue else HOP_MAX_M
    lead_max = max(MAX_LEAD_M, QUEUE_HOP_MAX_M + f.stand_gap_m) if self.queue else MAX_LEAD_M
    if resting:                                      # the lead stands: this is where it rests now
      if f.lead_m > lead_max or (self.rest_m is not None and f.lead_m - self.rest_m > hop_max):
        self.refused = True
      elif not self.refused:
        self.rest_m, self.advanced_m = f.lead_m, 0.0
    if not f.hold and not resting and f.lead_mps > FOLLOW_MAX_LEAD_MPS:
      return self._stop('lead drove off', forget=True)   # no stop held and the lead is leaving: the planner follows it
    if self.refused:
      return self._stop('lead moved too far to follow')
    if self.rest_m is None:
      return self._stop('lead has not stood yet')
    over = min(self.rest_m, f.lead_m) - f.stand_gap_m          # up to where it last stood
    pace = 0.0
    if not resting and f.lead_mps <= FOLLOW_MAX_LEAD_MPS and f.lead_m <= lead_max:
      # it creeps on: go with it, a little further back than behind a standing car, and only so far (further
      # behind a car that has shown it is in a queue)
      room = f.lead_m - f.stand_gap_m - FOLLOW_HEADWAY_S * f.lead_mps
      limit = QUEUE_FOLLOW_MAX_M if self.queue else FOLLOW_MAX_M
      over = max(over, min(room, limit - self.advanced_m))
      if self.active and f.lead_m - f.stand_gap_m > DONE_OVER_M and limit - self.advanced_m > DONE_OVER_M:
        # it pulls away from us: no braking now to start again in a second (still ending at the limit)
        pace = min(f.lead_mps, max(f.v_ego, 0.0), GAIN * (limit - self.advanced_m))
    if not self.active:
      if not (f.standstill or rolling_in) or over < START_OVER_M:
        return self._stop('at the standing gap' if f.standstill else 'moving')
      if self.since_ns == 0:
        self.since_ns = f.now_ns
      if f.now_ns - self.since_ns < DWELL_NS:
        self.reason = 'confirming'
        return None
      self.active = True
      self.coast_mps = None if f.standstill else max(f.v_ego, min(MAX_SPEED_MPS, ROLL_IN_GAIN * over))
      self.accel = START_ACCEL if f.standstill else f.plan_accel
    if over <= DONE_OVER_M and pace <= 0.0:
      return self._stop('arrived')
    if f.standstill or not resting:
      self.coast_mps = None
    if self.coast_mps is not None:
      self.reason = 'rolling in'
    else:
      self.reason = 'rolling up' if resting else 'following the queue' if self.queue else 'following the creeping lead'
    target = min(MAX_SPEED_MPS, max(GAIN * over, pace))
    jerk = START_JERK
    if self.coast_mps is not None:
      target, jerk = min(target, self.coast_mps), ROLL_IN_JERK if self.accel < 0.0 else START_JERK
    accel = max(DECEL_MAX, min(ACCEL_MAX, target - f.v_ego, self.accel + jerk * dt_ns * 1e-9))
    if self.coast_mps is not None and f.mpc_accel is not None:
      accel = min(accel, f.mpc_accel)
    self.accel = accel
    return accel


def frame_from(sm, cp, planner, detector, *, now_ns: int, stand_gap: float, force_stop=None) -> Frame | None:
  """The live inputs; None when anything needed is missing."""
  try:
    from opendbc.car import structs
    car, control, state, lead = sm['carState'], sm['carControl'], sm['selfdriveState'], sm['radarState'].leadOne
    # a stop sign or a manual Force Stop holds at a line, not behind a car: never rolled past
    line_hold = any(getattr(owner, 'standstill_reason', None) in ('sign', 'manual') or getattr(owner, 'sign_confirmed', False)
                    for owner in (detector, force_stop) if owner is not None)
    mpc_accel = getattr(planner, 'output_a_target_mpc', None)
    return Frame(
      plan_accel=float(planner.output_a_target), mpc_accel=None if mpc_accel is None else float(mpc_accel),
      roll_in=bool(not line_hold and not getattr(planner, 'fcw', True) and not planner.force_stop_plan.forcing and
                   not planner.force_stop_plan.should_stop),
      now_ns=now_ns, hold=bool(planner.output_should_stop is True and not line_hold), line_hold=bool(line_hold),
      v_ego=float(car.vEgo), standstill=bool(car.standstill),
      drive_gear=car.gearShifter == structs.CarState.GearShifter.drive,
      pedal=bool(car.gasPressed or car.brakePressed),
      engaged=bool(state.enabled and control.enabled and control.longActive and car.canValid and not car.canTimeout and
                   not car.doorOpen and not car.seatbeltUnlatched and not car.accFaulted),
      lead_present=bool(lead.present), lead_radar=bool(lead.radar and lead.radarTrackId >= 0), lead_prob=float(lead.modelProb),
      lead_m=float(lead.dRel), lead_mps=float(lead.vLead), lead_lateral_m=float(lead.yRel), stand_gap_m=float(stand_gap))
  except (AttributeError, KeyError, IndexError, TypeError, ValueError):
    return None


def apply(owner: QueueCreep, sm, cp, planner, detector, *, now_ns: int, stand_gap: float, force_stop=None) -> bool:
  """After the stop hold: let the car roll up behind a queue car. True while it does."""
  frame = frame_from(sm, cp, planner, detector, now_ns=now_ns, stand_gap=stand_gap, force_stop=force_stop)
  if frame is None:
    owner.reset()
    return False
  accel = owner.update(frame)
  if accel is None:
    return False
  if not frame.hold and planner.output_a_target >= accel:
    return False   # the model let go of its stop and goes at least as fast: it drives, the roll-up stays ready
  planner.output_should_stop = False
  planner.output_a_target = float(accel)
  return True
