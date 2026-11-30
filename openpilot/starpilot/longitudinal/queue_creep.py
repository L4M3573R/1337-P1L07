"""1337: roll up behind a queue car that moved forward while we are held at a stop (2026-11-30).

At a red light the stop is held by the driving model or the committed light stop, not by the follow planner, so when
the car ahead rolls forward and stops again we stayed put and the gap grew (29 ft standing gap in drive 000000fc).
The driver: "people move forward and we don't, leaving massive gaps".

While a stop is held and a radar car that the camera agrees on stands or rolls slowly straight ahead, this lets the
car roll up to the standing gap behind it and stop again. It never passes the lead, so it cannot enter an
intersection the lead has not entered; it does not release the stop (the light stays the light's business, and a
lead that pulls away for good is the departure release's, conditional_mode/stop_release.py).

Not covered, on purpose: Force Stop and stop signs (their stop point is a line, not a car), a vision-only lead,
a lead more than a lane-half to the side (a car turning out of the lane), a lead doing more than 3 mph.
"""
import math
from dataclasses import dataclass

START_OVER_M = 1.0         # start once the lead is this much past the standing gap (3 ft)
DONE_OVER_M = 0.3          # arrived: the hold takes over again
MAX_LEAD_M = 15.0          # a car this far ahead is not the queue in front of us anymore
MAX_LEAD_MPS = 1.5         # faster than this the lead is leaving, not creeping
MAX_LATERAL_M = 1.0
MIN_PROB = 0.95            # the camera's lead matches this radar track
MAX_SPEED_MPS = 1.2        # 2.7 mph
MAX_EGO_MPS = 2.0
GAIN = 0.5                 # target speed per meter still to go
ACCEL_MAX = 0.5
DECEL_MAX = -1.0
DWELL_NS = 500_000_000     # the opening must last this long before we move
MAX_GAP_NS = 150_000_000   # samples further apart than this start over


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


class QueueCreep:
  def __init__(self):
    self.reset()

  def reset(self):
    self.active = False
    self.since_ns = self.last_ns = 0
    self.reason = 'idle'

  def _stop(self, reason):
    self.active = False
    self.since_ns = 0
    self.reason = reason
    return None

  def update(self, f: Frame) -> float | None:
    """The acceleration to roll up with, or None: the hold stays as it is."""
    values = (f.v_ego, f.lead_prob, f.lead_m, f.lead_mps, f.lead_lateral_m, f.stand_gap_m)
    if type(f.now_ns) is not int or not all(type(v) in (int, float) and math.isfinite(v) for v in values):
      return self._stop('bad input')
    fresh = 0 < f.now_ns - self.last_ns <= MAX_GAP_NS
    self.last_ns = f.now_ns
    if not fresh:
      self.active, self.since_ns = False, 0
    if not f.hold:
      return self._stop('no hold')
    if not f.engaged or f.pedal or not f.drive_gear:
      return self._stop('driver or not engaged')
    if not 0.0 <= f.v_ego <= MAX_EGO_MPS:
      return self._stop('moving')
    if not (f.lead_present and f.lead_radar and f.lead_prob >= MIN_PROB):
      return self._stop('no confirmed radar lead')
    if abs(f.lead_lateral_m) > MAX_LATERAL_M:
      return self._stop('lead off to the side')
    if not -0.2 <= f.lead_mps <= MAX_LEAD_MPS:
      return self._stop('lead leaving or backing up')
    if f.lead_m > MAX_LEAD_M:
      return self._stop('lead far')
    over = f.lead_m - f.stand_gap_m
    if not self.active:
      if not f.standstill or over < START_OVER_M:
        return self._stop('at the standing gap' if f.standstill else 'moving')
      if self.since_ns == 0:
        self.since_ns = f.now_ns
      if f.now_ns - self.since_ns < DWELL_NS:
        self.reason = 'confirming'
        return None
      self.active = True
    if over <= DONE_OVER_M:
      return self._stop('arrived')
    self.reason = 'rolling up'
    target = min(MAX_SPEED_MPS, GAIN * over)
    return max(DECEL_MAX, min(ACCEL_MAX, target - f.v_ego))


def frame_from(sm, cp, planner, detector, *, now_ns: int, stand_gap: float) -> Frame | None:
  """The live inputs; None when anything needed is missing."""
  try:
    from opendbc.car import structs
    car, control, state, lead = sm['carState'], sm['carControl'], sm['selfdriveState'], sm['radarState'].leadOne
    plan = getattr(planner, 'force_stop_plan', None)
    forced = plan is not None and (plan.forcing or plan.should_stop)
    sign = detector is not None and getattr(detector, 'standstill_reason', None) == 'sign'
    return Frame(
      now_ns=now_ns, hold=bool(planner.output_should_stop is True and not forced and not sign),
      v_ego=float(car.vEgo), standstill=bool(car.standstill),
      drive_gear=car.gearShifter == structs.CarState.GearShifter.drive,
      pedal=bool(car.gasPressed or car.brakePressed),
      engaged=bool(state.enabled and control.enabled and control.longActive and car.canValid and not car.canTimeout and
                   not car.doorOpen and not car.seatbeltUnlatched and not car.accFaulted),
      lead_present=bool(lead.present), lead_radar=bool(lead.radar and lead.radarTrackId >= 0), lead_prob=float(lead.modelProb),
      lead_m=float(lead.dRel), lead_mps=float(lead.vLead), lead_lateral_m=float(lead.yRel), stand_gap_m=float(stand_gap))
  except (AttributeError, KeyError, IndexError, TypeError, ValueError):
    return None


def apply(owner: QueueCreep, sm, cp, planner, detector, *, now_ns: int, stand_gap: float) -> bool:
  """After the stop hold: let the car roll up behind a queue car. True while it does."""
  frame = frame_from(sm, cp, planner, detector, now_ns=now_ns, stand_gap=stand_gap)
  if frame is None:
    owner.reset()
    return False
  accel = owner.update(frame)
  if accel is None:
    return False
  planner.output_should_stop = False
  planner.output_a_target = float(accel)
  return True
