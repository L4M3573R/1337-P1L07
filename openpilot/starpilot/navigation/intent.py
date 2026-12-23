"""Route advice admitted through existing lateral and longitudinal owners."""

import math

from openpilot.cereal import log
from openpilot.common.constants import CV

from openpilot.starpilot.navigation.wire import navigation_state
from openpilot.starpilot.navigation.slowdown import DEFAULT_SLOWDOWN_PERCENT, valid_slowdown_percent
from openpilot.starpilot.lateral.signal_turn import SignalTurnEvidence

SERVICE = 'starpilotNavigation'
MAX_AGE_NS = 2_500_000_000
SIGNAL_STOP_RELEASE_NS = 1_000_000_000  # retired: StarPilot holds a predicted stop until standstill
NAVIGATION_BRAKE_MAGNITUDE = 1.0
TARGET_MPH = {'uturn': 5., 'sharpLeft': 10., 'sharpRight': 10., 'left': 14., 'right': 14.}


def current_instruction(sm, now_ns: int):
  try:
    nav, device = navigation_state(sm[SERVICE]), sm['deviceState']
    stamp = sm.logMonoTime[SERVICE]
    device_stamp = sm.logMonoTime['deviceState']
    if (not sm.valid[SERVICE] or not sm.alive[SERVICE] or not nav.enabled or not nav.controlValid or
        nav.status != 'guiding' or not nav.sessionId or not nav.revision or
        not 0 < nav.frameMonoTime <= stamp <= now_ns <= nav.frameMonoTime + MAX_AGE_NS or
        not sm.valid['deviceState'] or not sm.alive['deviceState'] or not device.started or
        not 0 < device.startedMonoTime == nav.startedMonoTime <= device_stamp <= now_ns <= device_stamp + 2_000_000_000 or
        not nav.startedMonoTime <= nav.locationMonoTime <= now_ns <= nav.locationMonoTime + MAX_AGE_NS):
      return None
    for service in ('carState', 'carControl'):
      source = sm.logMonoTime[service]
      if not sm.valid[service] or not sm.alive[service] or not nav.startedMonoTime <= source <= now_ns <= source + 100_000_000:
        return None
    cs = sm['carState']
    if not cs.canValid or cs.canTimeout or str(cs.gearShifter) != 'drive':
      return None
    return nav
  except (KeyError, AttributeError, TypeError):
    return None


def _following(sm) -> bool:
  """The planner is following a car ahead (longitudinalPlan.hasLead); unknown counts as not."""
  try:
    return bool(sm['longitudinalPlan'].hasLead)
  except (KeyError, AttributeError, TypeError):
    return False


def within_turn_window(speed, distance):
  return math.isfinite(speed) and speed >= 0 and math.isfinite(distance) and 0 <= distance <= min(90., max(35., speed * 6.))


def turn_desire(sm, now_ns: int, current_desire, *, supported: bool):
  if not supported or current_desire != log.Desire.none:
    return current_desire
  nav = current_instruction(sm, now_ns)
  if nav is None:
    return current_desire
  cs, cc, instruction = sm['carState'], sm['carControl'], nav.instruction
  if (not cc.latActive or cs.standstill or cs.vEgo >= 14 or not within_turn_window(cs.vEgo, instruction.distanceMeters) or
      instruction.maneuverType != 'turn'):
    return current_desire
  if instruction.maneuverModifier in ('left', 'sharpLeft') and cs.leftBlinker and not cs.rightBlinker and not cs.leftBlindspot:
    return log.Desire.turnLeft
  if instruction.maneuverModifier in ('right', 'sharpRight') and cs.rightBlinker and not cs.leftBlinker and not cs.rightBlindspot:
    return log.Desire.turnRight
  return current_desire


def turn_speed(maneuver, min_steer_speed: float, slowdown_percent: int = DEFAULT_SLOWDOWN_PERCENT, *, traveled: float = 0.) -> float | None:
  kind, modifier = maneuver.maneuverType, maneuver.maneuverModifier
  target = TARGET_MPH.get(modifier) if kind == 'turn' else None
  if modifier == 'uturn' or 'uturn' in kind or 'u-turn' in kind:
    target = 5.
  elif 'roundabout' in kind or 'rotary' in kind:
    target = 12.
  if target is None or not math.isfinite(maneuver.distanceMeters) or maneuver.distanceMeters < 0:
    return None
  target = max(target * CV.MPH_TO_MS, min_steer_speed)
  ordinary = kind == 'turn' and modifier in ('left', 'right')
  approach_decel, settling_distance = (.75, 20.) if ordinary else (.45, 8.)
  if valid_slowdown_percent(slowdown_percent) and slowdown_percent != DEFAULT_SLOWDOWN_PERCENT:
    # Distance scale is .25 at 0%, 1 at 50%, and 2 at 100%. Keep the
    # existing braking envelope and preserve the turn-speed settling buffer.
    scale = 1.0 + (slowdown_percent - DEFAULT_SLOWDOWN_PERCENT) * (.015 if slowdown_percent < DEFAULT_SLOWDOWN_PERCENT else .02)
    approach_decel = min(approach_decel / scale, NAVIGATION_BRAKE_MAGNITUDE)
  return math.sqrt(target * target + 2 * approach_decel * max(0., maneuver.distanceMeters - traveled - settling_distance))


def cruise_ceiling(sm, CP, now_ns: int, cruise_mps: float, *, slowdown_percent: int = DEFAULT_SLOWDOWN_PERCENT) -> float | None:
  nav = current_instruction(sm, now_ns)
  if nav is None:
    return None
  cs, cc = sm['carState'], sm['carControl']
  if (not CP.openpilotLongitudinalControl or CP.passive or CP.dashcamOnly or not cc.longActive or
      cs.gasPressed or cs.brakePressed or not math.isfinite(cruise_mps) or cruise_mps <= 0):
    return None
  minimum = float(CP.minSteerSpeed)
  if not math.isfinite(minimum) or not math.isfinite(cs.vEgo) or cs.vEgo < 0:
    return None
  # Route distance is measured at the last location fix.
  traveled = cs.vEgo * ((now_ns - nav.locationMonoTime) / 1e9)
  for instruction in (nav.instruction, nav.nextManeuver):
    target = turn_speed(instruction, max(minimum, 0.), slowdown_percent, traveled=traveled)
    if target is not None and target + .25 < cruise_mps:
      return target
  return None


def matching_turn_signal(sm, now_ns: int, *, supported: bool) -> bool:
  nav = current_instruction(sm, now_ns) if supported else None
  if nav is None:
    return False
  cs, instruction = sm['carState'], nav.instruction
  matching = ((instruction.maneuverModifier in ('left', 'sharpLeft') and cs.leftBlinker and not cs.rightBlinker) or
              (instruction.maneuverModifier in ('right', 'sharpRight') and cs.rightBlinker and not cs.leftBlinker))
  return bool(instruction.maneuverType == 'turn' and matching and within_turn_window(cs.vEgo, instruction.distanceMeters))


APPROACH_MAX_MPH = 45.0  # signalled above this, nothing is planned for a turn yet


def _fix_age_s(fix, now_ns: int) -> float:
  """How old the chosen GPS fix is, in seconds (0 when it cannot be told)."""
  try:
    return max(0.0, (now_ns - int(fix[1][0])) / 1e9)
  except (TypeError, ValueError, IndexError):
    return 0.0


class TurnIntent:
  def __init__(self, params=None, cp=None):
    from openpilot.starpilot.lateral.auto_lane_change import steering_capable
    from openpilot.starpilot.lateral.turn_initiation_preferences import TurnInitiationPreference
    self.model_y = bool(cp is not None and cp.brand == 'tesla' and cp.carFingerprint == 'TESLA_MODEL_Y')
    self.departure_sample = None
    self.guidance = TurnInitiationPreference(params) if params is not None else None
    self.steering_capable = steering_capable(cp)
    self.signal_model = SignalTurnEvidence()
    self.automatic_turn_enabled = False
    self.signal_stop_hold = False
    self.signal_stop_completed = False
    self.no_lane_side = 0  # -1 left / 1 right: modeld's lane_clearly_absent for the blinker side, last frame
    self.approach_lane_change = False  # a lane change is running on this blinker
    self.approach_turn_lane = False  # one finished on this blinker: now in the lane the turn leaves from
    self.approach_reason = ''
    self.key = None
    self.stop_hold = False
    # Decision log for remote review: where this frame's turn desire came from, or what held it back.
    self.source = ''
    self.blocked_by = ''
    # Blinker turns timed to the road (map or nudge) instead of turning the moment the blinker goes on.
    from openpilot.starpilot.navigation.blinker_turns import BlinkerTurn, MapTurnFinder
    self.blinker_turn = BlinkerTurn()
    self.map_finder = MapTurnFinder(remote=True)  # the road search runs in sideroadd, never in modeld
    self._mode, self._mode_read_ns = 'shadow', 0
    self.turn_distance = None
    # Shadow mode: what the map/nudge timing would do, logged while the old behavior steers.
    self.shadow_turning, self.shadow_reason, self.shadow_start_m = False, '', None

  def _turn_mode(self, now_ns: int) -> str:
    if now_ns - self._mode_read_ns >= 1_000_000_000 or now_ns < self._mode_read_ns:
      from openpilot.starpilot.navigation.blinker_turns import mode
      self._mode, self._mode_read_ns = mode(), now_ns
    return self._mode

  def _approach(self, sm, now_ns: int, cs, current_desire) -> None:
    """Above the turn cutoff with the blinker on: publish the mapped road ahead to plannerd's turn speed early enough to
    ease down to the turn speed (36 mph to 9 mph takes about 120 m at turn_speed.TURN_DECEL), but only when the blinker
    can only mean a turn: no lane on that side (modeld's lane_clearly_absent), or a lane change toward it has just
    finished on this blinker (into the turn lane). Never while a lane change is running. 2026-11-16: signalled at 36 mph,
    the turn logic woke below 20 mph with the road 21 m away and the car entered the turn at 18 mph."""
    from openpilot.starpilot.gps.source import select_source
    from openpilot.starpilot.navigation.blinker_turns import LOOKUP_MAX_AGE_S, signal_limit
    side = 'left' if cs.leftBlinker else 'right'
    lane_change = current_desire in (log.Desire.laneChangeLeft, log.Desire.laneChangeRight)
    if lane_change:
      self.approach_lane_change = True
    elif self.approach_lane_change:
      self.approach_lane_change, self.approach_turn_lane = False, True
      self.blinker_turn.restart_signal()
    fix = select_source(sm, now_ns)
    heading = lookup = None
    if fix is not None:
      gps = fix[1][1]
      if math.isfinite(gps.bearingDeg) and gps.speed > 1.0:
        heading = float(gps.bearingDeg)
        self.map_finder.request(gps.latitude, gps.longitude, heading, side, _fix_age_s(fix, now_ns), float(cs.vEgo))
      lookup = self.map_finder.latest(side)
    # keeps the signal distance and the heading at the blinker counting; above the cutoff it never turns
    self.blinker_turn.update(now_ns / 1e9, side, cs.vEgo, heading, lookup, False, lead=_following(sm),
                             yaw_rate=getattr(cs, 'yawRate', None))
    fresh = lookup is not None and 0.0 <= now_ns / 1e9 - lookup.t <= LOOKUP_MAX_AGE_S
    road = lookup.road if fresh else None
    distance = None
    if lane_change:
      self.approach_reason = 'lane change under way'
    elif not (self.no_lane_side == (-1 if side == 'left' else 1) or self.approach_turn_lane):
      self.approach_reason = 'a lane on that side: may be a lane change'
    elif road is None:
      self.approach_reason = 'no mapped road on that side'
    else:
      distance = road.distance_m - max(0.0, cs.vEgo) * max(0.0, now_ns / 1e9 - lookup.t)
      if self.blinker_turn.signal_m + distance > signal_limit(self.blinker_turn.blink_v):
        distance, self.approach_reason = None, 'mapped road too far for this blinker'
      else:
        self.approach_reason = 'slowing for the mapped road'
    if now_ns - getattr(self, '_turn_status_ns', 0) >= 100_000_000:
      self._turn_status_ns = now_ns
      from openpilot.starpilot.navigation.turn_speed import write_status
      write_status({'t': now_ns / 1e9, 'side': side, 'turning': False, 'distance_m': distance,
                    'angle_deg': float(road.angle_deg) if distance is not None else None})

  def _timed_turn(self, sm, now_ns: int, cs) -> bool:
    """Map/nudge timing: True once the turn should start (and while it is in progress)."""
    from openpilot.starpilot.gps.source import select_source
    from openpilot.starpilot.navigation.blinker_turns import nudged_toward
    side = 'left' if cs.leftBlinker else 'right'
    fix = select_source(sm, now_ns)
    heading = lookup = None
    if fix is not None:
      gps = fix[1][1]
      if math.isfinite(gps.bearingDeg) and gps.speed > 1.0:
        heading = float(gps.bearingDeg)
        self.map_finder.request(gps.latitude, gps.longitude, heading, side, _fix_age_s(fix, now_ns), float(cs.vEgo))
      lookup = self.map_finder.latest(side)
    was_turning = self.blinker_turn.turning
    decision = self.blinker_turn.update(now_ns / 1e9, side, cs.vEgo, heading, lookup,
                                        nudged_toward(side, cs.steeringPressed, cs.steeringTorque, getattr(cs, 'steeringAngleDeg', None)),
                                        lead=_following(sm), yaw_rate=getattr(cs, 'yawRate', None))
    self.turn_distance = decision.distance_m
    self.shadow_turning, self.shadow_reason = decision.turning, decision.reason
    # for plannerd's turn speed (turn_speed.py): side, turn under way, distance to the side road and its angle
    if now_ns - getattr(self, '_turn_status_ns', 0) >= 100_000_000:
      self._turn_status_ns = now_ns
      road = lookup.road if lookup is not None else None
      from openpilot.starpilot.navigation.turn_speed import write_status
      write_status({'t': now_ns / 1e9, 'side': side, 'turning': bool(decision.turning),
                    'distance_m': decision.distance_m if road is not None else None,
                    'angle_deg': float(road.angle_deg) if road is not None else None})
    if decision.turning and not was_turning:
      self.shadow_start_m = None if decision.distance_m is None else round(decision.distance_m)
    elif not decision.turning:
      self.shadow_start_m = None
    return decision.turning

  def select(self, sm, now_ns: int, current_desire, *, supported: bool, model_stop: bool, waiting_for_lane: bool = False):
    self.source, self.blocked_by = '', ''
    try:
      cs = sm['carState']
      signaling = bool(cs.leftBlinker or cs.rightBlinker)
      preferred = self.guidance.sample(now_ns, signaling=signaling,
                                       maneuver_active=current_desire != log.Desire.none) if self.guidance is not None else False
    except (AttributeError, KeyError, TypeError):
      preferred = False
    # upstream (testing 2026-11-20): automatic turns (navigation and blinker) are their own opt-in, AutomaticTurnInitiation
    self.automatic_turn_enabled = bool(preferred and supported and self.steering_capable)
    departure, self.departure_sample = self.departure_sample, None
    if not self.automatic_turn_enabled:
      self.key = None
      self.stop_hold = self.signal_stop_hold = self.signal_stop_completed = False
      # the turn-speed approach and the shadow log still run there; its first gate keeps any turn desire out
      return self.signal_desire(sm, now_ns, current_desire, supported=supported, model_stop=model_stop)
    nav = current_instruction(sm, now_ns)
    key = (nav.sessionId, nav.startedMonoTime) if nav is not None else None
    if key != self.key:
      self.key, self.stop_hold = key, False
    if nav is None:
      return self.signal_desire(sm, now_ns, current_desire, supported=supported, model_stop=model_stop, departure=departure)
    cs = sm['carState']
    try:
      stamp, plan = sm.logMonoTime['longitudinalPlan'], sm['longitudinalPlan']
      plan_valid = (sm.valid['longitudinalPlan'] and sm.alive['longitudinalPlan'] and
                    nav.startedMonoTime <= stamp <= now_ns <= stamp + 150_000_000 and
                    nav.startedMonoTime <= plan.modelMonoTime <= stamp)
    except (KeyError, AttributeError, TypeError):
      plan_valid = False
    if cs.standstill or cs.leftBlinker == cs.rightBlinker:
      self.stop_hold = False
    elif model_stop or (plan_valid and plan.shouldStop):
      self.stop_hold = True
    if self.stop_hold or not plan_valid:
      self.blocked_by = 'navigation stop hold' if self.stop_hold else 'plan not current'
      return current_desire
    if waiting_for_lane and matching_turn_signal(sm, now_ns, supported=supported):
      return current_desire
    selected = turn_desire(sm, now_ns, current_desire, supported=supported)
    if selected != log.Desire.none:
      if selected != current_desire:
        self.source = 'navigation'
      return selected
    return self.signal_desire(sm, now_ns, current_desire, supported=supported, model_stop=model_stop, departure=departure)

  def signal_desire(self, sm, now_ns, current_desire, *, supported, model_stop, departure=None):
    if self.guidance is None:
      return current_desire
    try:
      cs, cc, device, plan = (sm[name] for name in ('carState', 'carControl', 'deviceState', 'longitudinalPlan'))
      signaling = bool(cs.leftBlinker or cs.rightBlinker)
      # StarPilot turn desires: once a stop is predicted short of the turn, hold the turn until that stop is completed
      # (upstream: released once the stop request clears after a standstill) or the blinker turns off.
      stop_predicted = bool(model_stop or plan.shouldStop)
      turn_mode = self._turn_mode(now_ns)
      timed = turn_mode == 'map'
      timed_now = False   # the timed turn's state has been brought up to date this frame
      if not signaling:
        self.blinker_turn.update(now_ns / 1e9, None, cs.vEgo, None, None, False)
        self.shadow_turning, self.shadow_reason, self.shadow_start_m = False, '', None
        self.approach_lane_change = self.approach_turn_lane = False
        self.approach_reason = ''
      elif (timed and cs.leftBlinker != cs.rightBlinker and cc.latActive and str(cs.gearShifter) == 'drive' and
            math.isfinite(cs.vEgo) and 20 * CV.MPH_TO_MS <= cs.vEgo < APPROACH_MAX_MPH * CV.MPH_TO_MS):
        try:
          self._approach(sm, now_ns, cs, current_desire)
        except (KeyError, AttributeError, TypeError, ValueError) as e:  # slowing early is a nicety; never cost the turn
          from openpilot.starpilot.diagnostics.features import log_error
          log_error('turn_intent', e, where='approach')
      elif (timed and cs.leftBlinker != cs.rightBlinker and math.isfinite(cs.vEgo) and
            cs.vEgo >= APPROACH_MAX_MPH * CV.MPH_TO_MS):
        # signalled at speed: nothing is planned yet, but the distance since the blinker keeps counting, so a road
        # 300 m on is not taken for the one signalled for once the car has slowed (2026-11-17 review, finding 28)
        self.blinker_turn.update(now_ns / 1e9, 'left' if cs.leftBlinker else 'right', cs.vEgo, None, None, False,
                                 lead=_following(sm), yaw_rate=getattr(cs, 'yawRate', None))
      elif (timed and cs.leftBlinker != cs.rightBlinker and math.isfinite(cs.vEgo) and cs.vEgo < 20 * CV.MPH_TO_MS and
            str(cs.gearShifter) == 'drive'):
        # Map mode under the cutoff: the turn's own state and the status for the turn speed are kept up BEFORE the
        # gates below, which only hold the steering request back. They used to come after: a blind spot or a stop
        # ended the status (the speed ceiling lifted mid-turn) and the stop at the line was never seen, so "pulling
        # away from the stop" could not start a turn (2026-11-17 review, findings 18 and 27).
        try:
          self._timed_turn(sm, now_ns, cs)
          timed_now = True
        except (KeyError, AttributeError, TypeError, ValueError) as e:
          from openpilot.starpilot.diagnostics.features import log_error
          log_error('turn_intent', e, where='timed')
      elif turn_mode == 'shadow' and cs.leftBlinker != cs.rightBlinker:
        try:
          self._timed_turn(sm, now_ns, cs)  # decide and log only, on every blinker use; the old behavior still steers
        except (KeyError, AttributeError, TypeError, ValueError) as e:  # a shadow log must never cost the turn itself
          from openpilot.starpilot.diagnostics.features import log_error
          log_error('turn_intent', e, where='shadow')
      if timed:
        stop_predicted = False  # the turn waits for the road itself, so a predicted stop needs no extra hold
      # The first gate that fails is logged (blockedBy) when exactly one blinker is on. Standstill, the stop hold and
      # the low speed bound come after the freshness checks, so only fresh, valid messages can complete a stop.
      gates = (('unsupported model', not supported), ('car cannot steer', not self.steering_capable),
               ('automatic turns off', not self.automatic_turn_enabled),
               # Below the cutoff the turn wins over a queued or running lane change toward the blinker (as in
               # sunnypilot); any other maneuver already under way is kept as it is.
               ('other maneuver', current_desire not in (log.Desire.none, log.Desire.laneChangeLeft if cs.leftBlinker else
                                                         log.Desire.laneChangeRight)),
               ('steering inactive', not cc.latActive),
               ('CAN invalid', not cs.canValid or cs.canTimeout), ('not in drive', str(cs.gearShifter) != 'drive'),
               # upstream (testing 2026-11-18): above 20 mph only while the model forecasts this turn and the driver
               # is not steering (SignalTurnEvidence, observed by modeld; it also needs slowing and under ~31 mph)
               ('speed outside 0.1-20 mph', not math.isfinite(cs.vEgo) or (cs.vEgo >= 20 * CV.MPH_TO_MS and
                                             (cs.steeringPressed or not self.signal_model.current(sm, now_ns)))),
               ('not started', not device.started))
      blocked = next((name for name, failed in gates if failed), None)
      if blocked is not None:
        self.blocked_by = blocked if cs.leftBlinker != cs.rightBlinker else ''
        return current_desire
      for service, age in (('carState', 100_000_000), ('carControl', 100_000_000),
                           ('longitudinalPlan', 150_000_000), ('deviceState', 2_000_000_000)):
        stamp = sm.logMonoTime[service]
        if (not sm.valid[service] or not sm.alive[service] or
            not 0 < device.startedMonoTime <= stamp <= now_ns <= stamp + age):
          self.blocked_by = f'stale {service}'
          return current_desire
      if not device.startedMonoTime <= plan.modelMonoTime <= sm.logMonoTime['longitudinalPlan']:
        self.blocked_by = 'stale plan'
        return current_desire
      if self.model_y and self.signal_stop_hold and not self.signal_stop_completed and not cs.standstill:
        # A short pedal restart can cross zero without ESP asserting standstill.
        # Requalify only the model hint, never vehicle standstill or motion authority.
        if (cs.leftBlinker != cs.rightBlinker and cs.gasPressed and not cs.brakePressed and
            not (cs.steeringPressed or cs.steeringDisengage or cs.steerFaultTemporary or cs.steerFaultPermanent) and
            not (cs.leftBlindspot if cs.leftBlinker else cs.rightBlindspot)):
          stamp = sm.logMonoTime['carState']
          key = (device.startedMonoTime, cs.leftBlinker)
          if abs(cs.vEgoRaw) <= .1 and abs(cs.vEgo) <= .1:
            self.departure_sample = (key, stamp)
          elif (departure is not None and departure[0] == key and 0 < stamp - departure[1] <= 500_000_000 and
                0. < cs.vEgoRaw < 1.5 and 0. < cs.vEgo < 1.5 and cs.aEgo > 0.):
            if min(cs.vEgoRaw, cs.vEgo) >= .3 and not model_stop and not plan.shouldStop:
              self.signal_stop_hold = False
            else:
              self.departure_sample = departure
      if not signaling:
        self.signal_stop_hold = self.signal_stop_completed = False
      elif cs.standstill:
        self.signal_stop_hold = False
        self.signal_stop_completed = True
      elif stop_predicted:
        self.signal_stop_hold = True
      elif self.signal_stop_completed:
        # A completed stop may release after its final planner sample clears.
        self.signal_stop_hold = self.signal_stop_completed = False
      late_gates = (('stop predicted', self.signal_stop_hold), ('standstill', cs.standstill),
                    ('speed outside 0.1-20 mph', cs.vEgo <= 0.1), ('no single blinker', cs.leftBlinker == cs.rightBlinker))
      blocked = next((name for name, failed in late_gates if failed), None)
      if blocked is not None:
        self.blocked_by = blocked if cs.leftBlinker != cs.rightBlinker else ''
        return current_desire
      if (cs.leftBlinker and cs.leftBlindspot) or (cs.rightBlinker and cs.rightBlindspot):
        self.blocked_by = 'blind spot'
        return current_desire
      if timed and not (self.blinker_turn.turning if timed_now else self._timed_turn(sm, now_ns, cs)):
        self.blocked_by = self.shadow_reason
        return current_desire
      self.source = 'map' if timed and self.blinker_turn.turning and self.turn_distance is not None else \
                    'nudge' if timed else 'blinker'
      return log.Desire.turnLeft if cs.leftBlinker else log.Desire.turnRight
    except (KeyError, AttributeError, TypeError, ValueError):
      pass
    return current_desire
