"""Blinker turns timed to the road: wait for the mapped road or a nudge, then hold the turn until it is done."""
import pytest

from openpilot.starpilot.navigation import blinker_turns as bt
from openpilot.starpilot.navigation.road_tiles import encode_road_tile
from openpilot.starpilot.navigation.side_road import SideRoad
from openpilot.starpilot.navigation.tests.test_side_road import ROADS, car_at, tile_with

V = 7.0  # m/s, about 16 mph


@pytest.fixture
def turn_case(tmp_path):
  """A left blinker at 11 mph with steering active (the same setup the blinker-gate tests use)."""
  from dataclasses import replace
  from types import SimpleNamespace as NS
  from opendbc.car import structs
  from openpilot.common.params import Params
  from openpilot.starpilot.lateral.lane_change_preferences import KEY, LaneChangePolicy, to_value
  from openpilot.starpilot.navigation.tests.test_signal_guidance import NOW
  params = Params(str(tmp_path))
  cp = structs.CarParams.new_message(carFingerprint='real', brand='hyundai', steerControlType='torque')
  cp.safetyConfigs = [structs.CarParams.SafetyConfig.new_message(safetyModel='hyundai')]
  params.put(KEY, to_value(replace(LaneChangePolicy(), turn_signal_guidance=True)), block=True)
  params.put_bool('AutomaticTurnInitiation', True, block=True)   # block: an unfinished write made this fixture flaky; upstream 2026-11-20: automatic turns are their own opt-in
  class SM(dict):
    valid = dict.fromkeys(('carState', 'carControl', 'deviceState', 'longitudinalPlan'), True)
    alive = dict(valid)
    logMonoTime = dict.fromkeys(valid, NOW)
  sm = SM(carState=NS(canValid=True, canTimeout=False, gearShifter='drive', vEgo=5., standstill=False,
                     leftBlinker=True, rightBlinker=False, leftBlindspot=False, rightBlindspot=False),
          carControl=NS(latActive=True), deviceState=NS(started=True, startedMonoTime=1),
          longitudinalPlan=NS(shouldStop=False, modelMonoTime=NOW))
  return params, cp, sm


def lookup(t, distance, known=True):
  return bt.Lookup(t, 'left', SideRoad(distance, 90.0, 'street') if distance is not None else None, known)


def test_waits_for_the_mapped_road_then_turns_at_it():
  turn = bt.BlinkerTurn()
  found = lookup(0.0, 60.0)
  d = turn.update(0.0, 'left', V, 0.0, found, nudged=False)
  assert not d.turning and d.reason == 'map: waiting for the road' and d.distance_m == pytest.approx(60.0)
  t = 0.0
  while not d.turning and t < 20:
    t += 0.05
    d = turn.update(t, 'left', V, 0.0, found, nudged=False)  # same lookup: moved forward by the distance driven
  assert d.turning and d.reason == 'map: at the road'
  assert 60.0 - V * t == pytest.approx(bt.trigger_distance(V), abs=0.5)


def test_no_mapped_road_waits_for_a_nudge_and_never_turns_on_its_own():
  turn = bt.BlinkerTurn()
  for i in range(100):
    d = turn.update(i * 0.05, 'left', V, 0.0, lookup(i * 0.05, None), nudged=False)
    assert not d.turning
  assert d.reason == 'map: no road there, waiting for a nudge'
  assert turn.update(5.1, 'left', V, 0.0, None, nudged=True).turning
  assert bt.BlinkerTurn().update(0.0, 'left', V, 0.0, None, nudged=False).reason == 'map: looking up the road, waiting for a nudge'
  unknown = bt.Lookup(0.0, 'left', None, False)
  assert bt.BlinkerTurn().update(0.0, 'left', V, 0.0, unknown, nudged=False).reason == 'no map here, waiting for a nudge'


def test_once_turning_it_holds_until_the_car_has_turned():
  turn = bt.BlinkerTurn()
  assert turn.update(0.0, 'left', V, 10.0, None, nudged=True).turning
  for i, heading in enumerate((5.0, -20.0, -50.0)):  # turning left: heading falls; no lookup, no nudge any more
    assert turn.update(0.1 * (i + 1), 'left', 4.0, heading, None, nudged=False).turning
  d = turn.update(0.5, 'left', 4.0, -62.0, None, nudged=False)  # 72 degrees turned
  assert not d.turning and d.reason == 'turn done'


def test_blinker_off_speeding_up_or_switching_sides_ends_it():
  turn = bt.BlinkerTurn()
  turn.update(0.0, 'left', V, 0.0, None, nudged=True)
  assert not turn.update(0.1, None, V, 0.0, None, nudged=False).turning
  turn.update(0.2, 'left', V, 0.0, None, nudged=True)
  assert not turn.update(0.3, 'left', bt.CUTOFF_MPS + bt.ABORT_MARGIN_MPS + 1, 0.0, None, nudged=False).turning
  turn.update(0.4, 'left', V, 0.0, None, nudged=True)
  assert not turn.update(0.5, 'right', V, 0.0, None, nudged=False).turning
  assert bt.BlinkerTurn().update(0.0, 'left', bt.CUTOFF_MPS + 0.1, 0.0, lookup(0.0, 5.0), nudged=False).reason == bt.FAST_TURN_REASON   # it never turns there; the reason says the map saw the road


@pytest.mark.parametrize('side, pressed, torque, expected', [
  ('left', True, 80.0, True), ('left', True, -80.0, False), ('right', True, -80.0, True), ('left', False, 80.0, False),
  (None, True, 80.0, False)])
def test_nudge_direction(side, pressed, torque, expected):
  assert bt.nudged_toward(side, pressed, torque) is expected


class Store:
  def __init__(self, tiles):
    self.raw = {t.key: encode_road_tile({c: [pts[o[i]:o[i + 1]] for i in range(len(o) - 1)] for c, (pts, o) in t.lines.items()})
                for t in tiles}

  def read(self, key):
    return self.raw.get(key)


def test_finder_reads_stored_tiles_and_says_when_the_map_knows_the_road():
  finder = bt.MapTurnFinder(store=Store([tile_with(ROADS)]))
  found = finder.lookup_now(1.0, *car_at(), 0.0, 'left')
  assert found.map_known and found.road is not None and found.road.distance_m == pytest.approx(80, abs=2)
  off_road = finder.lookup_now(1.0, *car_at(east=80), 0.0, 'left')
  assert not off_road.map_known and off_road.road is None
  assert not bt.MapTurnFinder(store=Store([])).lookup_now(1.0, *car_at(), 0.0, 'left').map_known


def test_settings_accept_speed_and_reject_unknown(tmp_path):
  path = tmp_path / 'blinker_turns.json'
  path.write_text('{"mode": "speed"}')
  assert bt.mode(path) == 'speed'
  path.write_text('{"mode": "sideways"}')
  assert bt.mode(path) == 'shadow'




def test_settings_default_is_shadow(tmp_path):
  assert bt.mode(tmp_path / 'missing.json') == 'shadow'
  (tmp_path / 'b.json').write_text('{"mode": "map"}')
  assert bt.mode(tmp_path / 'b.json') == 'map'


def test_shadow_mode_keeps_the_old_turn_and_logs_the_timed_decision(monkeypatch, turn_case):
  from openpilot.cereal import log
  from openpilot.starpilot.diagnostics.features import turn_decision
  from openpilot.starpilot.navigation.intent import TurnIntent
  from openpilot.starpilot.navigation.tests.test_signal_guidance import select
  params, cp, sm = turn_case
  monkeypatch.setattr(bt, 'mode', lambda path=None: 'shadow')
  sm['carState'].steeringPressed, sm['carState'].steeringTorque = False, 0.0
  owner = TurnIntent(params, cp)
  assert select(owner, sm) == log.Desire.turnLeft  # the old behavior still steers
  logged = turn_decision(owner, log.Desire.turnLeft)
  assert logged['timed'] == 'map: looking up the road, waiting for a nudge' and not logged['timed_turning']
  sm['carState'].steeringPressed, sm['carState'].steeringTorque = True, 90.0
  select(owner, sm)
  assert turn_decision(owner, log.Desire.turnLeft)['timed_turning']


def test_map_mode_waits_instead_of_turning_at_once(monkeypatch, turn_case):
  from openpilot.cereal import log
  from openpilot.starpilot.navigation.intent import TurnIntent
  from openpilot.starpilot.navigation.tests.test_signal_guidance import select
  params, cp, sm = turn_case
  monkeypatch.setattr(bt, 'mode', lambda path=None: 'map')
  sm['carState'].steeringPressed, sm['carState'].steeringTorque = False, 0.0
  owner = TurnIntent(params, cp)
  assert select(owner, sm) == log.Desire.none and owner.blocked_by == 'map: looking up the road, waiting for a nudge'
  sm['carState'].steeringPressed, sm['carState'].steeringTorque = True, 90.0
  assert select(owner, sm) == log.Desire.turnLeft and owner.source == 'nudge'
  sm['carState'].steeringPressed = False
  assert select(owner, sm) == log.Desire.turnLeft  # held after the nudge


def test_trigger_distance_starts_the_turn_before_the_driver_would():
  # calibrated on recorded turns: about 3.2 s of travel plus 7 m before the side road (at least 5 m)
  assert bt.trigger_distance(0.0) == pytest.approx(7.0)
  assert bt.trigger_distance(6.0) == pytest.approx(6.0 * 3.2 + 7.0)


def pull_away(turn, stop_distance, *, lead=False, lookup_at=None):
  """Stopped with the blinker on (no map heading at rest), then pulling away at 3 m/s with lookups arriving."""
  t = 0.0
  for _ in range(20):  # 1 s stopped
    turn.update(t, 'left', 0.0, None, None, nudged=False, lead=lead)
    t += 0.05
  driven, d = 0.0, None
  while driven < 15.0:
    t += 0.05
    driven += 3.0 * 0.05
    found = lookup(t, stop_distance - driven) if lookup_at is None or driven >= lookup_at else None
    d = turn.update(t, 'left', 3.0, 0.0, found, nudged=False, lead=lead)
    if d.turning:
      return d, driven
  return d, driven


def test_turn_from_a_stop_at_the_line_starts_when_pulling_away():
  # 2026-11-15: stopped 25-29 m before the side road; the driver steered 3-5 m after moving off
  d, rolled = pull_away(bt.BlinkerTurn(), 29.0)
  assert d.turning and d.reason == 'map: pulling away from the stop'
  assert rolled == pytest.approx(bt.STOP_ROLL_M, abs=0.2) and d.distance_m == pytest.approx(27.0, abs=0.3)
  # the first lookup only arrives once moving (GPS heading): it still counts from the stop
  d, rolled = pull_away(bt.BlinkerTurn(), 25.0, lookup_at=4.0)
  assert d.turning and d.reason == 'map: pulling away from the stop' and rolled == pytest.approx(4.0, abs=0.2)


def test_turn_from_a_queue_or_far_back_keeps_the_rolling_trigger():
  d, rolled = pull_away(bt.BlinkerTurn(), 29.0, lead=True)  # stopped behind a car: a queue, not the line
  assert not d.turning or d.reason == 'map: at the road'
  d, rolled = pull_away(bt.BlinkerTurn(), 45.0)  # stopped well short of the road
  assert not d.turning or d.reason == 'map: at the road'


def test_one_blinker_takes_one_turn():
  # 2026-11-16: an unmapped driveway 50 m on, taken with a nudge; the next mapped road on that side must not be taken too
  turn = bt.BlinkerTurn()
  assert turn.update(0.0, 'left', V, 0.0, lookup(0.0, 100.0), nudged=True).turning
  d = turn.update(1.0, 'left', V, -80.0, lookup(1.0, 100.0), nudged=False)   # heading swung 80 degrees left
  assert d.reason == 'turn done'
  for i in range(1, 60):
    t = 1.0 + i * 0.1
    d = turn.update(t, 'left', V, -80.0, lookup(t, 20.0), nudged=False)
    assert not d.turning, d.reason
  assert d.reason == 'turn done, one turn per blinker'
  # 2026-11-17: the driver steering out of a turn counted as a nudge and started a second one (toward the trees):
  # after a turn, a nudge on the same blinker does nothing
  assert not turn.update(7.0, 'left', V, -80.0, lookup(7.0, 20.0), nudged=True).turning
  turn.update(7.1, None, V, -80.0, None, nudged=False)                               # blinker off: a new blinker
  assert turn.update(7.2, 'left', V, -80.0, lookup(7.2, 5.0), nudged=False).turning


def test_turning_without_the_comma_ends_the_map_search():
  turn = bt.BlinkerTurn()
  assert not turn.update(0.0, 'left', V, 0.0, lookup(0.0, 120.0), nudged=False).turning
  d = turn.update(0.5, 'left', V, -75.0, lookup(0.5, 5.0), nudged=False)   # the driver turned with no nudge seen
  assert not d.turning and d.reason.startswith('turned without the comma')


def test_a_mapped_road_far_past_the_signal_is_not_the_one():
  turn = bt.BlinkerTurn()
  d = turn.update(0.0, 'left', V, 0.0, lookup(0.0, 200.0), nudged=False)
  assert not d.turning and d.reason == 'map: road too far for this blinker, waiting for a nudge'
  # the blinker left on: 180 m later the same road is close, still not taken
  t = 0.0
  while t < 26.0:
    t += 0.1
    d = turn.update(t, 'left', V, 0.0, lookup(t, max(0.0, 200.0 - V * t)), nudged=False)
    assert not d.turning
  assert turn.update(t + 0.1, 'left', V, 0.0, lookup(t + 0.1, 10.0), nudged=True).turning


def test_queue_creep_behind_a_car_does_not_count_against_the_signal():
  turn = bt.BlinkerTurn()
  t = 0.0
  while t < 40.0:   # 40 s creeping at 4 m/s behind a car: 160 m, the road 30 m ahead at the end
    t += 0.1
    d = turn.update(t, 'left', 4.0, 0.0, lookup(t, 190.0 - 4.0 * t), nudged=False, lead=True)
  assert d.reason == 'map: waiting for the road'   # too far at first, in range once the queue has crept up


class _Finder:
  def __init__(self, distance):
    self.distance, self.t = distance, 0.0

  def request(self, *args):
    pass

  def latest(self, side):
    return bt.Lookup(self.t, side, None if self.distance is None else SideRoad(self.distance, 95.0, 'street'), True)


def _approach_case(monkeypatch, turn_case, distance, mph=36.0):
  from types import SimpleNamespace as NS
  from openpilot.starpilot.gps import source
  from openpilot.starpilot.navigation import turn_speed
  from openpilot.starpilot.navigation.intent import TurnIntent
  params, cp, sm = turn_case
  monkeypatch.setattr(bt, 'mode', lambda path=None: 'map')
  gps = NS(latitude=41.6, longitude=-72.9, bearingDeg=170.0, speed=mph * 0.44704)
  monkeypatch.setattr(source, 'select_source', lambda sm, now_ns: (None, (None, gps)))
  written = []
  monkeypatch.setattr(turn_speed, 'write_status', lambda doc, path=None: written.append(doc))
  sm['carState'].vEgo = mph * 0.44704
  sm['carState'].steeringPressed, sm['carState'].steeringTorque = False, 0.0
  owner = TurnIntent(params, cp)
  owner.map_finder = _Finder(distance)
  return owner, sm, written


def _step(owner, sm, desire, k):
  from openpilot.starpilot.navigation.tests.test_signal_guidance import NOW
  owner._turn_status_ns = 0
  owner.map_finder.t = (NOW + k * 200_000_000) / 1e9   # a fresh answer each step
  return owner.select(sm, NOW + k * 200_000_000, desire, supported=True, model_stop=False)


def test_a_turn_signalled_at_speed_slows_early_when_there_is_no_lane_that_way(monkeypatch, turn_case):
  # 2026-11-16: signalled left at 36 mph; the turn logic woke below 20 mph with the road 21 m away
  from openpilot.cereal import log
  owner, sm, written = _approach_case(monkeypatch, turn_case, 110.0)
  owner.no_lane_side = -1
  assert _step(owner, sm, log.Desire.none, 1) == log.Desire.none   # no turn yet above 20 mph
  assert written[-1]['side'] == 'left' and not written[-1]['turning'] and written[-1]['distance_m'] == pytest.approx(110.0, abs=8)
  assert owner.approach_reason == 'slowing for the mapped road'


def test_a_lane_that_way_means_maybe_a_lane_change_so_no_slowing(monkeypatch, turn_case):
  from openpilot.cereal import log
  owner, sm, written = _approach_case(monkeypatch, turn_case, 110.0)
  _step(owner, sm, log.Desire.none, 1)
  assert written[-1]['distance_m'] is None and owner.approach_reason == 'a lane on that side: may be a lane change'


def test_slowing_waits_out_a_lane_change_into_the_turn_lane_then_counts_from_there(monkeypatch, turn_case):
  from openpilot.cereal import log
  owner, sm, written = _approach_case(monkeypatch, turn_case, 140.0)
  _step(owner, sm, log.Desire.laneChangeLeft, 1)
  assert written[-1]['distance_m'] is None and owner.approach_reason == 'lane change under way'
  for k in range(2, 12):
    _step(owner, sm, log.Desire.laneChangeLeft, k)              # 2 s of lane change: about 32 m driven
  _step(owner, sm, log.Desire.none, 12)                          # in the turn lane now
  assert owner.approach_turn_lane and written[-1]['distance_m'] is not None


def test_a_far_road_or_no_road_does_not_slow(monkeypatch, turn_case):
  from openpilot.cereal import log
  owner, sm, written = _approach_case(monkeypatch, turn_case, 220.0)
  owner.no_lane_side = -1
  _step(owner, sm, log.Desire.none, 1)
  assert written[-1]['distance_m'] is None and owner.approach_reason == 'mapped road too far for this blinker'
  owner, sm, written = _approach_case(monkeypatch, turn_case, None)
  owner.no_lane_side = -1
  _step(owner, sm, log.Desire.none, 1)
  assert written[-1]['distance_m'] is None and owner.approach_reason == 'no mapped road on that side'


def test_above_the_approach_speed_nothing_is_planned(monkeypatch, turn_case):
  from openpilot.cereal import log
  owner, sm, written = _approach_case(monkeypatch, turn_case, 110.0, mph=55.0)
  owner.no_lane_side = -1
  _step(owner, sm, log.Desire.none, 1)
  assert written == []


def test_a_stale_map_answer_does_not_slow(monkeypatch, turn_case):
  from openpilot.cereal import log
  from openpilot.starpilot.navigation.tests.test_signal_guidance import NOW
  owner, sm, written = _approach_case(monkeypatch, turn_case, 110.0)
  owner.no_lane_side = -1
  owner._turn_status_ns = 0
  owner.map_finder.t = NOW / 1e9 - 10.0   # ten seconds old
  owner.select(sm, NOW, log.Desire.none, supported=True, model_stop=False)
  assert written[-1]['distance_m'] is None and owner.approach_reason == 'no mapped road on that side'


def test_steering_a_turn_by_hand_is_not_a_nudge():
  # the wheel already well into a turn: the driver is turning, not asking the comma to
  assert bt.nudged_toward('left', True, 120.0, 10.0)
  assert not bt.nudged_toward('left', True, 120.0, 72.0)
  assert not bt.nudged_toward('right', True, -120.0, -60.0)
  assert bt.nudged_toward('left', True, 120.0)        # callers without the angle keep the old rule


def test_turning_without_the_comma_takes_no_turn_on_the_same_blinker():
  turn = bt.BlinkerTurn()
  turn.update(0.0, 'left', V, 0.0, lookup(0.0, 120.0), nudged=False)
  turn.update(0.5, 'left', V, -75.0, lookup(0.5, 5.0), nudged=False)    # the driver turned by hand
  d = turn.update(1.0, 'left', V, -75.0, lookup(1.0, 5.0), nudged=True)
  assert not d.turning and d.reason.endswith('one turn per blinker')


def test_automatic_turns_off_steers_no_turn_but_the_shadow_log_still_runs(monkeypatch, turn_case):
  from openpilot.cereal import log
  from openpilot.starpilot.diagnostics.features import turn_decision
  from openpilot.starpilot.navigation.intent import TurnIntent
  from openpilot.starpilot.navigation.tests.test_signal_guidance import select
  params, cp, sm = turn_case
  params.put_bool('AutomaticTurnInitiation', False, block=True)   # upstream's opt-in (2026-11-20), default off
  monkeypatch.setattr(bt, 'mode', lambda path=None: 'shadow')
  sm['carState'].steeringPressed, sm['carState'].steeringTorque = False, 0.0
  owner = TurnIntent(params, cp)
  assert select(owner, sm) == log.Desire.none and owner.blocked_by == 'automatic turns off'
  assert turn_decision(owner, log.Desire.none)['timed'] == 'map: looking up the road, waiting for a nudge'


def test_above_the_cutoff_it_only_says_where_the_map_would_have_turned():
  # 2026-12-02: for the scorecard. Nothing turns and no distance is passed on (the turn speed must not slow for it).
  from openpilot.starpilot.navigation.blinker_turns import FAST_TURN_REASON, BlinkerTurn, Lookup
  from openpilot.starpilot.navigation.side_road import SideRoad
  v = 11.0                                          # 25 mph
  turn = BlinkerTurn()
  far = turn.update(10.0, 'left', v, 70.0, Lookup(10.0, 'left', SideRoad(120.0, 90.0, 'street'), True), False)
  assert (far.turning, far.reason, far.distance_m) == (False, 'above turn speed', None)
  near = turn.update(10.05, 'left', v, 70.0, Lookup(10.05, 'left', SideRoad(30.0, 90.0, 'street'), True), False)
  assert (near.turning, near.reason, near.distance_m) == (False, FAST_TURN_REASON, None)
  fast = BlinkerTurn().update(10.0, 'left', 16.0, 70.0, Lookup(10.0, 'left', SideRoad(30.0, 90.0, 'street'), True), False)
  assert fast.reason == 'above turn speed'          # 36 mph: an exit or a lane change, not a turn
  none = BlinkerTurn().update(10.0, 'left', v, 70.0, Lookup(10.0, 'left', None, True), False)
  assert none.reason == 'above turn speed'


# ---- 2026-12-02: the rest of the 2026-11-17 review's turn findings ----
def test_a_turn_from_a_stop_ends_by_how_far_the_car_has_turned():
  # no GPS heading at the stop and none usable for the first metres: the turn used to stay "turning" until the
  # blinker went off
  import math
  turn = bt.BlinkerTurn()
  assert turn.update(0.0, 'left', 3.0, None, lookup(0.0, 4.0), False).turning
  rate = math.radians(30.0)            # 30 degrees a second
  got = None
  for i in range(1, 60):
    got = turn.update(i * 0.05, 'left', 3.0, None, lookup(0.0, 4.0), False, yaw_rate=rate)
    if not got.turning:
      break
  assert got.reason == 'turn done' and 2.2 < i * 0.05 < 2.6      # 70 degrees at 30 a second
  assert turn.update(3.5, 'left', 3.0, None, lookup(3.5, 30.0), False, yaw_rate=0.0).reason == 'turn done, one turn per blinker'


def test_a_shallow_mapped_turn_is_done_after_most_of_its_angle():
  import math
  turn = bt.BlinkerTurn()
  fork = bt.Lookup(0.0, 'left', SideRoad(4.0, 40.0, 'street'), True)   # a 40 degree fork never reaches 70
  assert turn.update(0.0, 'left', 5.0, 10.0, fork, False).turning
  for i in range(1, 40):
    got = turn.update(i * 0.05, 'left', 5.0, None, fork, False, yaw_rate=math.radians(20.0))
    if not got.turning:
      break
  assert got.reason == 'turn done' and 1.4 < i * 0.05 < 1.7          # at 30 degrees (the angle less 20, at least 30)


def test_turning_by_hand_counts_from_the_yaw_rate_too():
  import math
  turn = bt.BlinkerTurn()
  for i in range(60):
    got = turn.update(i * 0.05, 'left', 4.0, None, lookup(i * 0.05, None), False, yaw_rate=math.radians(40.0))
  assert got.reason == 'turned without the comma, one turn per blinker'


def test_the_signal_reaches_further_at_speed():
  assert bt.signal_limit(5.0) == bt.SIGNAL_AHEAD_M and bt.signal_limit(None) == bt.SIGNAL_AHEAD_M
  assert bt.signal_limit(25.0) == pytest.approx(200.0)                # 8 s at 56 mph
  turn = bt.BlinkerTurn()
  turn.update(0.0, 'left', 25.0, 0.0, None, False)                    # the blinker comes on at 56 mph
  got = turn.update(0.05, 'left', 5.0, 0.0, lookup(0.05, 180.0), False)
  assert got.reason == 'map: waiting for the road'                    # 180 m ahead: within reach at that speed
  slow = bt.BlinkerTurn()
  slow.update(0.0, 'left', 5.0, 0.0, None, False)
  assert 'too far' in slow.update(0.05, 'left', 5.0, 0.0, lookup(0.05, 180.0), False).reason


def test_an_old_gps_fix_shortens_the_distance(tmp_path):
  import json
  now = [100.0]
  finder = bt.MapTurnFinder(clock=lambda: now[0], remote=True, request_path=tmp_path / 'req.json', result_path=tmp_path / 'res.json')
  finder.request(41.0, -72.0, 90.0, 'left', age_s=2.0, speed=9.0)       # the fix is 2 s old at 20 mph: 18 m on
  t = json.loads((tmp_path / 'req.json').read_text())['t']
  (tmp_path / 'res.json').write_text(json.dumps(bt.lookup_to_doc(bt.Lookup(t, 'left', SideRoad(50.0, 90.0, 'street'), True))))
  now[0] += 0.3
  assert finder.latest('left').road.distance_m == pytest.approx(32.0)
  fresh = bt.MapTurnFinder(clock=lambda: now[0], remote=True, request_path=tmp_path / 'req2.json', result_path=tmp_path / 'res2.json')
  fresh.request(41.0, -72.0, 90.0, 'left')
  t = json.loads((tmp_path / 'req2.json').read_text())['t']
  (tmp_path / 'res2.json').write_text(json.dumps(bt.lookup_to_doc(bt.Lookup(t, 'left', SideRoad(50.0, 90.0, 'street'), True))))
  now[0] += 0.3
  assert fresh.latest('left').road.distance_m == pytest.approx(50.0)


def test_map_mode_keeps_the_turn_state_and_status_while_a_gate_holds_the_steering(monkeypatch, turn_case):
  # findings 18 and 27: a blind spot (or a stop) used to end the status, so the speed ceiling lifted mid-turn
  from openpilot.cereal import log
  from openpilot.starpilot.navigation import turn_speed
  from openpilot.starpilot.navigation.intent import TurnIntent
  from openpilot.starpilot.navigation.tests.test_signal_guidance import select
  params, cp, sm = turn_case
  monkeypatch.setattr(bt, 'mode', lambda path=None: 'map')
  written = []
  monkeypatch.setattr(turn_speed, 'write_status', lambda doc: written.append(doc))
  sm['carState'].steeringPressed, sm['carState'].steeringTorque = True, 90.0     # a nudge: the turn starts
  owner = TurnIntent(params, cp)
  assert select(owner, sm) == log.Desire.turnLeft and written[-1]['turning'] is True
  sm['carState'].leftBlindspot = True
  owner._turn_status_ns = 0
  assert select(owner, sm) == log.Desire.none                                  # the steering request is held back...
  assert owner.blinker_turn.turning and written[-1]['turning'] is True          # ...the turn and its speed ceiling are not
  sm['carState'].leftBlindspot = False
  assert select(owner, sm) == log.Desire.turnLeft
