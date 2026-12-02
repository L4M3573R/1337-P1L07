"""Scorecard: the drive review, the turn timing grades and the curve tally, on made-up messages."""
import json
import math
import os
import sys
import types
from types import SimpleNamespace as NS

sys.modules.setdefault('logs', types.SimpleNamespace(events=None, feature_event=None))   # no capnp needed here
os.environ.setdefault('SCORECARD_DATA', '/tmp/scorecard-test-unused')
import brakes
import curves
import service
import turns
from review import Review


def ev(which, t_s, **fields):
  return NS(which=lambda: which, logMonoTime=int(t_s * 1e9), **{which: NS(**fields)} if which != 'logMessage' else {'logMessage': fields['text']})


def car(t, v=10.0, left=False, right=False, angle=0.0, yaw=0.0, pressed=False, brake=False, gas=False, accel=0.0):
  return ev('carState', t, vEgo=v, brakePressed=brake, gasPressed=gas, steerFaultTemporary=False, steerFaultPermanent=False,
            leftBlinker=left, rightBlinker=right, steeringAngleDeg=angle, yawRate=yaw, steeringPressed=pressed, aEgo=accel)


def intent(t, **msg):
  return ev('logMessage', t, text=json.dumps({'msg': {'event': 'starpilot_feature', 'feature': 'turn_intent', **msg}}))


def left_turn(start, stock_at=None, timed_at=None, v=5.0, timed='map: at the road'):
  """Blinker at start, the wheel passes 45 degrees 6 s later, 90 degrees of heading by 10 s, blinker off at 12 s."""
  out = []
  for i in range(240):
    t = start + i * 0.05
    into = i * 0.05
    angle = 0.0 if into < 5 else min(200.0, (into - 5) * 45.0)
    yaw = math.radians(90 / 5) if 5 <= into < 10 else 0.0
    out.append(car(t, v=v, left=True, angle=angle, yaw=yaw))
    if stock_at is not None and abs(into - stock_at) < 0.025:
      out.append(intent(t, desire=1, timed='', timed_turning=False))
    if timed_at is not None and abs(into - timed_at) < 0.025:
      out.append(intent(t, desire=1 if stock_at is not None and stock_at <= timed_at else 0, timed=timed, timed_turning=True, timed_start_m=12))
  out.append(car(start + 12.0, v=v))
  return out


def graded(events):
  t = turns.Turns()
  for e in events:
    t.add(e)
  return t.finish()


def test_a_turn_started_at_the_blinker_is_early_and_one_timed_to_the_road_is_good():
  got = graded(left_turn(100.0, stock_at=0.1, timed_at=4.5))
  assert len(got) == 1
  assert (got[0]['stock'], got[0]['timed']) == ('early', 'good')
  assert got[0]['timed_by'] == 'map: at the road' and got[0]['timed_start_m'] == 12
  assert 5.5 < got[0]["stock_lead_s"] < 6.1 and 1.1 < got[0]["timed_lead_s"] < 1.7


def test_late_and_never():
  got = graded(left_turn(100.0, stock_at=7.0))
  assert (got[0]['stock'], got[0]['timed']) == ('late', 'none')


def test_a_blinker_without_a_turn_is_not_a_turn():
  events = [car(i * 0.05, left=True) for i in range(200)] + [car(10.0)]
  assert graded(events) == []


def test_a_decision_from_the_blinker_before_does_not_count():
  events = [intent(50.0, desire=1, timed='nudge', timed_turning=True)] + left_turn(100.0)
  got = graded(events)
  assert (got[0]['stock'], got[0]['timed']) == ('none', 'none')


def test_fast_turns_are_kept_apart():
  got = graded(left_turn(100.0, v=11.0))
  assert got[0]['above_cutoff'] is True
  s = turns.summarize(got + graded(left_turn(100.0, stock_at=0.1, timed_at=4.5)))
  assert (s['turns'], s['fast_turns']) == (1, 1) and s['stock']['early'] == 1 and s['timed']['good'] == 1


def curve(t, verdict, seen=True, slowed=False):
  return ev('logMessage', t, text=json.dumps({'msg': {'event': 'starpilot_feature', 'feature': 'curve_map', 'verdict': verdict,
                                                      'map_seen': seen, 'would_have_slowed': slowed}}))


def test_the_curve_tally():
  c = curves.Curves()
  for e in [curve(1, 'too fast', slowed=True), curve(2, 'manual', seen=False), curve(3, 'struggled'), curve(4, 'confirmed'),
            curve(5, 'too slow', slowed=True), curve(6, 'turn', slowed=True), ev('logMessage', 7, text='"curve_map" not json')]:
    c.add(e)
  s = curves.summarize(c.finish())
  by = s.pop('by_verdict')
  assert s == {'needed': 2, 'needed_slowed': 1, 'needed_not_on_map': 0, 'manual': 1, 'manual_slowed': 0,
               'fine': 2, 'fine_slowed': 1, 'turns_skipped': 1}
  assert by['too fast'] == [1, 1] and by['turn'] == [1, 1] and by['struggled'] == [1, 0]


def test_the_verdicts_need_enough_and_a_clear_result():
  few = {'turns': 5, 'fast_turns': 0, 'stock': {'good': 1, 'early': 4, 'late': 0, 'none': 0}, 'timed': {'good': 5, 'early': 0, 'late': 0, 'none': 0}}
  assert service.turn_verdict(few).startswith('collecting')
  many = {'turns': 40, 'fast_turns': 0, 'stock': {'good': 10, 'early': 28, 'late': 2, 'none': 0}, 'timed': {'good': 30, 'early': 4, 'late': 2, 'none': 4}}
  assert service.turn_verdict(many).startswith('READY')
  close = {**many, 'timed': {'good': 12, 'early': 20, 'late': 4, 'none': 4}}
  assert service.turn_verdict(close).startswith('not ready')
  assert service.curve_verdict({'needed': 10, 'needed_slowed': 9, 'fine': 50, 'fine_slowed': 0}).startswith('collecting')
  assert service.curve_verdict({'needed': 66, 'needed_slowed': 14, 'fine': 308, 'fine_slowed': 59}).startswith('not ready: it misses')
  assert service.curve_verdict({'needed': 66, 'needed_slowed': 60, 'fine': 308, 'fine_slowed': 59}).startswith('not ready: it slows')
  assert service.curve_verdict({'needed': 66, 'needed_slowed': 60, 'fine': 308, 'fine_slowed': 9}).startswith('READY')


def test_the_review_reads_like_the_live_watch():
  rv = Review()
  sd = lambda t, enabled, a1='': ev('selfdriveState', t, enabled=enabled, alertText1=a1, alertText2='', alertStatus='normal')  # noqa: E731
  beats = [x / 100 for x in range(0, 100)] + [1.0, 1.06] + [x / 100 for x in range(107, 200)]   # one 60 ms gap
  feed = [ev('clocks', 0.0, wallTimeNanos=int(1.8e18)), car(0.0, v=20.0), sd(0.0, False)] + [sd(t, True) for t in beats[1:]] + \
         [car(1.0, v=20.0), car(2.0, v=20.0, brake=True), sd(2.0, False, 'Brake'),
          ev('aolAxisState', 2.5, lateralActive=True, faultReason='none'), ev('aolAxisState', 3.0, lateralActive=False, faultReason='availabilityPause'),
          ev('managerState', 3.0, processes=[NS(name='plannerd', shouldBeRunning=True, running=True)]),
          ev('managerState', 4.0, processes=[NS(name='plannerd', shouldBeRunning=True, running=False)]), car(4.0, v=20.0)]
  for e in feed:
    rv.add(e)
  text = '\n'.join(rv.lines())
  for want in ('ENGAGED at 45 mph', 'STALL selfdrived 60.0 ms', 'DISENGAGED (brake) at 45 mph', 'ALERT "Brake"',
               'AOL OFF (availabilityPause)', 'PROCESS DOWN plannerd'):
    assert want in text, (want, text)
  s = rv.summary()
  assert s['disengagements'] == 1 and s['stalls'] == 1 and 0.015 < s["miles"] < 0.02


def test_the_scorecard_adds_drives_up(tmp_path):
  now = 1.8e9
  doc = {'version': service.VERSION, 'segments': 3, 'summary': {'start': now - 86400, 'minutes': 20, 'miles': 9.0, 'engaged_share': 0.9,
         'aol_share': 0.95, 'disengagements': 1, 'stalls': 0, 'worst_stall_ms': 0, 'events': 4},
         'turns': graded(left_turn(100.0, stock_at=0.1, timed_at=4.5)), 'curves': [{'t': 1, 'verdict': 'too fast', 'map_seen': True, 'would_have_slowed': True}]}
  old = {**doc, 'summary': {**doc['summary'], 'start': now - 90 * 86400}}
  text = service.scorecard({'r1': doc, 'r0': old}, now=now)
  assert 'drives read: 2 (1 in the last 30 days)' in text
  assert 'collecting: 1 of 30 turns' in text and 'collecting: 2 of 30 turns' in text
  assert 'the map plan slowed for 1 of 1 (100 %)' in text and 'the driver slowed by hand' in text


def braking(start, v0=30.0, decel=-2.5, seconds=2.0, then_stop=False, lead=None, yaw=0.0, brake=False, long_active=True):
  out = [ev('carControl', start, longActive=long_active)]
  if lead is not None:
    out.append(ev('radarState', start, leadOne=NS(present=True, dRel=lead[0], vRel=lead[1])))
  else:
    out.append(ev('radarState', start, leadOne=NS(present=False, dRel=0.0, vRel=0.0)))
  v = v0
  for i in range(int((seconds + 22) * 20)):
    t = start + i * 0.05
    a = decel if i * 0.05 < seconds else (-2.5 if then_stop and v > 0.5 else 0.0)
    v = max(v + a * 0.05, 0.0)
    out.append(car(t, v=v, accel=a, yaw=yaw, brake=brake))
  return out


def braked(events):
  b = brakes.Brakes()
  for e in events:
    b.add(e)
  return b.finish()


def test_braking_with_nothing_to_explain_it_is_listed():
  got = braked(braking(100.0))
  assert len(got) == 1 and got[0]['unexplained'] and 64 < got[0]['mph'] < 68 and not got[0]['stopped']


def test_a_lead_a_stop_or_a_curve_explains_braking():
  assert braked(braking(100.0, lead=(40.0, -3.0)))[0]['unexplained'] is False       # closing on a car
  assert braked(braking(100.0, v0=15.0, then_stop=True))[0]['stopped'] is True        # a red light: the car stops
  assert braked(braking(100.0, yaw=0.08))[0]['curve'] is True                         # 2.4 m/s2 sideways: a bend
  far = braked(braking(100.0, lead=(140.0, 0.5)))[0]
  assert far['lead'] is False and far['unexplained'] is True                          # a car far ahead pulling away explains nothing


def test_the_drivers_own_braking_and_gentle_braking_do_not_count():
  assert braked(braking(100.0, brake=True)) == []
  assert braked(braking(100.0, long_active=False)) == []
  assert braked(braking(100.0, decel=-1.2)) == []
  assert braked(braking(100.0, seconds=0.3)) == []                                    # a blip


def test_the_summary_sorts_them():
  rows = braked(braking(100.0)) + braked(braking(200.0, lead=(30.0, -2.0))) + braked(braking(300.0, v0=15.0, then_stop=True))
  turn = {**rows[0], 'mph': 22.0, 'blinker': True}                 # slowing for a turn
  green = {**rows[0], 'mph': 35.0, 'force_stop': True}             # a Force Stop that let go: the light turned green
  lane = {**rows[0], 'mph': 70.0, 'blinker': True}                 # 2026-11-25: a blinker at speed explains nothing
  assert [brakes.kind(r) for r in (turn, green, lane)] == ['for_a_turn', 'stop_let_go', 'unexplained']
  assert brakes.summarize(rows + [turn, green, lane]) == {
    'hard_brakes': 6, 'behind_a_lead': 1, 'to_a_stop': 1, 'into_a_curve': 0, 'for_a_turn': 1, 'stop_let_go': 1,
    'unexplained': 2, 'unexplained_over_45': 2}
