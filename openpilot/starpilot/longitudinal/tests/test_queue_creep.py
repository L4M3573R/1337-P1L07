"""Rolling up behind a queue car that moved forward while a stop is held, and the closer standing gap (2026-11-30)."""
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from openpilot.starpilot.longitudinal import standing_gap
from openpilot.starpilot.longitudinal.queue_creep import DONE_OVER_M, HOP_MAX_M, MAX_SPEED_MPS, START_ACCEL, Frame, QueueCreep, apply

STEP = 0.05
STEP_NS = 50_000_000
GAP = standing_gap.STAND_GAP_M
RECORDED = Path(__file__).parent / 'data' / 'queue_hop_00000103_7.json'


def frame(i, **kw):
  base = dict(now_ns=1_000_000_000 + i * STEP_NS, hold=True, v_ego=0.0, standstill=True, drive_gear=True, pedal=False,
              engaged=True, lead_present=True, lead_radar=True, lead_prob=0.99, lead_m=GAP, lead_mps=0.0,
              lead_lateral_m=0.0, stand_gap_m=GAP)
  base.update(kw)
  return Frame(**base)


def simulate(lead_at, seconds, **kw):
  """A simple car: speed follows the commanded acceleration, a held stop brakes at 1 m/s2.
  lead_at(t) -> (meters ahead of where we first stood, m/s[, sideways m])."""
  creep, x, v, trace = QueueCreep(), 0.0, 0.0, []
  for i in range(int(seconds / STEP)):
    lead_x, lead_v, *side = lead_at(i * STEP)
    a = creep.update(frame(i, v_ego=v, standstill=v < 0.01, lead_m=lead_x - x, lead_mps=lead_v,
                           lead_lateral_m=side[0] if side else 0.0, **kw))
    v = max(0.0, v + (a if a is not None else -1.0) * STEP)
    x += v * STEP
    trace.append((i * STEP, lead_x - x, v, a, x))
  return trace, creep


def hop(start, length, at=1.0, speed=1.0):
  """A lead standing `start` ahead that moves `length` forward from t=`at` and stands again."""
  def lead(t):
    moved = min(length, max(0.0, (t - at) * speed))
    return start + moved, speed if 0.0 < moved < length else 0.0
  return lead


def test_only_the_elantra_stands_closer_and_cruise_following_is_untouched():
  elantra, other = SimpleNamespace(carFingerprint='HYUNDAI_ELANTRA_HEV_2024'), SimpleNamespace(carFingerprint='HONDA_CIVIC')
  assert standing_gap.stand_gap_m(elantra) == 3.5 and standing_gap.closer_gap_m(elantra) == 2.5
  assert standing_gap.stand_gap_m(other) == 6.0 and standing_gap.closer_gap_m(other) == 0.0
  shift = standing_gap.obstacle_shift(2.5, np.array([0.0, 7.5, 15.0, 30.0]))
  assert np.allclose(shift, [2.5, 1.25, 0.0, 0.0])
  # a lead that starts to roll never looks closer than it did standing: distance gained beats the fading shift
  speeds = np.linspace(0.0, 15.0, 61)
  travelled = speeds ** 2 / (2 * 2.0)   # a lead pulling away at 2 m/s2
  assert np.all(np.diff(travelled + standing_gap.obstacle_shift(2.5, speeds)) >= -0.03)


def test_standing_at_the_gap_does_nothing():
  creep = QueueCreep()
  assert all(creep.update(frame(i, lead_m=GAP + 0.6)) is None for i in range(100))
  assert creep.reason == 'at the standing gap'


def test_the_bookmarked_stop_we_close_the_first_gap_then_follow_the_lead_to_its_new_resting_place():
  # drive 00000103 seg 7, 2026-11-30 12:39:50: the car sat 8.6 m back while the lead moved up 9.8 m and stopped (18.4 m gap)
  rows = json.loads(RECORDED.read_text())
  def lead(t):
    row = rows[min(int(t / STEP), len(rows) - 1)]
    return row[1], row[2] if t < rows[-1][0] else 0.0, row[3]
  trace, creep = simulate(lead, 30)
  assert trace[-1][2] == 0.0 and GAP - 0.2 <= trace[-1][1] <= GAP + DONE_OVER_M + 0.05   # standing 3.5 m behind it
  assert trace[-1][4] > 14.0                                                             # we moved up 14+ m instead of 0
  assert min(gap for _, gap, *_ in trace) >= GAP - 0.2 and max(v for _, _, v, *_ in trace) <= MAX_SPEED_MPS + 1e-6
  first_move = next(t for t, _, v, *_ in trace if v > 0.05)
  assert first_move < 2.5                                   # the 8.6 m first gap is closed without waiting for the lead (after the 1.5 s the lead must have stood)
  at_seven = next(row for row in trace if row[0] >= 7.0)
  assert at_seven[1] < 15.0                                 # recorded: 18.4 m at the moment the driver took over


def test_lead_rolls_forward_two_meters_and_we_roll_up_behind_it():
  trace, _ = simulate(hop(GAP, 2.0), 20)
  assert trace[-1][2] == 0.0 and GAP - 0.2 <= trace[-1][1] <= GAP + DONE_OVER_M + 0.05
  assert min(gap for _, gap, *_ in trace) >= GAP - 0.2
  started = next(t for t, _, v, *_ in trace if v > 0.05)
  assert started >= 3.0                                     # only once the lead stands again: a moving lead does not pull us


def test_a_lead_that_drives_away_from_the_line_does_not_pull_us_forward():
  # standing at the gap behind the first car: it leaves (right on red, or a green the hold has not released yet)
  trace, creep = simulate(lambda t: (GAP + max(0.0, t - 1.0) ** 2, 2.0 * max(0.0, t - 1.0)), 8)
  assert all(v == 0.0 for _, _, v, *_ in trace) and trace[-1][4] == 0.0
  # and the same from a larger first gap: we close up to where it stood, not further
  trace, _ = simulate(lambda t: (GAP + 4.0 + max(0.0, t - 3.0) ** 2, 2.0 * max(0.0, t - 3.0)), 20)
  assert 3.4 <= trace[-1][4] <= 4.0 + 0.2 and trace[-1][2] == 0.0


def test_a_lead_that_jumps_too_far_is_not_followed_for_the_rest_of_the_stop():
  trace, creep = simulate(hop(GAP, HOP_MAX_M + 2.0, speed=4.0), 20)
  assert trace[-1][4] == 0.0 and creep.reason == 'lead moved too far to follow' and creep.refused
  # a later short move of that lead is not followed either
  far = hop(GAP, HOP_MAX_M + 2.0, speed=4.0)
  trace, creep = simulate(lambda t: far(t) if t < 10 else (far(10)[0] + min(2.0, t - 10), 1.0 if t < 12 else 0.0), 25)
  assert trace[-1][4] == 0.0
  # a new stop (the hold ended) starts fresh
  assert creep.update(frame(10_000, hold=False)) is None and creep.refused is False


def test_a_half_second_blip_does_not_move_the_car():
  creep = QueueCreep()
  out = [creep.update(frame(i, lead_m=GAP + (2.0 if 10 <= i < 18 else 0.0))) for i in range(60)]
  assert all(a is None for a in out)


def test_lead_coming_back_toward_us_brings_us_to_rest_behind_it():
  trace, _ = simulate(lambda t: (GAP + (3.0 if 1.0 <= t < 4.0 else 1.5 if t >= 4.0 else 0.0), 0.0), 20)
  assert trace[-1][2] == 0.0 and trace[-1][1] >= GAP - 0.5


def test_not_for_a_vision_lead_an_unsure_lead_the_driver_or_without_a_hold():
  for kw, reason in ((dict(lead_radar=False), 'no confirmed radar lead'), (dict(lead_prob=0.8), 'no confirmed radar lead'),
                     (dict(lead_lateral_m=3.0), 'no confirmed radar lead'), (dict(lead_present=False), 'no confirmed radar lead'),
                     (dict(pedal=True), 'driver or not engaged'), (dict(hold=False), 'no hold'),
                     (dict(drive_gear=False), 'driver or not engaged'), (dict(engaged=False), 'driver or not engaged'),
                     (dict(lead_m=30.0), 'lead moved too far to follow')):
    creep = QueueCreep()
    assert all(creep.update(frame(i, lead_m=kw.get('lead_m', GAP + 3.0), **{k: v for k, v in kw.items() if k != 'lead_m'})) is None
               for i in range(40)), kw
    assert creep.reason == reason


def test_the_radar_side_jump_seen_in_the_recording_does_not_stop_a_roll_up():
  # recorded: +0.9 .. +1.8 m, then -1.0 m, for a car straight ahead
  trace, _ = simulate(lambda t: (GAP + 4.0, 0.0, 1.8 if t < 3 else -1.0), 15)
  assert trace[-1][4] > 3.4


def test_stale_samples_start_over_and_bad_numbers_are_refused():
  creep = QueueCreep()
  for i in range(34):
    creep.update(frame(i, lead_m=GAP + 3.0))
  assert creep.active
  assert creep.update(frame(62, lead_m=GAP + 3.0)) is None and not creep.active   # a 1.4 s gap in the samples
  assert QueueCreep().update(frame(0, lead_m=float('nan'))) is None


def live(i, *, lead_m, should_stop=True, reason='light', force_reason='unclassified', sign_confirmed=False, v=0.0):
  from opendbc.car import structs
  car = SimpleNamespace(vEgo=v, standstill=v < 0.01, gearShifter=structs.CarState.GearShifter.drive, gasPressed=False,
                        brakePressed=False, canValid=True, canTimeout=False, doorOpen=False, seatbeltUnlatched=False, accFaulted=False)
  lead = SimpleNamespace(present=True, radar=True, radarTrackId=7, modelProb=0.99, dRel=lead_m, vLead=0.0, yRel=0.1)
  sm = {'carState': car, 'carControl': SimpleNamespace(enabled=True, longActive=True),
        'selfdriveState': SimpleNamespace(enabled=True), 'radarState': SimpleNamespace(leadOne=lead)}
  planner = SimpleNamespace(output_should_stop=should_stop, output_a_target=-0.5,
                            force_stop_plan=SimpleNamespace(forcing=True, should_stop=True))
  force_stop = SimpleNamespace(standstill_reason=force_reason, sign_confirmed=sign_confirmed)
  return sm, planner, SimpleNamespace(standstill_reason=reason), force_stop, 1_000_000_000 + i * STEP_NS


def test_the_planner_hook_rolls_up_under_a_light_hold_and_an_enhanced_stop_but_never_at_a_sign_or_a_manual_hold():
  cases = ((dict(), True), (dict(force_reason=None), True), (dict(force_reason='sign'), False), (dict(sign_confirmed=True), False),
           (dict(force_reason='manual'), False), (dict(reason='sign'), False), (dict(should_stop=False), False))
  for kw, rolls in cases:
    creep, rolled = QueueCreep(), False
    for i in range(40):
      sm, planner, detector, force_stop, now = live(i, lead_m=GAP + 2.5, **kw)
      if apply(creep, sm, None, planner, detector, now_ns=now, stand_gap=GAP, force_stop=force_stop):
        rolled = True
        assert planner.output_should_stop is False and 0 < planner.output_a_target <= 0.5
      elif kw.get('should_stop', True):
        assert planner.output_should_stop is True and planner.output_a_target == -0.5   # the hold is untouched
    assert rolled is rolls, kw
  # a message that is missing a field changes nothing
  creep = QueueCreep()
  sm, planner, detector, force_stop, now = live(0, lead_m=GAP + 2.5)
  del sm['radarState']
  assert apply(creep, sm, None, planner, detector, now_ns=now, stand_gap=GAP, force_stop=force_stop) is False
  assert planner.output_should_stop is True


def test_a_speed_reading_a_hair_under_zero_is_standing_still_not_moving():
  # 2026-12-02 17:03: standing behind a stopped car the speed read -0.0x; that counted as "moving" and forgot where
  # the lead stood twice a second, so the state flipped for the whole stop and a roll-up could not have started
  creep = QueueCreep()
  reasons = []
  for i in range(40):
    creep.update(frame(i, v_ego=-0.02 if i % 2 else 0.0, lead_m=2.2, lead_mps=0.0))
    reasons.append(creep.reason)
  assert set(reasons[2:]) == {'at the standing gap'} and creep.rest_m == 2.2
  creep.update(frame(41, v_ego=-0.5, lead_m=2.2, lead_mps=0.0))        # really rolling backwards: that is moving
  assert creep.reason == 'moving' and creep.rest_m is None


def recorded(name):
  rows = json.loads((RECORDED.parent / name).read_text())
  def lead(t):
    row = rows[min(int(t / STEP), len(rows) - 1)]
    return row[1], row[2], row[3]
  return lead, rows[-1][0]


def test_the_two_bookmarked_creeping_leads_are_followed_a_few_meters():
  # 2026-12-02 17:14:53 and 17:20:06 (drive 0000010d seg 18 and 23): the car ahead eased forward for seconds without
  # standing again; we sat still both times until the driver pressed the gas ("didn't move forward", "didn't pull up")
  from openpilot.starpilot.longitudinal.queue_creep import FOLLOW_HEADWAY_S, FOLLOW_MAX_M
  for name in ('queue_creep_0000010d_18.json', 'queue_creep_0000010d_23.json'):
    lead, seconds = recorded(name)
    trace, creep = simulate(lead, seconds)
    moved = trace[-1][4]
    assert 2.5 <= moved <= FOLLOW_MAX_M + 0.3, (name, moved)                       # we go with it, and only so far
    assert max(v for _, _, v, *_ in trace) <= MAX_SPEED_MPS + 1e-6
    assert min(gap for _, gap, *_ in trace) >= GAP - 0.2, name                     # never nearer than the standing gap


def test_a_creeping_lead_is_followed_with_room_and_not_past_the_limit():
  from openpilot.starpilot.longitudinal.queue_creep import FOLLOW_MAX_M
  # it creeps at 2 mph for 20 s (18 m) and never stands: we go 5 m with it and wait there
  trace, creep = simulate(lambda t: (GAP + 0.9 * max(t - 2.0, 0.0), 0.9 if t >= 2.0 else 0.0), 22)
  assert FOLLOW_MAX_M - 0.5 <= trace[-1][4] <= FOLLOW_MAX_M + 0.3 and trace[-1][2] == 0.0
  assert min(gap for _, gap, v, *_ in trace if v > 0.05) >= GAP + 0.5               # while rolling: further back than behind a standing car
  # once it stands again in the new place, the rest of the way is rolled up as before
  trace, creep = simulate(lambda t: (GAP + min(0.9 * max(t - 2.0, 0.0), 9.0), 0.9 if 2.0 <= t < 12.0 else 0.0), 40)
  assert GAP - 0.2 <= trace[-1][1] <= GAP + DONE_OVER_M + 0.05 and trace[-1][4] > 8.5


def test_a_lead_that_drives_off_is_not_followed():
  # from the line on green (or through a red light): faster than a creep within two seconds
  trace, creep = simulate(lambda t: (GAP + 0.75 * max(t - 2.0, 0.0) ** 2, 1.5 * max(t - 2.0, 0.0)), 12)
  assert trace[-1][4] < 2.0 and trace[-1][2] == 0.0      # at most the first meter or two of its creep, then we hold


def test_the_bookmarked_queue_cars_of_2026_12_03_are_followed_all_the_way():
  # 17:22:22 and 17:25:08 (drive 00000112 seg 22 and 25): the car ahead crept off at 3-6 mph for 14 and 22 m, slowing
  # down again on the way; we went 5 m with it and sat 14-15 m back until the driver pressed the gas ("didn't move
  # for the car that crept up")
  from openpilot.starpilot.longitudinal.queue_creep import FOLLOW_MAX_M
  for name in ('queue_creep_00000112_22.json', 'queue_creep_00000112_25.json'):
    recording, seconds = recorded(name)
    end_x = recording(seconds)[0]
    def lead(t):   # the recording ends at the bookmark, the lead still creeping: then it stands where it got to
      return recording(t) if t < seconds else (end_x, 0.0, 0.0)
    trace, creep = simulate(lead, seconds + 20.0)
    assert creep.queue, name
    at_bookmark = next(row for row in trace if row[0] >= seconds - STEP)
    assert at_bookmark[2] > 1.0, (name, at_bookmark)                             # still going with it, not standing
    moved, gap = trace[-1][4], trace[-1][1]
    assert moved > FOLLOW_MAX_M + 8.0 and gap <= GAP + DONE_OVER_M + 0.05, (name, moved, gap)   # up behind it, not 14 m back
    assert max(v for _, _, v, *_ in trace) <= MAX_SPEED_MPS + 1e-6
    assert min(g for _, g, *_ in trace) >= GAP - 0.2, name                       # never nearer than the standing gap


def test_a_creep_that_never_slows_is_still_only_followed_five_meters():
  # the first car at a red line rolling on over it creeps at an even pace: that is not a queue
  from openpilot.starpilot.longitudinal.queue_creep import FOLLOW_MAX_M
  trace, creep = simulate(lambda t: (GAP + 2.0 * max(t - 2.0, 0.0), 2.0 if t >= 2.0 else 0.0), 15)
  assert not creep.queue and trace[-1][4] <= FOLLOW_MAX_M + 0.3


def test_a_queue_car_that_slowed_and_stands_again_far_ahead_is_rolled_up_behind():
  from openpilot.starpilot.longitudinal.queue_creep import QUEUE_HOP_MAX_M
  def lead(t):   # creeps off at 2.5 m/s, slows to 1 m/s, stands 18 m on: one hop too far before, a queue now
    if t < 2.0:
      return GAP, 0.0
    if t < 6.0:
      return GAP + 2.5 * (t - 2.0), 2.5
    moved = min(10.0 + 1.0 * (t - 6.0), 18.0)
    return GAP + moved, 1.0 if moved < 18.0 else 0.0
  assert 18.0 > 12.0 and 18.0 <= QUEUE_HOP_MAX_M
  trace, creep = simulate(lead, 45)
  assert creep.queue and not creep.refused and trace[-1][4] > 17.0
  assert GAP - 0.2 <= trace[-1][1] <= GAP + DONE_OVER_M + 0.05


def test_the_queue_mark_lasts_only_for_this_stop():
  creep = QueueCreep()
  creep.queue = True
  creep.update(frame(0, hold=False))
  assert not creep.queue



def model_flicker(lead_at, seconds, start_gap):
  """Full-time Experimental since the 2026-12-17 merge: the driving model holds its stop only while the car stands, lets
  go the moment it moves, and then brakes toward its own stop point farther back (-1 m/s2). The planner hook's rule:
  a roll-up under way wins over that braking. Returns the trace and how many times the car came to a stand."""
  creep, x, v, trace, stands = QueueCreep(), 0.0, 0.0, [], 0
  for i in range(int(seconds / STEP)):
    lead_x, lead_v = lead_at(i * STEP)
    hold = v < 0.01
    planner = -1.0   # holding: brakes to a stand; let go: brakes toward its own stop point
    a = creep.update(frame(i, hold=hold, v_ego=v, standstill=v < 0.01, lead_m=start_gap + lead_x - x, lead_mps=lead_v))
    if a is not None and not hold and planner >= a:
      a = None
    was_moving = v > 0.0
    v = max(0.0, v + (a if a is not None else planner) * STEP)
    stands += was_moving and v == 0.0
    x += v * STEP
    trace.append((i * STEP, start_gap + lead_x - x, v, a, x))
  return trace, stands


def test_the_model_letting_go_of_its_stop_does_not_cut_a_roll_up_into_inches():
  # 2026-12-18 (first drives after CEM was retired): "it'll stop fairly far behind, when it moves up it goes for like a
  # few inches then brakes, then moves up a few inches then brakes instead of just moving up"
  for start_gap, lead in ((9.0, lambda t: (0.0, 0.0)), (GAP + 0.5, hop(0.0, 4.0)), (GAP, hop(0.0, 9.0, speed=2.0))):
    trace, stands = model_flicker(lead, 25, start_gap)
    assert stands == 1, (start_gap, stands)                                       # one roll-up, one stop at the end
    assert trace[-1][2] == 0.0 and GAP - 0.2 <= trace[-1][1] <= GAP + DONE_OVER_M + 0.05, (start_gap, trace[-1])
    assert max(v for _, _, v, *_ in trace) <= MAX_SPEED_MPS + 1e-6


def test_with_no_stop_held_a_lead_that_drives_off_is_the_planners_and_a_line_hold_is_never_rolled():
  creep = QueueCreep()
  for i in range(40):   # under way behind a lead standing 6 m further on
    creep.update(frame(i, lead_m=GAP + 6.0))
  assert creep.active
  assert creep.update(frame(40, hold=False, v_ego=0.5, standstill=False, lead_m=GAP + 6.0, lead_mps=5.0)) is None
  assert creep.reason == 'lead drove off' and creep.rest_m is None
  creep = QueueCreep()
  assert all(creep.update(frame(i, lead_m=GAP + 6.0, line_hold=True)) is None for i in range(40))
  assert creep.reason == 'line hold'


def approach(short_m, *, v0=2.2, brake=-0.65, mpc=0.3, lead=lambda t: (0.0, 0.0), roll_in=True, seconds=25):
  """The driving model brakes for a stop `short_m` farther back than the standing gap (2026-12-21, every light). The car
  answers a command after a 0.3 s lag. Returns the trace and how many times the car came to a stand."""
  creep, x, v, a_real, stands, trace = QueueCreep(), 0.0, v0, 0.0, 0, []
  start = GAP + short_m + v0 ** 2 / (2 * -brake)
  held = False
  for i in range(int(seconds / STEP)):
    lead_x, lead_v = lead(i * STEP)
    held = v < 0.4 and (held or not creep.active)
    plan = -1.0 if held else brake
    a = creep.update(frame(i, hold=held, v_ego=v, standstill=v < 0.05, lead_m=start + lead_x - x, lead_mps=lead_v,
                           plan_accel=plan, mpc_accel=mpc, roll_in=roll_in))
    a_real += ((a if a is not None else plan) - a_real) * STEP / 0.3
    was = v
    v = max(0.0, v + a_real * STEP)
    if v == 0.0:
      a_real = max(a_real, 0.0)
    stands += was > 0.0 and v == 0.0
    x += v * STEP
    trace.append((i * STEP, start + lead_x - x, v, a, creep.reason))
  return trace, stands


def test_a_stop_short_of_a_standing_car_is_finished_in_one_go():
  for short_m in (2.1, 2.6, 3.4, 4.1, 4.3):          # the five recorded: stood 5.6 to 7.8 m back
    trace, stands = approach(short_m)
    assert stands == 1, (short_m, stands)
    assert trace[-1][2] == 0.0 and GAP - 0.3 <= trace[-1][1] <= GAP + DONE_OVER_M + 0.1, (short_m, trace[-1])
    speeds = [v for _, _, v, *_ in trace]
    assert all(b <= a + 0.03 for a, b in zip(speeds, speeds[1:], strict=False)), short_m   # it only ever slows down
    assert any(r == 'rolling in' for *_, r in trace)
    _, before = approach(short_m, roll_in=False)
    assert before == 2                                                                      # stop, inch up, stop


def test_a_crawl_far_behind_a_standing_car_speeds_up_instead_of_creeping_on():
  # bookmarked 2026-12-22 17:01:22: 1 mph, 15 m behind the car ahead, the model about to stand there
  for short_m, v0 in ((11.0, 0.8), (8.0, 0.8), (11.0, 1.2)):
    trace, stands = approach(short_m, v0=v0, brake=-0.2)
    assert stands == 1, (short_m, v0, stands)
    assert GAP - 0.3 <= trace[-1][1] <= GAP + DONE_OVER_M + 0.1, (short_m, v0, trace[-1])
    assert max(v for _, _, v, *_ in trace) <= MAX_SPEED_MPS + 0.05
    near = next(t for t, gap, *_ in trace if gap <= GAP + 1.0)
    assert near - trace[0][0] <= 13.0, (short_m, v0, near)


def test_rolling_in_is_not_for_a_moving_lead_hard_braking_or_a_forced_stop_and_never_beats_the_follow_planner():
  base = dict(hold=False, v_ego=1.5, standstill=False, lead_m=GAP + 5.0, plan_accel=-0.6, mpc_accel=0.4, roll_in=True)
  for kw in (dict(lead_mps=1.0), dict(plan_accel=-1.5), dict(plan_accel=0.1), dict(roll_in=False), dict(mpc_accel=None), dict(v_ego=2.5),
             dict(line_hold=True), dict(pedal=True), dict(lead_radar=False), dict(lead_m=GAP + 0.5), dict(mpc_accel=float('nan'))):
    creep = QueueCreep()
    assert all(creep.update(frame(i, **{**base, **kw})) is None for i in range(30)), kw
  creep = QueueCreep()
  out = [creep.update(frame(i, **{**base, 'mpc_accel': -0.4})) for i in range(30)]
  assert creep.active and max(a for a in out if a is not None) <= -0.4


def test_starting_from_standing_eases_in():
  trace, _ = simulate(lambda t: (GAP + 4.0, 0.0), 12)
  cmds = [a for _, _, _, a, _ in trace if a is not None]
  assert cmds[0] <= START_ACCEL + 0.05
  assert max(b - a for a, b in zip(cmds, cmds[1:], strict=False)) <= 0.6 * STEP + 1e-6


def test_a_roll_up_does_not_brake_while_the_car_ahead_pulls_away_again():
  """2026-12-21 17:04:55: rolling up, the lead went on at 1-3 mph, we braked to 0.7 mph and had to start again."""
  def lead(t):
    return (GAP + 2.2, 0.0) if t < 3.0 else (GAP + 2.2 + 0.8 * (t - 3.0), 0.8)
  trace, _ = simulate(lead, 6)
  after = [v for t, _, v, *_ in trace if 3.2 < t < 5.5]
  assert min(after) >= after[0] - 0.05


def test_upstreams_queue_creep_stays_out_of_the_way_of_our_roll_up(monkeypatch):
  """It lets go of the hold for one nudge and holds again once the car rolls: the two must not take turns."""
  from types import SimpleNamespace
  from openpilot.starpilot.longitudinal import enhanced_stop_runtime as esr
  monkeypatch.setattr(esr, 'standstill_clear_horizon', lambda model: 20.0)
  car = SimpleNamespace(standstill=True, leftBlinker=False, rightBlinker=False, steeringAngleDeg=0.0)
  model = SimpleNamespace(action=SimpleNamespace(shouldStop=True))
  for ours in (False, True):
    owner = esr.EnhancedStopRuntime(SimpleNamespace())
    owner.own_queue_rollup, owner.stopped_track = ours, 4
    owner._takeoff_plan(car, model, True, True, False)
    assert owner.plan.queue_creep is not ours
    assert owner.plan.takeoff_light is ours
