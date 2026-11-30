"""Rolling up behind a queue car that moved forward while a stop is held, and the closer standing gap (2026-11-30)."""
from types import SimpleNamespace

import numpy as np

from openpilot.starpilot.longitudinal import standing_gap
from openpilot.starpilot.longitudinal.queue_creep import DONE_OVER_M, MAX_SPEED_MPS, Frame, QueueCreep

STEP_NS = 50_000_000
GAP = standing_gap.STAND_GAP_M


def frame(i, **kw):
  base = dict(now_ns=1_000_000_000 + i * STEP_NS, hold=True, v_ego=0.0, standstill=True, drive_gear=True, pedal=False,
              engaged=True, lead_present=True, lead_radar=True, lead_prob=0.99, lead_m=GAP, lead_mps=0.0,
              lead_lateral_m=0.0, stand_gap_m=GAP)
  base.update(kw)
  return Frame(**base)


def simulate(lead_at, seconds, **kw):
  """A simple car: speed follows the commanded acceleration, a held stop brakes at 1 m/s2. lead_at(t) -> (m ahead of our start, m/s)."""
  creep, x, v, trace = QueueCreep(), 0.0, 0.0, []
  for i in range(int(seconds / 0.05)):
    lead_x, lead_v = lead_at(i * 0.05)
    a = creep.update(frame(i, v_ego=v, standstill=v < 0.01, lead_m=lead_x - x, lead_mps=lead_v, **kw))
    v = max(0.0, v + (a if a is not None else -1.0) * 0.05)
    x += v * 0.05
    trace.append((i * 0.05, lead_x - x, v, a))
  return trace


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


def test_lead_rolls_forward_two_meters_and_we_roll_up_behind_it():
  trace = simulate(lambda t: (GAP + min(2.0, max(0.0, t - 1.0)), 1.0 if 1.0 <= t < 3.0 else 0.0), 20)
  assert max(v for _, _, v, _ in trace) <= MAX_SPEED_MPS + 1e-6
  assert trace[-1][2] == 0.0 and GAP - 0.2 <= trace[-1][1] <= GAP + DONE_OVER_M + 0.05   # stopped at the standing gap
  assert min(gap for _, gap, _, _ in trace) >= GAP - 0.2                                 # never closer than that
  started = next(t for t, _, v, _ in trace if v > 0.05)
  assert 1.0 < started < 3.5                                                             # while the lead is still moving up


def test_a_half_second_blip_does_not_move_the_car():
  creep = QueueCreep()
  out = [creep.update(frame(i, lead_m=GAP + (2.0 if 10 <= i < 18 else 0.0))) for i in range(60)]
  assert all(a is None for a in out)


def test_lead_stopping_again_short_brings_us_to_rest_behind_it():
  # the lead moves 3 m, then backs off to 1.5 m ahead of where it stood (a correction): we still end behind the gap
  trace = simulate(lambda t: (GAP + (3.0 if 1.0 <= t < 4.0 else 1.5 if t >= 4.0 else 0.0), 0.0), 20)
  assert trace[-1][2] == 0.0 and trace[-1][1] >= GAP - 0.5


def test_not_for_a_leaving_lead_a_side_lead_a_vision_lead_or_the_driver():
  for kw, reason in ((dict(lead_mps=2.0), 'lead leaving or backing up'), (dict(lead_lateral_m=1.3), 'lead off to the side'),
                     (dict(lead_radar=False), 'no confirmed radar lead'), (dict(lead_prob=0.8), 'no confirmed radar lead'),
                     (dict(pedal=True), 'driver or not engaged'), (dict(hold=False), 'no hold'),
                     (dict(lead_m=20.0), 'lead far'), (dict(lead_present=False), 'no confirmed radar lead'),
                     (dict(drive_gear=False), 'driver or not engaged')):
    creep = QueueCreep()
    assert all(creep.update(frame(i, lead_m=kw.get('lead_m', GAP + 3.0), **{k: v for k, v in kw.items() if k != 'lead_m'})) is None
               for i in range(40)), kw
    assert creep.reason == reason


def test_lead_pulling_away_mid_roll_hands_back_to_the_hold_at_once():
  creep = QueueCreep()
  out = [creep.update(frame(i, lead_m=GAP + 3.0, v_ego=0.0 if i < 12 else 0.6, standstill=i < 12,
                            lead_mps=0.5 if i < 30 else 3.0)) for i in range(40)]
  assert out[20] is not None and out[20] > 0 and all(a is None for a in out[30:])
  assert creep.active is False


def test_stale_samples_start_over_and_bad_numbers_are_refused():
  creep = QueueCreep()
  for i in range(12):
    creep.update(frame(i, lead_m=GAP + 3.0))
  assert creep.active
  assert creep.update(frame(40, lead_m=GAP + 3.0)) is None and not creep.active   # a 1.4 s gap in the samples
  assert QueueCreep().update(frame(0, lead_m=float('nan'))) is None


def live(i, *, lead_m, should_stop=True, forcing=False, reason='light', v=0.0):
  from opendbc.car import structs
  car = SimpleNamespace(vEgo=v, standstill=v < 0.01, gearShifter=structs.CarState.GearShifter.drive, gasPressed=False,
                        brakePressed=False, canValid=True, canTimeout=False, doorOpen=False, seatbeltUnlatched=False, accFaulted=False)
  lead = SimpleNamespace(present=True, radar=True, radarTrackId=7, modelProb=0.99, dRel=lead_m, vLead=0.0, yRel=0.1)
  sm = {'carState': car, 'carControl': SimpleNamespace(enabled=True, longActive=True),
        'selfdriveState': SimpleNamespace(enabled=True), 'radarState': SimpleNamespace(leadOne=lead)}
  planner = SimpleNamespace(output_should_stop=should_stop, output_a_target=-0.5,
                            force_stop_plan=SimpleNamespace(forcing=forcing, should_stop=forcing))
  return sm, planner, SimpleNamespace(standstill_reason=reason), 1_000_000_000 + i * STEP_NS


def test_the_planner_hook_overrides_a_held_stop_only_for_a_queue_car_and_never_force_stop_or_a_sign():
  from openpilot.starpilot.longitudinal.queue_creep import apply
  cases = ((dict(), True), (dict(forcing=True), False), (dict(reason='sign'), False), (dict(should_stop=False), False))
  for kw, rolls in cases:
    creep, rolled = QueueCreep(), False
    for i in range(20):
      sm, planner, detector, now = live(i, lead_m=GAP + 2.5, **kw)
      if apply(creep, sm, None, planner, detector, now_ns=now, stand_gap=GAP):
        rolled = True
        assert planner.output_should_stop is False and 0 < planner.output_a_target <= 0.5
      elif kw.get('should_stop', True):
        assert planner.output_should_stop is True and planner.output_a_target == -0.5   # the hold is untouched
    assert rolled is rolls, kw
  # a message that is missing a field changes nothing
  creep = QueueCreep()
  sm, planner, detector, now = live(0, lead_m=GAP + 2.5)
  del sm['radarState']
  assert apply(creep, sm, None, planner, detector, now_ns=now, stand_gap=GAP) is False and planner.output_should_stop is True
