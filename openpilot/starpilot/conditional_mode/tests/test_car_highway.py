"""1337 (2026-12-03, drive 00000112 bookmarks 1-4): on a road the car's map calls a highway the stop detectors infer
no traffic light, so a stop-and-go jam is left to the lead follower instead of a phantom red-light hold."""
import json
from dataclasses import replace

from openpilot.starpilot.conditional_mode.stop import StopLead, StopLightDetector
from openpilot.starpilot.conditional_mode.tests.test_stop import frame
from openpilot.starpilot.efficiency.car_signals import (CAR_ROAD_MAX_AGE_S, CAR_ROAD_READ_S, NAVI_ADDR, CarHighway, CarSignals,
                                                        RoadPublisher, is_highway, read_car_highway)


def prime():
  detector = StopLightDetector()
  for tick in range(30):
    result = detector.step(frame(tick))
  assert result.light_detected and detector.committed
  return detector


def test_highway_verdict_from_the_car_map():
  assert is_highway(65, 1) and is_highway(50, 1)
  assert not is_highway(45, 1)       # a code-1 road under 50 might have lights
  assert not is_highway(None, 1)
  assert not is_highway(50, 2)       # ramps and slow roads: light stops seen there
  assert not is_highway(40, 5)
  assert is_highway(65, None) is None


def test_no_light_is_inferred_on_the_highway():
  detector = StopLightDetector()
  for tick in range(30):
    result = detector.step(replace(frame(tick), car_highway=True))
    assert result.light_detected is False
  assert not detector.committed


def test_a_committed_light_is_dropped_once_the_map_says_highway():
  detector = prime()
  result = detector.step(replace(frame(30, horizon=6., speed=0.5), car_highway=True))
  assert result.light_detected is False and not detector.committed


def test_jam_standstill_behind_a_creeping_car_is_not_held_as_a_light():
  # Bookmark 4: stopped 5 m behind a car crawling at 1 m/s; the model plans a stop behind it.
  lead = StopLead(True, 5.0, 1.0, True, 0.9, True)
  detector = prime()
  detector.step(frame(30, speed=0., standstill=True, horizon=6., model_should_stop=True, lead=lead))
  assert detector.standstill_committed and detector.standstill_reason == 'light'
  result = detector.step(replace(frame(31, speed=0., standstill=True, horizon=6., model_should_stop=True, lead=lead),
                                 car_highway=True))
  assert result.light_detected is False and result.standstill_hold is False and result.standstill_reason is None
  assert not detector.committed and not detector.standstill_committed


def test_force_stop_and_stop_signs_still_work_on_the_highway():
  detector = StopLightDetector()
  result = detector.step(replace(frame(0, stop_sign=True), car_highway=True))
  assert result.light_detected is True
  detector = StopLightDetector()
  result = detector.step(replace(frame(0, speed=0., standstill=True, horizon=6., forcing=True), car_highway=True))
  assert result.standstill_hold is True


def test_off_the_highway_or_without_the_map_nothing_changes():
  for value in (False, None):
    detector = StopLightDetector()
    for tick in range(30):
      result = detector.step(replace(frame(tick), car_highway=value))
    assert result.light_detected and detector.committed


def navi(limit, code):
  return (NAVI_ADDR, bytes([limit, 96, 0x40 | code, 0, 0, 0, 0, 0]), 0)


def test_publisher_writes_the_verdict_and_the_reader_ages_it(tmp_path):
  path = tmp_path / 'road.json'
  signals, publisher = CarSignals(), RoadPublisher(path)
  assert not publisher.publish(signals, 10.0)       # no map frame yet: nothing written
  assert read_car_highway(10.0, path) is None
  signals.update([navi(65, 1)])
  assert publisher.publish(signals, 10.0)
  assert json.loads(path.read_text())['highway'] is True
  assert read_car_highway(10.5, path) is True
  assert read_car_highway(10.0 + CAR_ROAD_MAX_AGE_S + 0.1, path) is None   # frames stopped: unknown, not highway
  assert not publisher.publish(signals, 11.0)       # no new frame since
  signals.update([navi(50, 2)])
  assert publisher.publish(signals, 11.1)
  assert read_car_highway(11.2, path) is False
  signals.update([navi(50, 2)])
  assert not publisher.publish(signals, 11.2)       # unchanged and recently written
  signals.update([navi(50, 2)])
  assert publisher.publish(signals, 11.7)           # rewritten so the reader sees it is fresh


def test_cached_reader_reads_the_file_at_most_every_quarter_second(tmp_path):
  path = tmp_path / 'road.json'
  path.write_text(json.dumps({'t': 5.0, 'highway': True}))
  reader = CarHighway(path)
  assert reader(5.0) is True
  path.write_text(json.dumps({'t': 5.1, 'highway': False}))
  assert reader(5.1) is True                        # cached
  assert reader(5.0 + CAR_ROAD_READ_S + 0.01) is False
  path.unlink()
  assert reader(5.0 + 2 * CAR_ROAD_READ_S + 0.02) is None


def stopped_behind_a_light(lead):
  detector = prime()
  for tick in range(30, 40):
    detector.step(replace(frame(tick, speed=0., standstill=True, horizon=6., model_should_stop=True, lead=lead),
                          model_desired_accel=0.0))
  assert detector.committed and detector.standstill_committed
  return detector


def crawl(detector, start, lead_speed, ticks=20, accel=0.5, ego=0.6):
  # Bookmark 5 (2026-12-03 17:34:37): we crawl at 0.3-0.8 m/s, the car we stopped behind pulls away at 2.4-2.8 m/s,
  # the model asks +0.5 m/s2 and does not say stop.
  for i, tick in enumerate(range(start, start + ticks)):
    lead = StopLead(True, 5.5 + i * 0.1, lead_speed, True, 1.0, True)
    result = detector.step(replace(frame(tick, speed=ego, horizon=12., lead=lead), model_desired_accel=accel))
  return result


def test_a_lead_pulling_away_while_we_crawl_releases_the_light_hold():
  detector = stopped_behind_a_light(StopLead(True, 5.3, 0.3, True, 1.0, True))
  result = crawl(detector, 40, lead_speed=2.6)
  assert not detector.committed and result.light_detected is False


def test_a_crawl_only_counts_when_the_lead_clearly_leaves_and_the_model_wants_to_go():
  for kw in ({'lead_speed': 1.2}, {'lead_speed': 2.6, 'accel': 0.1}, {'lead_speed': 2.6, 'ego': 2.5}):
    detector = stopped_behind_a_light(StopLead(True, 5.3, 0.3, True, 1.0, True))
    crawl(detector, 40, **kw)
    assert detector.committed, kw


def test_a_crawl_without_having_stopped_first_releases_nothing():
  detector = prime()
  assert not detector.standstill_committed
  crawl(detector, 30, lead_speed=2.6)
  assert detector.committed
