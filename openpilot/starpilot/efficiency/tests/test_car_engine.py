"""The car's own EV state for the highway glide (2026-12-03).

The driver: "We can't read the status of the EV from my car? I feel like that'd be 1000 % more accurate."
"""
import json
from types import SimpleNamespace as NS

from openpilot.starpilot.efficiency import hybrid as hy


def flow(mode):
  return hy.decode_power_flow(bytes([0, 100, 211, 0, 0, mode, 0, 0]))


def test_the_power_flow_mode_says_whether_the_engine_is_in_the_flow():
  assert hy.engine_running(flow(32)) is False and hy.engine_running(flow(96)) is False   # EV, EV with regen
  assert all(hy.engine_running(flow(m)) is True for m in (48, 144, 128, 160))
  assert hy.engine_running(flow(16)) is None and hy.engine_running(flow(64)) is None   # stopped, a mode not known
  assert hy.engine_running(None) is None


def test_the_fuel_process_hands_the_state_to_the_planner_and_an_old_or_broken_file_says_nothing(tmp_path):
  path = tmp_path / 'car_engine.json'
  pub = hy.EnginePublisher(path)
  assert hy.read_car_engine(10.0, path) is None   # nothing written yet
  assert pub.publish(flow(48), 10.0) and hy.read_car_engine(10.05, path) is True
  assert not pub.publish(flow(48), 10.1)          # unchanged: not written at every frame
  assert pub.publish(flow(32), 10.2) and hy.read_car_engine(10.2, path) is False   # a change goes out at once
  assert pub.publish(flow(32), 10.2 + hy.CAR_ENGINE_REWRITE_S)   # ...and is refreshed while frames keep coming
  assert not pub.publish(None, 11.0)              # a batch without the frame says nothing new
  assert hy.read_car_engine(10.2 + hy.CAR_ENGINE_REWRITE_S + hy.CAR_ENGINE_MAX_AGE_S + 0.1, path) is None   # frames stopped
  assert pub.publish(flow(16), 12.0) and hy.read_car_engine(12.0, path) is None    # stopped: neither
  path.write_text('{"t": 12.0, "engine_on": "yes"}')
  assert hy.read_car_engine(12.0, path) is None
  path.write_text('{"t": 1')
  assert hy.read_car_engine(12.0, path) is None


def test_ev_counts_once_the_rpm_reads_zero_or_the_mode_has_held():
  w = hy.EngineWatch()
  assert w.update(True, True, 0.0) is True and w.source == 'car'
  assert w.update(False, True, 1.0) is True            # the mode shows EV, the engine is still turning: not yet
  assert w.update(False, False, 1.6) is False          # the rpm reads 0: stopped
  w = hy.EngineWatch()
  w.update(True, True, 0.0)
  assert w.update(False, True, 1.0) is True and w.update(False, True, 1.0 + hy.EV_CONFIRM_S - 0.1) is True
  assert w.update(False, True, 1.0 + hy.EV_CONFIRM_S) is False   # held: stopped, the rpm reading is only late
  # without the BlueDriver it works the same on the mode alone
  w = hy.EngineWatch()
  assert w.update(False, None, 0.0) is True and w.update(False, None, hy.EV_CONFIRM_S) is False


def test_a_flash_of_ev_with_the_engine_still_turning_is_not_a_stop():
  w = hy.EngineWatch()
  w.update(True, True, 0.0)
  for t in (1.0, 1.5, 2.0):   # 2026-12-03: three of thirteen highway EV episodes lasted about a second
    assert w.update(False, True, t) is True
  assert w.update(True, True, 2.1) is True
  assert w.update(False, True, 3.0) is True   # the next one starts its own count


def test_the_engine_is_back_the_moment_the_mode_shows_it_or_the_rpm_returns():
  w = hy.EngineWatch()
  w.update(False, False, 0.0)
  assert w.update(False, False, 5.0) is False
  assert w.update(True, False, 5.1) is True            # the mode is first (0.5 s before the rpm on the measured drive)
  w = hy.EngineWatch()
  w.update(False, False, 0.0)
  assert w.update(False, True, 5.0) is True            # the rpm is first: also the engine
  assert w.update(False, False, 6.0) is False          # and it stopped again


def test_without_the_cars_mode_the_rpm_decides_alone():
  w = hy.EngineWatch()
  assert w.update(None, True, 0.0) is True and w.source == 'obd'
  assert w.update(None, False, 1.0) is False
  assert w.update(None, None, 2.0) is None and w.source is None


def test_the_host_gives_the_glide_the_cars_state_only_while_pulse_and_glide_is_its_own(tmp_path):
  from openpilot.starpilot.efficiency.experiment import Plan
  from openpilot.starpilot.efficiency.experiment_host import ExperimentHost
  (tmp_path / 'experiment.json').write_text(json.dumps({'mode': 'on', 'engine': 'dials'}))
  host = ExperimentHost(root=tmp_path, status_path=tmp_path / 'status.json')
  host._new_drive(1)
  host.car_engine_path = tmp_path / 'car_engine.json'
  pub = hy.EnginePublisher(host.car_engine_path)
  owner = NS(pulse_glide=False, change_reason='start', tuning=None, coasting=False, engine_on=None)
  highway = Plan(pulse_glide=True, pulse_glide_tuning=(3.5 * 0.44704, 1.0, 0.0, '60+'))
  host.engine_on = True   # the BlueDriver: running
  pub.publish(flow(48), 100.0)
  host._apply_pulse_glide(highway, owner, 100.0)
  assert owner.engine_on is True and host.engine_watch.source == 'car'
  pub.publish(flow(96), 101.0)
  host._apply_pulse_glide(highway, owner, 101.0)
  assert owner.engine_on is True      # the mode alone, for a second: not yet
  host.engine_on = False
  host._apply_pulse_glide(highway, owner, 101.4)
  assert owner.engine_on is False     # and the rpm at 0: the glide counts from here
  pub.publish(flow(144), 110.0)
  host._apply_pulse_glide(highway, owner, 110.0)
  assert owner.engine_on is True      # back at once, the rpm still reading 0
  # efficiencyd gone quiet: the BlueDriver alone
  host._apply_pulse_glide(highway, owner, 110.0 + hy.CAR_ENGINE_MAX_AGE_S + 0.5)
  assert owner.engine_on is False and host.engine_watch.source == 'obd'
  # with no Pulse and Glide of its own the file is not read at all
  pub.publish(flow(144), 120.0)
  host.we_turned_pulse_glide_on = False
  host._apply_pulse_glide(Plan(), owner, 120.0)
  assert host.engine_watch.source == 'obd'
