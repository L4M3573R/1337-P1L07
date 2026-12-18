"""The car's own refuel reset on the cluster (0x50C) starts a new tank (2026-12-17 fill, route 00000148)."""
import pytest

from openpilot.starpilot.efficiency import tank
from openpilot.starpilot.efficiency.efficiencyd import Recorder
from openpilot.starpilot.efficiency.hybrid import Cluster, decode_cluster

RESET = 1023 * 0.1   # the blanked "since refueling" average, shown "---"


def frame(raw_avg, range_mi):
  return (raw_avg << 6 | range_mi << 24).to_bytes(8, 'little')


def readings(state, frames):
  return [state.observe_cluster(c.avg_mpg, c.range_mi) for c in frames]


def drive_end(state, path):
  state.observe_cluster(0.0, 0)   # the car-off frame the cluster sends
  tank.save(state, path)
  return tank.load(path)


def test_the_logged_12_17_refuel_decodes_as_the_reset():
  c = decode_cluster(frame(1023, 459))
  assert c.avg_mpg >= tank.DASH_RESET_MPG and c.range_mi == 459
  assert decode_cluster(bytes.fromhex('506d005d08200092')) == Cluster(pytest.approx(43.7), 93)   # 12:31, before


def test_the_12_17_fill_is_one_fill_at_the_range_jump(tmp_path):
  path = tmp_path / 'tank.json'
  state = tank.TankState(miles_since_fill=347.0, last_level=93.3)
  readings(state, [Cluster(43.8, 97), Cluster(43.7, 93)])              # 12:26 drive, to the station
  state.drive(1.1)
  state = drive_end(state, path)
  assert state.last_range_mi == 93                                     # not the car-off 0
  got = readings(state, [Cluster(43.7, 93), Cluster(RESET, 93), Cluster(RESET, 459), Cluster(RESET, 459)])
  assert got == [False, False, True, False]
  assert state.miles_since_fill == 0.0 and state.fills_seen == 1 and state.last_level is None
  assert not state.observe_level(95.0) and not any(state.observe_level(95.0) for _ in range(30))   # BlueDriver too
  assert state.fills_seen == 1
  state.drive(1.1)
  state = drive_end(state, path)
  assert not any(readings(state, [Cluster(RESET, 459), Cluster(24.2, 459), Cluster(44.0, 418)]))   # still "---"
  assert state.fills_seen == 1 and state.miles_since_fill == pytest.approx(1.1)


def test_the_car_off_frame_and_a_rising_range_alone_are_not_fills(tmp_path):
  path = tmp_path / 'tank.json'
  state = tank.TankState(miles_since_fill=100.0, last_range_mi=0)        # the comma's state before this fix
  assert not any(readings(state, [Cluster(0.0, 0), Cluster(43.0, 330), Cluster(RESET, 400)]))   # no range to compare
  state = drive_end(state, path)
  assert not any(readings(state, [Cluster(43.0, 330), Cluster(43.0, 420)]))   # the hybrid's estimate jumps on its own
  state = drive_end(state, path)
  assert not any(readings(state, [Cluster(RESET, 425)]))                  # blank average, small range change
  assert state.fills_seen == 0 and state.miles_since_fill == 100.0


def test_a_gauge_fill_first_keeps_the_cluster_from_counting_it_again():
  state = tank.TankState(miles_since_fill=300.0, last_level=6.0, last_range_mi=60)
  assert any(state.observe_level(93.0) for _ in range(tank.LEVEL_WINDOW))
  assert not any(readings(state, [Cluster(RESET, 60), Cluster(RESET, 459)]))
  assert state.fills_seen == 1


def test_the_recorder_starts_the_tank_and_never_takes_fuel_from_the_blank_or_car_off_frames(tmp_path):
  tank.save(tank.TankState(miles_since_fill=349.3, last_range_mi=93, last_level=93.3), tmp_path / 'tank.json')
  rec = Recorder(1450.0, None, tmp_path)
  rec.observe_can(None, Cluster(43.7, 93))
  assert rec.fuel_gal == pytest.approx(349.3 / 43.7)
  rec.observe_can(None, Cluster(RESET, 93))
  assert rec.fuel_gal == pytest.approx(349.3 / 43.7)   # the blank average is not a figure
  rec.observe_can(None, Cluster(RESET, 459))
  assert rec.tank.fills_seen == 1 and rec.tank.miles_since_fill == 0.0 and rec.fuel_gal == 0.0
  assert rec._fill_pending and rec._ended_tank.miles_since_fill == pytest.approx(349.3)
  rec.tank.drive(5.0)
  rec.observe_can(None, Cluster(25.0, 455))
  assert rec.fuel_gal == pytest.approx(0.2)
  rec.observe_can(None, Cluster(0.0, 0))
  assert rec.fuel_gal == pytest.approx(0.2) and rec.tank.last_range_mi == 455


def test_a_replay_of_many_drives_checks_each_start_against_the_last_drives_end():
  state = tank.TankState(miles_since_fill=10.0)
  readings(state, [Cluster(43.8, 97), Cluster(0.0, 0)])
  state.new_drive()
  assert readings(state, [Cluster(RESET, 93), Cluster(RESET, 459)]) == [False, True]
  state.new_drive()
  assert not any(readings(state, [Cluster(RESET, 459), Cluster(30.0, 455)]))
  assert state.fills_seen == 1
