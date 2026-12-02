"""On-device ledger storage and the efficiencyd recorder."""
import json
import os
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.efficiency import store
from openpilot.starpilot.efficiency.efficiencyd import Recorder
from openpilot.starpilot.efficiency.ledger import Ledger, Sample
from openpilot.starpilot.efficiency.report import stored_report


def stretches(km=1.0, speed=20.0):
  ledger, t = Ledger(), 0.0
  for _ in range(int(km * 1000 / speed / 0.05)):
    ledger.add(Sample(t=t, speed=speed, accel=0.0, pitch=0.0, mass=1500.0))
    t += 0.05
  return ledger.finish()


def test_drives_round_trip_and_sum(tmp_path):
  store.save_drive("a", stretches(1.0), tmp_path)
  store.save_drive("b", stretches(2.0), tmp_path)
  total, contexts, drives = store.load_totals(tmp_path)
  assert drives == 2
  assert total.distance == pytest.approx(3000.0, rel=0.01)
  assert sum(t.distance for t in contexts.values()) == pytest.approx(total.distance)
  assert "2 drives recorded" in stored_report(tmp_path)


def test_checkpoint_replaces_the_same_drive_file_atomically(tmp_path):
  store.save_drive("drive", stretches(1.0), tmp_path)
  store.save_drive("drive", stretches(2.0), tmp_path)
  files = list((tmp_path / "drives").iterdir())
  assert [f.name for f in files] == ["drive.json"]  # no leftover temporary files
  assert store.load_totals(tmp_path)[0].distance == pytest.approx(2000.0, rel=0.01)


def test_corrupt_or_foreign_files_are_skipped(tmp_path):
  store.save_drive("good", stretches(1.0), tmp_path)
  (tmp_path / "drives" / "bad.json").write_text("{not json")
  (tmp_path / "drives" / "old.json").write_text(json.dumps({"version": 0}))
  assert store.load_totals(tmp_path)[2] == 1


def test_old_drives_are_pruned(tmp_path):
  for i in range(5):
    store.save_drive(f"d{i}", stretches(0.3), tmp_path)
    os.utime(tmp_path / "drives" / f"d{i}.json", (i, i))
  store.prune(tmp_path, keep=2)
  assert sorted(f.name for f in (tmp_path / "drives").iterdir()) == ["d3.json", "d4.json"]


@pytest.mark.parametrize("bad", ["", "../x", "a/b", ".hidden"])
def test_drive_ids_cannot_escape_the_store(tmp_path, bad):
  with pytest.raises(ValueError):
    store.save_drive(bad, stretches(0.3), tmp_path)


def car_state(speed=20.0):
  return NS(vEgo=speed, aEgo=0.0, standstill=False)


def test_recorder_ignores_repeated_samples_and_saves_on_finish(tmp_path):
  rec = Recorder(1500.0, "drive", tmp_path, checkpoint_s=60.0)
  t = 0.0
  for _ in range(800):  # 40 s at 20 Hz, each carState seen twice (radarState and carState cadences)
    rec.observe(t, car_state())
    rec.observe(t, car_state())
    t += 0.05
  assert len(rec.ledger.stretches) >= 2  # duplicates did not split the drive into gaps
  assert not rec.maybe_checkpoint(0.0)
  assert rec.maybe_checkpoint(61.0)
  rec.finish()
  total = store.load_totals(tmp_path)[0]
  assert total.distance == pytest.approx(20.0 * 40, rel=0.02)


def test_every_subscribed_service_exists_in_this_fork():
  from openpilot.cereal.services import SERVICE_LIST
  from openpilot.starpilot.efficiency.efficiencyd import SERVICES
  assert set(SERVICES) <= set(SERVICE_LIST)  # an unknown name crashes SubMaster at startup


def test_yaw_rate_from_device_motion_sets_curvature():
  from openpilot.starpilot.efficiency.ledger import make_sample
  motion = NS(angularVelocityDevice=NS(z=0.2))
  assert make_sample(0.0, 1500.0, car_state(20.0), device_motion=motion).curvature == pytest.approx(0.01)


# ---- 2026-12-02: the grade class of stored drives is read on the pitch zero in force now ----
ZERO = 0.0162   # the pitch signal on level ground (about +0.93 deg)


def graded_drive(root, name, mode, zero, true_grade=0.01, km=10.0, gal=0.2, speed=20.0):
  """A drive on a road of the given true grade, recorded by a ledger that was told the given pitch zero."""
  import math
  ledger, t, n = Ledger(pitch_zero=zero), 0.0, int(km * 1000 / speed / 0.05)
  for i in range(n):
    ledger.add(Sample(t=t, speed=speed, accel=0.0, pitch=ZERO + math.atan(true_grade), mass=1500.0, long_active=mode != 'driver',
                      obd_fuel_gal=gal * i / n, coolant_c=90.0))
    t += 0.05
  store.save_drive(name, ledger.finish(), root)


def test_the_recorder_loads_the_stored_pitch_zero_as_the_drive_starts(tmp_path):
  assert Recorder(1500.0, 'drive', tmp_path).ledger.pitch_zero == 0.0   # none stored yet
  (tmp_path / 'experiments.json').write_text(json.dumps({'corrections': {'pitch_zero': ZERO}}))
  assert store.stored_pitch_zero(tmp_path) == ZERO
  rec = Recorder(1500.0, 'drive', tmp_path)
  assert rec.ledger.pitch_zero == ZERO
  (tmp_path / 'experiments.json').write_text(json.dumps({'corrections': {'pitch_zero': 0.5}}))   # not a sensor offset
  assert store.stored_pitch_zero(tmp_path) == 0.0


def test_drives_recorded_on_the_raw_pitch_are_classed_again_when_read(tmp_path):
  from openpilot.starpilot.efficiency.compare import stored_comparison
  # the same 1 % rise: the driver's drive from before the fix (classed "uphill" on the raw 2.6 %), the comma's from after
  graded_drive(tmp_path, '20261120-080000-1', 'driver', 0.0, gal=0.25)
  graded_drive(tmp_path, '20261202-080000-1', 'chill', ZERO, gal=0.20)
  old, new = (json.loads((tmp_path / 'drives' / f'{name}.json').read_text()) for name in ('20261120-080000-1', '20261202-080000-1'))
  assert {k.split('|')[1] for k in old['contexts']} == {'uphill'} and 'pz' not in old['stretches'][0]
  assert {k.split('|')[1] for k in new['contexts']} == {'flat'} and new['stretches'][0]['pz'] == ZERO
  assert old['stretches'][0]['pitch'] == pytest.approx(new['stretches'][0]['pitch'])   # the raw reading is what is stored
  (tmp_path / 'experiments.json').write_text(json.dumps({'corrections': {'pitch_zero': ZERO}}))
  for _, _, by_key in store.load_drives(tmp_path):
    assert {k.split('|')[1] for k, t in by_key.items() if t.distance > 10.0} == {'flat'}
  c = stored_comparison(tmp_path)   # as the files stand the two never met: "uphill" against "flat"
  assert c.matched_miles == pytest.approx(10.0 / 1.609344, rel=0.02) and c.comma_saving == pytest.approx(0.2, abs=0.01)
  # nothing is lost or made up on the way: each drive's totals are the same, only filed under the true class
  total, contexts, _ = store.load_totals(tmp_path)
  assert sum(t.distance for t in contexts.values()) == pytest.approx(total.distance, rel=1e-3)
  assert sum(t.obd_fuel_gal for t in contexts.values()) == pytest.approx(total.obd_fuel_gal, rel=1e-3)
  assert sum(t.distance for k, t in contexts.items() if k.split('|')[1] == 'uphill') == pytest.approx(0.0, abs=5.0)
  # a real climb stays a climb
  graded_drive(tmp_path, '20261203-080000-1', 'chill', ZERO, true_grade=0.04)
  assert any(k.split('|')[1] == 'uphill' and t.distance > 9000 for k, t in store.load_drives(tmp_path)[-1][2].items())


def test_the_learner_and_the_trip_tables_read_the_true_grade_class_too(tmp_path):
  from openpilot.starpilot.efficiency.learner import learn_stored
  # a real 3.5 % descent held at 22 mph (the car has to brake to hold it) that the raw pitch called flat
  graded_drive(tmp_path, '20261120-080000-1', 'chill', 0.0, true_grade=-0.035, km=5.0, speed=10.0)
  raw = json.loads((tmp_path / 'drives' / '20261120-080000-1.json').read_text())
  assert {s['ctx'][1] for s in raw['stretches']} == {'flat'}
  assert learn_stored(tmp_path, pitch_zero=0.0)['downhill']['hills'] == 0
  assert learn_stored(tmp_path, pitch_zero=ZERO)['downhill']['hills'] == 1          # the downhill carry sees its hill
  (tmp_path / 'experiments.json').write_text(json.dumps({'corrections': {'pitch_zero': ZERO}}))
  assert learn_stored(tmp_path)['downhill']['hills'] == 1                           # ...with the stored zero by itself
  doc = store.regrade(raw, ZERO)
  assert {s['ctx'][1] for s in doc['stretches']} == {'downhill'}
  assert {k.split('|')[1] for k, v in doc['contexts'].items() if v['distance'] > 10.0} == {'downhill'}
