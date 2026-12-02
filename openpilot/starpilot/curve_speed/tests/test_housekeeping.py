"""2026-12-02: old shadow logs are pruned, and an unreadable learned file is kept beside the fresh one."""
import time

from openpilot.starpilot.curve_speed import curvemapd
from openpilot.starpilot.curve_speed.curve_memory import CurveMemory
from openpilot.starpilot.navigation.turn_speed import TurnSpeeds


def test_dated_logs_older_than_the_keep_time_are_pruned(tmp_path):
  now = time.mktime(time.strptime('2026-12-02', '%Y-%m-%d'))
  for name in ('shadow', 'camera'):
    (tmp_path / name).mkdir()
    for day in ('2026-09-01', '2026-11-30', 'notes'):
      (tmp_path / name / f'{day}.jsonl').write_text('{}\n')
  assert curvemapd.prune_logs(tmp_path, now=now) == 2
  for name in ('shadow', 'camera'):
    assert sorted(p.name for p in (tmp_path / name).iterdir()) == ['2026-11-30.jsonl', 'notes.jsonl']   # only dated, old ones go


def test_an_unreadable_curve_memory_is_kept_beside_the_fresh_one(tmp_path):
  path = tmp_path / 'curves.json'
  path.write_text('{"version": 1, "curves": {"a": ')          # cut off by a power loss
  memory = CurveMemory.load(path)
  assert memory.records == {}
  assert (tmp_path / 'curves.json.corrupt').read_text().startswith('{"version": 1')
  assert not path.exists()
  assert CurveMemory.load(tmp_path / 'never-there.json').records == {}      # a missing file is just a first start
  assert sorted(p.name for p in tmp_path.iterdir()) == ['curves.json.corrupt']


def test_an_unreadable_turn_speed_table_is_kept_too(tmp_path):
  path = tmp_path / 'turn_speed.json'
  path.write_text('not json at all')
  TurnSpeeds.load(path)
  assert (tmp_path / 'turn_speed.json.corrupt').read_text() == 'not json at all'
