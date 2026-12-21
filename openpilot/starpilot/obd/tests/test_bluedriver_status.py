"""The BlueDriver's link status reaches the settings tile (2026-12-20).

2026-12-11 the scanner stopped answering mid-drive: its Bluetooth still connected and acknowledged every command, but
no reply came, not even to its own identify. bluedriverd retried quietly for 9 days and the "comma vs you" tile only
said "collecting 0.0 of 5 mi". Now a stuck, missing or unpaired scanner is named on that tile, with what to do.
"""
import asyncio
import json
import os

import pytest

from openpilot.starpilot.obd import bluedriverd
from openpilot.starpilot.ui import l4_custom as s


class Done(Exception):
  pass


class StuckLink:
  """The 2026-12-11 scanner: connects, then never answers its init."""
  async def connect(self):
    raise ConnectionError('BlueDriver did not answer its init')

  async def close(self):
    pass


class MissingLink(StuckLink):
  async def connect(self):
    raise TimeoutError()


class WorkingThenDroppedLink(StuckLink):
  """Answers the init, then nothing: poll gives up after ten misses."""
  async def connect(self):
    return 'BlueDriver 1.0'

  async def query(self, command, wait_s=1.0):
    return None


def run_links(root, links, wall):
  queue = list(links)

  def factory():
    if not queue:
      raise Done()
    return queue.pop(0)

  with pytest.raises(Done):
    asyncio.run(bluedriverd.run(root, 'drive1', lambda _m: None, link_factory=factory, wall=wall))


@pytest.fixture
def root(tmp_path, monkeypatch):
  monkeypatch.setattr(bluedriverd, 'BACKOFF_S', (0.0,))
  (tmp_path / 'bluedriver').mkdir()
  (tmp_path / 'bluedriver' / 'config.json').write_text(json.dumps({'enabled': True}))
  return tmp_path


def clock(start=1_797_000_000.0):
  t = [start]

  def wall():
    t[0] += 10.0
    return t[0]
  return wall


def status(root):
  path = root / 'bluedriver' / 'status.json'
  return json.loads(path.read_text()) if path.exists() else None


def test_classify_names_what_the_driver_can_do():
  assert bluedriverd.classify(ConnectionError('BlueDriver did not answer its init')) == 'silent'
  assert bluedriverd.classify(ConnectionError('BlueDriver stopped answering')) == 'silent'
  assert bluedriverd.classify(ConnectionError('no bonded BlueDriver (pair it in the minute after plugging it in)')) == 'unpaired'
  assert bluedriverd.classify(TimeoutError()) == 'unreachable'


def test_a_try_or_two_failing_is_not_reported(root):
  run_links(root / 'bluedriver', [StuckLink(), StuckLink()], clock())
  assert status(root) is None
  assert s.bluedriver_problem(root) is None


def test_a_stuck_scanner_is_reported_after_three_tries(root):
  run_links(root / 'bluedriver', [StuckLink()] * 3, clock())
  doc = status(root)
  assert doc['state'] == 'silent' and doc['since'] > 0 and doc['last_answer'] is None


def test_a_working_scanner_clears_it_and_its_last_answer_is_kept(root):
  run_links(root / 'bluedriver', [StuckLink()] * 3 + [WorkingThenDroppedLink()], clock())
  doc = status(root)
  assert doc['state'] == 'answering' and doc['last_answer'] > doc['since']
  answered = doc['last_answer']
  run_links(root / 'bluedriver', [MissingLink()] * 3, clock(answered))
  doc = status(root)
  assert doc['state'] == 'unreachable' and doc['last_answer'] == answered


def test_the_tile_names_the_problem_first_with_the_day_it_last_answered(root, monkeypatch):
  last = 1_797_000_000.0   # 2026-12-11 UTC
  (root / 'bluedriver' / 'status.json').write_text(json.dumps(
    {'version': 1, 'state': 'silent', 'since': last + 600, 'last_answer': last}))
  import time
  day = time.localtime(last)
  assert s.bluedriver_problem(root) == f"BlueDriver stuck since {time.strftime('%b', day)} {day.tm_mday}: unplug it 10 s, plug back in"
  monkeypatch.setattr(s, 'storage_root', lambda: root)
  text = s.fuel_comparison(root)
  assert text.startswith("BlueDriver stuck since ") and "\n" in text


def test_before_a_status_had_a_last_answer_the_newest_drive_log_dates_it(root):
  drives = root / 'bluedriver' / 'drives'
  drives.mkdir()
  for name, when in (('a.csv', 1_796_000_000), ('b.csv', 1_797_000_000)):
    (drives / name).write_text('t\n')
    os.utime(drives / name, (when, when))
  (root / 'bluedriver' / 'status.json').write_text(json.dumps({'version': 1, 'state': 'silent', 'since': 1, 'last_answer': None}))
  import time
  t = time.localtime(1_797_000_000)
  assert s.bluedriver_problem(root) == f"BlueDriver stuck since {time.strftime('%b', t)} {t.tm_mday}: unplug it 10 s, plug back in"


def test_nothing_is_said_while_it_answers_or_when_logging_is_off(root):
  (root / 'bluedriver' / 'status.json').write_text(json.dumps({'version': 1, 'state': 'answering', 'since': 1, 'last_answer': 2}))
  assert s.bluedriver_problem(root) is None
  (root / 'bluedriver' / 'status.json').write_text(json.dumps({'version': 1, 'state': 'unpaired', 'since': 1, 'last_answer': None}))
  assert s.bluedriver_problem(root) == "BlueDriver not paired: pair it in the minute after plugging it in"
  s.set_bluedriver(False, root)
  assert s.bluedriver_problem(root) is None
