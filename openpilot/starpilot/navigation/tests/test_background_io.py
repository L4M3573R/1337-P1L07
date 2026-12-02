"""Saves handed off the control loops still reach the disk, the newest state wins, and a failure ends nothing."""
import json
import threading

from openpilot.starpilot import background_io as bio
from openpilot.starpilot.navigation.turn_speed import TurnSpeeds


def test_a_background_save_reaches_the_disk(tmp_path):
  path = tmp_path / 'turn_speed.json'
  speeds = TurnSpeeds({'left|square': [4.0, 3]})
  speeds.save(path, background=True)
  assert bio.SAVER.flush()
  assert json.loads(path.read_text())['speeds'] == {'left|square': [4.0, 3]}
  assert [p.name for p in tmp_path.iterdir()] == ['turn_speed.json']      # no temp file left


def test_the_newest_text_wins_and_a_failed_save_does_not_stop_the_next(tmp_path):
  saver = bio.Saver()
  gate, order = threading.Event(), []
  saver.submit('hold', lambda: gate.wait(2.0))          # the writer is busy
  saver.submit('k', lambda: order.append('old'))
  saver.submit('k', lambda: order.append('new'))        # replaces the one still waiting
  saver.submit('bad', lambda: 1 / 0)
  gate.set()
  assert saver.flush()
  assert order == ['new'] and saver.failed == 1
  saver.submit('k', lambda: order.append('again'))
  assert saver.flush() and order == ['new', 'again']


def test_the_caller_does_not_wait_for_the_disk(tmp_path, monkeypatch):
  import time
  monkeypatch.setattr(bio, 'write_synced', lambda path, text: time.sleep(0.5))
  started = time.monotonic()
  bio.save_later(tmp_path / 'x.json', '{}')
  assert time.monotonic() - started < 0.1
  assert bio.SAVER.flush()
