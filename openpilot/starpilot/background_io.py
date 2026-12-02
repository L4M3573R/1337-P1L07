"""Disk writes kept out of the control loops.

plannerd runs at 20 Hz beside pandad; a write to the comma's storage with a sync can take tens of milliseconds, and a
stalled planner is a late command to the car (the CAN gap stalls of 2026-11-19). A loop that has something to keep
(a learned turn speed, a veto) hands the finished text to save_later() and goes on; one daemon thread does the
writing. Per key only the newest text is kept, so a burst of saves is one write.
"""
from __future__ import annotations

import atexit
import os
import threading
from collections.abc import Callable
from pathlib import Path


def write_synced(path: Path, text: str) -> None:
  """Temp file, sync, rename: after a power cut the file is the old one or the new one, never half of either."""
  path.parent.mkdir(parents=True, exist_ok=True)
  tmp = path.with_name(f'.{path.name}.{os.getpid()}.tmp')
  try:
    with open(tmp, 'w') as f:
      f.write(text)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, path)
  finally:
    if tmp.exists():
      tmp.unlink()


class Saver:
  def __init__(self):
    self._lock = threading.Lock()
    self._jobs: dict[str, Callable[[], None]] = {}
    self._wake = threading.Event()
    self._idle = threading.Event()
    self._idle.set()
    self._thread: threading.Thread | None = None
    self.failed = 0

  def submit(self, key: str, job: Callable[[], None]) -> None:
    with self._lock:
      self._jobs[key] = job
      self._idle.clear()
      if self._thread is None or not self._thread.is_alive():
        self._thread = threading.Thread(target=self._run, name='starpilot-saver', daemon=True)
        self._thread.start()
    self._wake.set()

  def _run(self) -> None:
    while True:
      self._wake.wait()
      self._wake.clear()
      while True:
        with self._lock:
          if not self._jobs:
            self._idle.set()
            break
          key = next(iter(self._jobs))
          job = self._jobs.pop(key)
        try:
          job()
        except Exception:  # noqa: BLE001 - a failed save must never end the thread; the next save writes the newest state
          self.failed += 1

  def flush(self, timeout: float = 3.0) -> bool:
    """Wait until everything handed in is on disk (tests, and at exit)."""
    return self._idle.wait(timeout)


SAVER = Saver()
atexit.register(SAVER.flush, 2.0)


def save_later(path: Path, text: str) -> None:
  """Write text to path soon, synced, without making the caller wait."""
  SAVER.submit(str(path), lambda: write_synced(path, text))
