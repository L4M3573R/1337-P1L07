"""Settings behind the "L4 custom" tile: NNLC (personal steering), curve guard, BlueDriver logging and Pulse and Glide band.
(Conditional Experimental and lane offset keep their own selectors; the curve guard reads the lane offset.)

Each read falls back to the default when its source is missing or malformed; each write is atomic.
NNLC and the curve guard take effect at the start of the next drive; the rest apply live.
"""
from __future__ import annotations

import json
import math
import os
import tempfile
from pathlib import Path

NNLC_MODES = ('auto', 'off', 'on')  # auto: the off-car trainer's trial decides; off/on: the driver's override
# The glide may drop at most 5 mph (8 km/h) under the set speed: smaller is fine, larger never (the driver, 2026-11-15).
PG_DELTAS_MPH = (3.0, 5.0)
PG_DELTAS_KPH = (5.0, 8.0)
MAX_JSON_BYTES = 4096


def storage_root() -> Path:
  from openpilot.starpilot.storage import starpilot_storage_root
  return starpilot_storage_root()


def _read_json(path: Path) -> dict | None:
  try:
    raw = path.read_bytes()
    doc = json.loads(raw) if len(raw) <= MAX_JSON_BYTES else None
    return doc if isinstance(doc, dict) else None
  except (OSError, ValueError):
    return None


def _write_json(path: Path, doc: dict) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=f'.{path.name}.')
  try:
    with os.fdopen(fd, 'w') as f:
      json.dump(doc, f)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, path)
  finally:
    if os.path.exists(tmp):
      os.unlink(tmp)


# ---------- personal steering ----------
def nnlc_override(root: Path | None = None) -> str:
  doc = _read_json((storage_root() if root is None else root) / 'nnlc' / 'user.json')
  mode = doc.get('mode') if doc and doc.get('version') == 1 else None
  return mode if mode in NNLC_MODES else 'auto'


def set_nnlc_override(mode: str, root: Path | None = None) -> None:
  if mode not in NNLC_MODES:
    raise ValueError('unknown personal steering mode')
  _write_json((storage_root() if root is None else root) / 'nnlc' / 'user.json', {'version': 1, 'mode': mode})


def nnlc_model_present(root: Path | None = None) -> bool:
  doc = _read_json((storage_root() if root is None else root) / 'nnlc' / 'config.json')
  return bool(doc and isinstance(doc.get('model'), str))


# ---------- curve guard ----------
def curve_guard_enabled(root: Path | None = None) -> bool:
  doc = _read_json((storage_root() if root is None else root) / 'curve_guard.json')
  return bool(doc and doc.get('enabled') is True)


def set_curve_guard(enabled: bool, root: Path | None = None) -> None:
  _write_json((storage_root() if root is None else root) / 'curve_guard.json', {'enabled': bool(enabled)})


# ---------- BlueDriver logging ----------
def bluedriver_enabled(root: Path | None = None) -> bool:
  doc = _read_json((storage_root() if root is None else root) / 'bluedriver' / 'config.json')
  return bool(doc and doc.get('enabled') is True)


def set_bluedriver(enabled: bool, root: Path | None = None) -> None:
  _write_json((storage_root() if root is None else root) / 'bluedriver' / 'config.json', {'enabled': bool(enabled)})


BLUEDRIVER_PROBLEMS = {
  # the scanner connects and acknowledges, but never answers (2026-12-11: 9 days unnoticed, no fuel numbers)
  'silent': "BlueDriver stuck{since}: unplug it 10 s, plug back in",
  'unreachable': "BlueDriver not found{since}: is it plugged in?",
  'unpaired': "BlueDriver not paired: pair it in the minute after plugging it in",
}


def bluedriver_problem(root: Path | None = None) -> str | None:
  """One line for the "comma vs you" tile when logging is on but the scanner gives no fuel, else None.

  bluedriverd writes status.json (bluedriverd.LinkStatus) only while the car is on, after a few failed tries in a row."""
  import time
  base = (storage_root() if root is None else root) / 'bluedriver'
  if not bluedriver_enabled(root):
    return None
  doc = _read_json(base / 'status.json')
  text = BLUEDRIVER_PROBLEMS.get(doc.get('state')) if doc and doc.get('version') == 1 else None
  if text is None:
    return None
  last = doc.get('last_answer')
  if not isinstance(last, (int, float)) or not math.isfinite(last):
    try:   # before status.json existed: the newest drive log the scanner filled
      last = max(p.stat().st_mtime for p in (base / 'drives').glob('*.csv'))
    except (OSError, ValueError):
      last = None
  when = ""
  if last is not None and last > 0:
    t = time.localtime(last)
    when = f" since {time.strftime('%b', t)} {t.tm_mday}"
  return text.format(since=when)


def fuel_comparison(root: Path | None = None) -> str:
  """This tank's comma against all of the driver's driving on matching roads (BlueDriver fuel); resets at each fill-up.
  A stuck or missing BlueDriver goes first: without it this tank collects no fuel to compare."""
  from openpilot.starpilot.efficiency import tank as tank_store
  from openpilot.starpilot.efficiency.compare import tank_headline
  try:
    problem = bluedriver_problem(root)
  except Exception:
    problem = None
  try:
    base = None if root is None else root / 'efficiency'
    text = tank_headline(base, tank_store.load(None if base is None else base / 'tank.json'))
  except Exception:  # a settings page must never fail on a damaged ledger
    text = "unavailable"
  return text if problem is None else f"{problem}\n{text}"


class FuelHeadline:
  """The "comma vs you" text without making the screen wait for it.

  Working it out reads every stored drive (0.2 s on a PC, seconds on the comma, more while it drives), and the panel
  used to do that on the screen's own thread, once when it was built and again each time it was shown: the settings
  stood still until the screen gave up and went back to the camera (the driver, 2026-12-03). Now the tile shows the
  last answer at once (kept in a small file, so also right after a restart) and a background thread works out a new
  one only when the stored drives or the tank have changed."""
  WAITING = "working it out..."
  RECHECK_S = 2.0      # how often the stored drives are looked at for a change (five file stats)
  RECOMPUTE_S = 30.0   # a drive being recorded changes the store often: not more often than this

  def __init__(self, root: Path | None = None, compute=None):
    import threading
    self._root = root
    self._compute = compute or fuel_comparison
    self._lock = threading.Lock()
    self._text: str | None = None
    self._stamp: list | None = None    # the store state the text was worked out from
    self._thread = None
    self._next_check = 0.0
    self._next_compute = 0.0
    self._loaded = False

  def _base(self) -> Path:
    return storage_root() if self._root is None else self._root

  def _store_stamp(self) -> list:
    base = self._base() / 'efficiency'
    out = []
    for path in (base / 'drives', base / 'tank.json', base / 'tank_history.json',
                 self._base() / 'bluedriver' / 'status.json', self._base() / 'bluedriver' / 'config.json'):
      try:
        out.append(path.stat().st_mtime_ns)
      except OSError:
        out.append(0)
    return out

  def _work(self, stamp: list) -> None:
    try:
      os.setpriority(os.PRIO_PROCESS, __import__('threading').get_native_id(), 19)   # this thread only (Linux)
    except (OSError, AttributeError):
      pass
    text = self._compute(self._root)
    with self._lock:
      self._text, self._stamp = text, stamp
    try:
      _write_json(self._base() / 'ui' / 'fuel_headline.json', {'stamp': stamp, 'text': text})
    except OSError:
      pass   # the answer is still shown; it is only worked out again after a restart

  def text(self, now: float | None = None) -> str:
    """The last known text, at once. Starts working out a new one in the background when the store has changed."""
    import threading
    import time
    now = time.monotonic() if now is None else now
    if not self._loaded:
      self._loaded = True
      doc = _read_json(self._base() / 'ui' / 'fuel_headline.json')
      if doc and isinstance(doc.get('text'), str) and isinstance(doc.get('stamp'), list):
        self._text, self._stamp = doc['text'], doc['stamp']
    if now >= self._next_check and (self._thread is None or not self._thread.is_alive()):
      self._next_check = now + self.RECHECK_S
      stamp = self._store_stamp()
      with self._lock:
        stale = stamp != self._stamp
      if stale and (self._text is None or now >= self._next_compute):
        self._next_compute = now + self.RECOMPUTE_S
        self._thread = threading.Thread(target=self._work, args=(stamp,), name='fuel_headline', daemon=True)
        self._thread.start()
    with self._lock:
      return self._text if self._text is not None else self.WAITING

  def wait(self, timeout: float = 10.0) -> None:
    """For tests: until the background work is done."""
    if self._thread is not None:
      self._thread.join(timeout)


_FUEL_HEADLINE = FuelHeadline()


def fuel_headline() -> str:
  """The "comma vs you" tile's text for the screen: never waits (FuelHeadline)."""
  return _FUEL_HEADLINE.text()


# ---------- params helpers ----------
def _float_param(params, key: str, default: float) -> float:
  try:
    value = float(Path(params.get_param_path(key)).read_bytes())
  except (OSError, ValueError):
    return default
  return value if math.isfinite(value) else default


def is_metric(params) -> bool:
  try:
    return Path(params.get_param_path('IsMetric')).read_bytes().strip() == b'1'
  except OSError:
    return False


# ---------- Pulse and Glide band ----------
def pg_delta_options(params) -> tuple[float, ...]:
  return PG_DELTAS_KPH if is_metric(params) else PG_DELTAS_MPH


def pg_delta(params) -> float:
  return _float_param(params, 'PulseGlideSpeedDelta', 5.0)


def set_pg_delta(params, value: float) -> None:
  top = PG_DELTAS_KPH[-1] if is_metric(params) else PG_DELTAS_MPH[-1]
  if not math.isfinite(value) or not 0.5 <= value <= top:
    raise ValueError(f'band outside 0.5-{top:g}')
  params.put('PulseGlideSpeedDelta', float(value), block=True)

