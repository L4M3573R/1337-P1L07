"""The comma's driving against the driver's, in measured fuel, on comparable driving only.

Stretches are grouped by context (speed band, grade, curves, traffic and the car's drive mode, so Sport is
only ever compared with Sport). In every context where both the
driver and the comma have enough measured (BlueDriver) miles, each side's battery-adjusted fuel per mile
is taken, and the comma's rate is applied to the driver's miles there. Summed over those contexts this
answers: "driving the same kind of roads you drove, how much fuel would the comma have used?"
Contexts only one side drove are left out, so highway-versus-city mixes cannot skew the result.

The hybrid battery is settled per side over all of its driving, not context by context (2026-11-25): the battery is
shared, so charge one side builds in one context (a downhill, a cold start) is spent in another, and matching only some
contexts charged the comma for every drain while its recharging stayed outside the match (chill read 11% worse on fuel
it actually burned 2.6% less of). Each side's battery change per mile over everything it drove is priced in fuel on the
matched miles. Cold-engine driving (store.cold_stretches) is left out entirely: the driver always drives the warm-up,
when the engine runs for heat and charges the battery whoever drives.

The settings tile (tank_headline) compares per tank: the driver's numbers keep averaging over every stored drive, while
the comma's count only since the last fill-up, so each tank grades how the comma drives now (its fuel experiments keep
changing it) against the driver's steady baseline. Each finished tank's result is kept in tank_history.json.

The saving is one number from a few dozen drives, so wherever the drives are at hand (the stored ledger, a tank) it
comes with a range (2026-12-02): whole drives are drawn again with replacement, as the dial judge does
(experiment_learn._resample_drives: a drive's stretches share its wind, traffic and warm-up, so the drive is the unit
of evidence), and the middle SPREAD_LEVEL of the savings that come out is Comparison.saving_range.
"""
from __future__ import annotations

import json
import time
from dataclasses import dataclass, replace
from pathlib import Path

from openpilot.starpilot.efficiency.ledger import BATTERY_KWH, GAL_PER_BATTERY_KWH, Totals

METERS_PER_MILE = 1609.344
COMMA_MODES = ('chill', 'experimental', 'pulse-glide')
MIN_MILES_EACH = 0.5  # per side, per context
MIN_MATCHED_MILES = 5.0  # before a result is shown
TANK_MATCH_SLACK_MI = 0.5  # walking back over drives to the fill-up: within this of the tank's miles is close enough
TANK_HISTORY = 'tank_history.json'
MAX_TANK_HISTORY = 200
GAL_PER_SOC_POINT = BATTERY_KWH * GAL_PER_BATTERY_KWH / 100.0
SPREAD_LEVEL = 0.90        # the range holds this share of the resampled savings
SPREAD_RESAMPLES = 400
SPREAD_MIN_DRIVES = 3      # fewer drives than this say nothing about drive-to-drive scatter


@dataclass(frozen=True)
class Comparison:
  matched_miles: float  # driver miles in contexts both sides drove
  contexts: int
  driver_gal: float  # fuel the driver used on those miles (battery-adjusted)
  comma_gal: float  # fuel the comma would have used on the same miles at its own rates
  comma_miles: float = 0.0  # the comma's own miles in those contexts
  driver_fuel_gal: float = 0.0  # the same, measured fuel only (before the battery is priced in)
  comma_fuel_gal: float = 0.0
  # (low, high) of comma_saving at SPREAD_LEVEL, whole drives resampled; None where only the point value is known
  # (too few drives, or totals with no drives behind them)
  saving_range: tuple[float, float] | None = None

  @property
  def ready(self) -> bool:
    return self.matched_miles >= MIN_MATCHED_MILES and self.comma_miles >= MIN_MATCHED_MILES and self.driver_gal > 0

  @property
  def comma_saving(self) -> float | None:
    """Fraction of fuel the comma saves versus the driver (negative: it uses more)."""
    return 1.0 - self.comma_gal / self.driver_gal if self.ready else None

  @property
  def fuel_saving(self) -> float | None:
    """The same on measured fuel alone, battery left out."""
    return 1.0 - self.comma_fuel_gal / self.driver_fuel_gal if self.ready and self.driver_fuel_gal > 0 else None


def _gal_per_mile(t: Totals) -> float | None:
  miles = t.obd_distance / METERS_PER_MILE
  return t.obd_fuel_gal / miles if miles > 0 and t.obd_fuel_gal > 0 else None


def _side(key: tuple, modes: tuple[str, ...]) -> str | None:
  who = key[4] if len(key) > 4 else None
  return 'driver' if who == 'driver' else 'comma' if who in modes else None


def _match(key: tuple) -> tuple:
  return tuple(key[:4]) + (key[5] if len(key) > 5 else 'unknown',)  # older drive files have no drive mode


def compare(by_context: dict[tuple, Totals], modes: tuple[str, ...] = COMMA_MODES) -> Comparison:
  """by_context: (speed, grade, curves, traffic, who, drive mode) -> Totals, as summarize() or the stored ledger gives."""
  sides: dict[tuple, dict[str, Totals]] = {}
  battery = {'driver': Totals(), 'comma': Totals()}   # everything each side drove, for its battery change per mile
  for key, t in by_context.items():
    side = _side(key, modes)
    if side is not None:
      sides.setdefault(_match(key), {}).setdefault(side, Totals()).add_totals(t)
      battery[side].add_totals(t)
  matched = driver_fuel = comma_fuel = comma_matched = 0.0
  contexts = 0
  for pair in sides.values():
    driver, comma = pair.get('driver'), pair.get('comma')
    if driver is None or comma is None:
      continue
    d_miles, c_miles = driver.obd_distance / METERS_PER_MILE, comma.obd_distance / METERS_PER_MILE
    d_rate, c_rate = _gal_per_mile(driver), _gal_per_mile(comma)
    if d_miles < MIN_MILES_EACH or c_miles < MIN_MILES_EACH or d_rate is None or c_rate is None:
      continue
    matched += d_miles
    comma_matched += c_miles
    driver_fuel += d_rate * d_miles
    comma_fuel += c_rate * d_miles
    contexts += 1

  def charge_gal(side: str) -> float:
    """The side's battery change per mile over all its driving, as fuel on the matched miles (charged: a credit)."""
    t = battery[side]
    miles = t.obd_distance / METERS_PER_MILE
    return t.obd_soc_delta / miles * matched * GAL_PER_SOC_POINT if miles > 0 else 0.0

  return Comparison(matched, contexts, driver_fuel - charge_gal('driver'), comma_fuel - charge_gal('comma'), comma_matched,
                    driver_fuel, comma_fuel)


def saving_range(per_drive: list[dict[tuple, Totals]], modes: tuple[str, ...] = COMMA_MODES, seed: int = 0,
                 resamples: int = SPREAD_RESAMPLES) -> tuple[float, float] | None:
  """(low, high) of the comma's saving at SPREAD_LEVEL when whole drives are drawn again with replacement. per_drive:
  each drive's contexts as compare() takes them (the comma's already left out of drives that do not count for it).
  Every draw is compared exactly as compare() does; a draw with nothing matched is left out, and None comes back
  when there are fewer than SPREAD_MIN_DRIVES drives or under half the draws could be compared. The same drives
  always give the same range (seed)."""
  import numpy as np
  rows = [d for d in per_drive if any(_side(k, modes) for k in d)]
  if len(rows) < SPREAD_MIN_DRIVES:
    return None
  index = {k: i for i, k in enumerate(sorted({_match(k) for d in rows for k in d if _side(k, modes)}))}
  n = len(rows)
  miles, gal = np.zeros((2, n, len(index))), np.zeros((2, n, len(index)))   # side (driver, comma) x drive x context
  soc, own_miles = np.zeros((2, n)), np.zeros((2, n))                       # the battery: over all a side drove
  for i, contexts in enumerate(rows):
    for key, t in contexts.items():
      side = _side(key, modes)
      if side is None:
        continue
      j, k, mi = int(side == 'comma'), index[_match(key)], t.obd_distance / METERS_PER_MILE
      miles[j, i, k] += mi
      gal[j, i, k] += t.obd_fuel_gal
      soc[j, i] += t.obd_soc_delta
      own_miles[j, i] += mi
  counts = np.random.default_rng(seed).multinomial(n, np.full(n, 1.0 / n), size=resamples).astype(float)   # draw x drive
  m, g = np.einsum('rn,snk->srk', counts, miles), np.einsum('rn,snk->srk', counts, gal)
  ok = (m[0] >= MIN_MILES_EACH) & (m[1] >= MIN_MILES_EACH) & (g[0] > 0) & (g[1] > 0)
  matched = (m[0] * ok).sum(axis=1)
  fuel = [(g[0] * ok).sum(axis=1), (np.divide(g[1], m[1], out=np.zeros_like(g[1]), where=m[1] > 0) * m[0] * ok).sum(axis=1)]
  for j in (0, 1):   # each side's battery change per mile over all its driving, as fuel on the matched miles
    drawn_miles, drawn_soc = counts @ own_miles[j], counts @ soc[j]
    fuel[j] = fuel[j] - np.divide(drawn_soc, drawn_miles, out=np.zeros_like(drawn_soc), where=drawn_miles > 0) * matched * GAL_PER_SOC_POINT
  valid = (matched > 0) & (fuel[0] > 0)
  if valid.sum() < resamples / 2:
    return None
  low, high = np.quantile(1.0 - fuel[1][valid] / fuel[0][valid], [(1.0 - SPREAD_LEVEL) / 2.0, (1.0 + SPREAD_LEVEL) / 2.0])
  return float(low), float(high)


def compare_drives(drives: list, modes: tuple[str, ...] = COMMA_MODES, window: set[str] | None = None,
                   spread: bool = True) -> Comparison:
  """compare() over stored drives (store.load_drives: (drive id, metres, per-context totals)), with the saving's range
  by drive once the comparison is ready. window: the drives whose comma driving counts (None: every drive); the
  driver's driving always counts."""
  from openpilot.starpilot.efficiency.store import KEY_SEPARATOR
  contexts: dict[tuple, Totals] = {}
  per_drive = []
  for drive, _, by_key in drives:
    own = {}
    for key, t in by_key.items():
      parts = tuple(key.split(KEY_SEPARATOR))
      who = parts[4] if len(parts) > 4 else ''
      if who == 'driver' or (who in modes and (window is None or drive in window)):
        own[parts] = t
        contexts.setdefault(parts, Totals()).add_totals(t)
    per_drive.append(own)
  c = compare(contexts, modes)
  return replace(c, saving_range=saving_range(per_drive, modes)) if spread and c.ready else c


def stored_comparison(root=None, modes: tuple[str, ...] = COMMA_MODES, spread: bool = True,
                      pitch_zero: float | None = None) -> Comparison:
  from openpilot.starpilot.efficiency.store import load_drives
  return compare_drives(load_drives(root, warm_only=True, pitch_zero=pitch_zero), modes, spread=spread)


def range_text(c: Comparison) -> str:
  """The saving's range as whole percents for a headline: '4-15', or '-3 to 7' when it spans zero; '' without one.
  Written the way the headline words the saving (a comma that uses more reads as positive percents of more)."""
  if c.saving_range is None or c.comma_saving is None:
    return ''
  low, high = (round(100 * x) for x in c.saving_range)
  if low < 0 < high:
    return f'{low} to {high}' if c.comma_saving >= 0 else f'{-high} to {-low}'
  return f'{low}-{high}' if c.comma_saving >= 0 else f'{-high}-{-low}'


def headline(c: Comparison) -> str:
  """Short text for the settings tile, e.g. 'comma saves 10% (4-15) fuel · 49 mi' (the range only where one is known)."""
  if not c.ready:
    return f"collecting: {c.matched_miles:.1f} of {MIN_MATCHED_MILES:g} matched mi"
  saving = c.comma_saving
  spread = f' ({range_text(c)})' if c.saving_range is not None else ''
  wording = f"comma {'saves' if saving >= 0 else 'uses'} {abs(saving):.0%}{spread} {'fuel' if saving >= 0 else 'more fuel'}"
  return f"{wording} · {c.matched_miles:.0f} mi"


def tank_drives(drives: list, tank) -> set[str] | None:
  """The drive ids of the current tank, or None when no fill-up has been seen (then every drive counts)."""
  if tank is None or tank.miles_since_fill is None:
    return None
  if tank.fill_drive:
    return {drive for drive, _, _ in drives if drive >= tank.fill_drive}
  # a fill-up recorded before fill_drive existed: walk back from the newest drive over the miles since it
  ids, miles = set(), 0.0
  for drive, distance, _ in reversed(drives):
    if miles >= tank.miles_since_fill - TANK_MATCH_SLACK_MI:
      break
    ids.add(drive)
    miles += distance / METERS_PER_MILE
  return ids


def tank_comparison(root=None, tank=None, modes: tuple[str, ...] = COMMA_MODES, until: str | None = None,
                    spread: bool = False, pitch_zero: float | None = None) -> Comparison:
  """Every stored drive for the driver, only the current tank's drives for the comma. until: the drive a fill-up was
  seen in, when the tank that just ended is asked for: the comma's driving from that drive on belongs to the next
  tank. spread: also the saving's range by drive (off for the settings tile: it is drawn in the UI process, and the
  resampling is not worth its time there)."""
  from openpilot.starpilot.efficiency.store import load_drives
  drives = load_drives(root, warm_only=True, pitch_zero=pitch_zero)
  before = [d for d in drives if until is None or d[0] < until]
  window = tank_drives(before, tank)
  if window is None and until is not None:
    window = {drive for drive, _, _ in before}
  return compare_drives(drives, modes, window, spread=spread)


def _history_path(root) -> Path:
  from openpilot.starpilot.efficiency.store import default_root
  return (default_root() if root is None else Path(root)) / TANK_HISTORY


def load_tank_history(root=None) -> list[dict]:
  try:
    doc = json.loads(_history_path(root).read_text())
    return [x for x in doc if isinstance(x, dict)] if isinstance(doc, list) else []
  except (OSError, ValueError):
    return []


def record_finished_tank(root, tank, now: float | None = None, filled_drive: str | None = None) -> dict | None:
  """At a fill-up: keep the tank that just ended (its comma against the driver), if the comma drove on it.
  filled_drive: the drive the fill-up was seen in. The entry is stamped with it and 'ended' is taken from it
  (2026-12-02): the fill is noticed in a drive's first seconds, before the comma's clock can be trusted (drives of
  2026-11-14 were dated 10-12), so 'ended' used to be whatever the clock read then and nothing said which drive the
  new tank began at. efficiencyd now calls this at the drive's first save, once the drive has its id."""
  c = tank_comparison(root, tank, until=filled_drive, spread=True)
  if c.comma_miles <= 0:
    return None
  seen = _when(filled_drive)
  entry = {'ended': time.strftime('%Y-%m-%d %H:%M', time.localtime(now if seen is None else seen)),
           'fill_drive': tank.fill_drive if tank else None, 'filled_drive': filled_drive,
           'tank_miles': round(tank.miles_since_fill, 1) if tank and tank.miles_since_fill is not None else None,
           'comma_miles': round(c.comma_miles, 1), 'matched_miles': round(c.matched_miles, 1), 'ready': c.ready,
           'comma_saving': round(c.comma_saving, 4) if c.comma_saving is not None else None,
           'saving_range': _rounded_range(c)}
  history = (load_tank_history(root) + [entry])[-MAX_TANK_HISTORY:]
  from openpilot.starpilot.efficiency.store import _atomic_write
  path = _history_path(root)
  path.parent.mkdir(parents=True, exist_ok=True)
  _atomic_write(path, history)
  return entry


def _rounded_range(c: Comparison) -> list[float] | None:
  return [round(x, 4) for x in c.saving_range] if c.saving_range is not None else None


def _when(text) -> float | None:
  """Seconds for a history 'ended' stamp ('2026-11-23 12:35') or a drive id ('20261123-123558-8252')."""
  for form, cut in (('%Y-%m-%d %H:%M', 16), ('%Y%m%d-%H%M%S', 15)):
    try:
      return time.mktime(time.strptime(str(text)[:cut], form))
    except (TypeError, ValueError):
      continue
  return None


def fill_time(entry: dict) -> float | None:
  """When a history entry's fill-up was seen: by the drive it was seen in where the entry says (its id is named once
  the clock is right), else by its 'ended' stamp."""
  seen = _when(entry.get('filled_drive')) if entry.get('filled_drive') else None
  return seen if seen is not None else _when(entry.get('ended'))


FILL_MATCH_S = 15 * 60   # a history entry this close to a receipt's fill is that fill


def repair_tank_history(root=None, pump_log: list[dict] | None = None) -> list[str]:
  """Rebuild the tank history around the pump receipts (tank.py --pump-gal), which are known real fills. An entry
  that 'ended' in the middle of a receipt's tank was never a fill (the range-jump detector logged four between
  2026-11-20 and 11-23): it goes. The entry of the real fill is recomputed over the whole tank, since the false
  fills had cut it short. Tanks without a receipt are left alone. Returns a line for everything changed."""
  from openpilot.starpilot.efficiency.store import _atomic_write, load_drives
  from openpilot.starpilot.efficiency.tank import load_pump_log
  root = _history_path(root).parent
  history, did = load_tank_history(root), []
  drives = load_drives(root, warm_only=True)
  for receipt in (load_pump_log(root) if pump_log is None else pump_log):
    since, filled = receipt.get('since_drive'), receipt.get('filled_drive')
    t0, t1 = _when(since), _when(filled)
    if t0 is None or t1 is None or t1 <= t0:
      continue
    keep, real = [], None
    for entry in history:
      t = fill_time(entry)
      if t is not None and t0 + FILL_MATCH_S < t < t1 - FILL_MATCH_S:
        did.append(f"removed a fill that never happened: {entry.get('ended')} ({entry.get('tank_miles')} mi 'tank')")
        continue
      if t is not None and abs(t - t1) <= FILL_MATCH_S:
        real = entry
      keep.append(entry)
    history = keep
    window = {drive for drive, _, _ in drives if since <= drive < filled}
    miles = sum(distance for drive, distance, _ in drives if drive in window) / METERS_PER_MILE
    c = compare_drives(drives, COMMA_MODES, window)
    fixed = {'ended': real['ended'] if real else time.strftime('%Y-%m-%d %H:%M', time.localtime(t1)), 'fill_drive': since,
             'filled_drive': filled, 'tank_miles': round(miles, 1), 'comma_miles': round(c.comma_miles, 1),
             'matched_miles': round(c.matched_miles, 1), 'ready': c.ready,
             'comma_saving': round(c.comma_saving, 4) if c.comma_saving is not None else None,
             'saving_range': _rounded_range(c), 'pump_gal': receipt.get('pump_gal')}
    if real is None:
      history.append(fixed)
      did.append(f"added the tank that ended {fixed['ended']}: {fixed['tank_miles']} mi")
    elif any(real.get(k) != v for k, v in fixed.items()):
      did.append(f"tank that ended {real.get('ended')}: {real.get('tank_miles')} mi -> {fixed['tank_miles']} mi over the whole tank")
      real.clear()
      real.update(fixed)
  if did:
    history.sort(key=lambda e: fill_time(e) or 0.0)
    _atomic_write(_history_path(root), history[-MAX_TANK_HISTORY:])
  return did


def tank_headline(root=None, tank=None) -> str:
  """Settings tile: this tank's comma against the driver's usual driving, and how the last finished tank ended."""
  c = tank_comparison(root, tank)
  if c.ready:
    saving = c.comma_saving
    now = f"this tank: comma {'saves' if saving >= 0 else 'uses'} {abs(saving):.0%}{'' if saving >= 0 else ' more'} · {c.comma_miles:.0f} mi"
  else:
    now = f"this tank: collecting {min(c.comma_miles, MIN_MATCHED_MILES):.1f} of {MIN_MATCHED_MILES:g} mi"
  last = next((x for x in reversed(load_tank_history(root)) if x.get('ready') and x.get('comma_saving') is not None), None)
  if last is not None:
    s = last['comma_saving']
    now += f"\nlast tank: {'saved' if s >= 0 else 'used'} {abs(s):.0%}{'' if s >= 0 else ' more'}"
  return now
