"""Trip reports from the per-stretch records in the stored drive files (PC side; pure functions).

Every number uses measured BlueDriver fuel with the hybrid battery change paid back (battery-adjusted), and only
stretches the BlueDriver fully covered. Breakdowns: who drove, drive mode, tire pressure (compared within the same
outside-temperature band, since cold lowers both pressure and MPG), outside temperature and the car's map speed
limit as the road type. Fill-ups come from the tank level (BlueDriver PID 012F).
"""
from __future__ import annotations

import statistics
import math
from collections import defaultdict
from dataclasses import dataclass

from openpilot.starpilot.efficiency.compare import COMMA_MODES, METERS_PER_MILE
from openpilot.starpilot.efficiency.ledger import BATTERY_KWH, GAL_PER_BATTERY_KWH

TANK_GAL = 11.9  # Elantra Hybrid; pass the real size if it differs
FILL_JUMP_PCT = 25.0  # the tank level rising this much from one drive's end to the next drive's start is a fill-up (as tank.py)
MIN_BUCKET_MILES = 1.0


@dataclass
class Tally:
  meters: float = 0.0
  gal: float = 0.0  # battery-adjusted measured fuel
  seconds: float = 0.0
  ev_s: float = 0.0

  def add(self, rec: dict) -> None:
    gal = rec.get('obd_gal')
    if gal is None:
      return
    self.meters += rec.get('m') or 0.0
    self.gal += gal - (rec.get('soc_d') or 0.0) / 100.0 * BATTERY_KWH * GAL_PER_BATTERY_KWH
    self.seconds += rec.get('dur') or 0.0
    self.ev_s += (rec.get('ev') or 0.0) * (rec.get('dur') or 0.0)

  @property
  def miles(self) -> float:
    return self.meters / METERS_PER_MILE

  @property
  def mpg(self) -> float | None:
    return self.miles / self.gal if self.miles >= MIN_BUCKET_MILES and self.gal > 0 else None

  def row(self) -> dict:
    return {'miles': round(self.miles, 2), 'mpg': None if self.mpg is None else round(self.mpg, 1),
            'ev_share': round(self.ev_s / self.seconds, 3) if self.seconds > 0 else None}


def side(rec: dict) -> str | None:
  return 'you' if rec.get('mode') == 'driver' else 'comma' if rec.get('mode') in COMMA_MODES else None


def f_band(celsius: float | None, width: float = 10.0) -> str | None:
  if celsius is None or not math.isfinite(celsius):
    return None
  lo = math.floor((celsius * 9 / 5 + 32) / width) * width
  return f'{lo:.0f}-{lo + width:.0f}F'


def road_type(limit: int | None) -> str:
  if limit is None:
    return 'unknown'
  return 'city (<=30)' if limit <= 30 else 'arterial (35-45)' if limit <= 45 else 'divided (50-55)' if limit <= 55 else 'highway (60+)'


def drive_summary(t: float, records: list[dict], gas_price: float | None = None) -> dict:
  total, by_side, modes = Tally(), defaultdict(Tally), defaultdict(float)
  meters = seconds = 0.0
  tires, temps = [], []
  for r in records:
    meters += r.get('m') or 0.0
    seconds += r.get('dur') or 0.0
    total.add(r)
    if (s := side(r)) is not None:
      by_side[s].add(r)
    if r.get('drive_mode'):
      modes[r['drive_mode']] += (r.get('m') or 0.0) / METERS_PER_MILE
    if r.get('tire') is not None:
      tires.append(r['tire'])
    if r.get('ambient_c') is not None:
      temps.append(r['ambient_c'])
  levels = [r[k] for r in records for k in ('level0', 'level1') if r.get(k) is not None]
  out = {'t': t, 'miles': round(meters / METERS_PER_MILE, 2), 'minutes': round(seconds / 60, 1), **total.row(),
         'you': by_side['you'].row(), 'comma': by_side['comma'].row(), 'drive_mode_miles': {k: round(v, 2) for k, v in modes.items()},
         'tire_psi': round(sum(tires) / len(tires), 1) if tires else None,
         'ambient_f': round(sum(temps) / len(temps) * 9 / 5 + 32) if temps else None,
         'fuel_level': [levels[0], levels[-1]] if levels else None}
  if gas_price is not None and total.gal > 0:
    out['cost'] = round(total.gal * gas_price, 2)
  return out


def breakdowns(records: list[dict]) -> dict:
  """MPG by who drove, drive mode, temperature band, road type, and tire pressure within each temperature band."""
  tables: dict[str, dict] = defaultdict(lambda: defaultdict(Tally))
  for r in records:
    s = side(r)
    temp = f_band(r.get('ambient_c'))
    road = road_type(r.get('limit'))
    if s:
      tables['who'][s].add(r)
      tables['who_by_road'][f'{road} | {s}'].add(r)
    if r.get('drive_mode'):
      tables['drive_mode'][r['drive_mode']].add(r)
    if temp:
      tables['outside_temp'][temp].add(r)
    tables['road_type'][road].add(r)
    if r.get('tire') is not None and temp:
      tables['tire_psi_by_temp'][f"{temp} | {round(r['tire'])} psi"].add(r)
  return {name: {k: v.row() for k, v in sorted(t.items()) if v.mpg is not None} for name, t in tables.items()}


def drive_mode_comparison(records: list[dict], baseline: str = 'eco') -> dict:
  """Each drive mode against Eco on matching driving: same speed band, grade, curves, traffic and who drove.
  Eco's fuel per mile is compared with the mode's on Eco's miles in every context both covered."""
  cells: dict[tuple, dict[str, Tally]] = defaultdict(lambda: defaultdict(Tally))
  for r in records:
    if r.get('drive_mode') and r.get('ctx'):
      cells[tuple(r['ctx']) + (side(r),)][r['drive_mode']].add(r)
  out = {}
  for mode in sorted({m for c in cells.values() for m in c} - {baseline}):
    miles = base_gal = mode_gal = 0.0
    for c in cells.values():
      b, m = c.get(baseline), c.get(mode)
      if b is None or m is None or b.miles < 0.5 or m.miles < 0.5 or b.gal <= 0 or m.gal <= 0:
        continue
      miles += b.miles
      base_gal += b.gal
      mode_gal += m.gal / m.miles * b.miles
    out[mode] = {'matched_miles': round(miles, 1),
                 'fuel_vs_eco': round(mode_gal / base_gal - 1.0, 4) if miles >= 5.0 and base_gal > 0 else None}
  return out


def drive_levels(records: list[dict]) -> tuple[float, float] | None:
  """(level the drive started on, level it ended on), each the median of up to three stretch readings: one reading
  swings 20 points on a hill."""
  first = [r['level0'] for r in records if r.get('level0') is not None][:3]
  last = [r['level1'] for r in records if r.get('level1') is not None][-3:]
  if not first or not last:
    return None
  return statistics.median(first), statistics.median(last)


def fill_ups(drives: list[tuple[float, list[dict]]], tank_gal: float = TANK_GAL) -> list[dict]:
  """Fill-ups: a drive starting FILL_JUMP_PCT or more above the level the drive before it ended on. Tanks are filled
  with the car off, so only the step between two drives counts (until 2026-12-02 any 12-point rise between two
  readings did: 31 "fill-ups" in three days from fuel sloshing on hills)."""
  events, last = [], None
  for t, records in drives:
    levels = drive_levels(records)
    if levels is None:
      continue
    if last is not None and levels[0] - last >= FILL_JUMP_PCT:
      events.append({'t': t, 'from_pct': round(last, 1), 'to_pct': round(levels[0], 1),
                     'gallons_added': round((levels[0] - last) / 100 * tank_gal, 2)})
    last = levels[1]
  return events


def tank_check(drives: list[tuple[float, list[dict]]], tank_gal: float = TANK_GAL) -> dict | None:
  """Since the last fill-up: fuel by tank-level drop versus the BlueDriver's measured fuel (not battery-adjusted)."""
  readings, measured, last = [], 0.0, None
  for _, records in drives:
    levels = drive_levels(records)
    if levels is not None:
      if last is not None and levels[0] - last >= FILL_JUMP_PCT:
        readings, measured = [], 0.0  # a fill-up restarts the check
      readings += [levels[0], levels[1]]
      last = levels[1]
    measured += sum(r.get('obd_gal') or 0.0 for r in records)
  if len(readings) < 2 or readings[0] - readings[-1] < 5.0:
    return None
  by_level = (readings[0] - readings[-1]) / 100 * tank_gal
  return {'tank_gal': round(by_level, 3), 'measured_gal': round(measured, 3),
          'measured_vs_tank': round(measured / by_level, 3) if by_level > 0 else None}
