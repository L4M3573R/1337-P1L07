"""Self-learning fuel efficiency, report only: learns from the energy ledger what Pulse and Glide should do on this
car and reports it. Nothing here commands the car; the PC summary shows the result for review. (What drives the car
is the experiment engine in experiment_learn; the report names its mode, read from experiment.json.)

Fuel is always the BlueDriver's measured fuel with the hybrid battery change paid back (never the dash average), and
stretches the BlueDriver did not fully cover are left out. Everything stays inside the driver's time budget: at most
TIME_BUDGET_MIN_PER_HR extra minutes per hour of driving.

It learns three things:
1. EV cut-off: the highest speed at which a feather-light glide keeps the hybrid electric (any comma-controlled
   driving at that light load counts), instead of the fixed FEATHER_MAX_SPEED_MPS. It moves with the weather (a cold
   engine runs for heat: 97% electric at 60-62 mph in October logs, ~20% in November), so it is relearned on every run
   from the last EV_WINDOW_DAYS of drives, judged by the BlueDriver's engine rpm (0 = electric) where it covers enough
   light glides, else by the car's 0x595 power flow.
2. Where Pulse and Glide pays: per speed band, its fuel per mile against steady cruise on matching roads (grade,
   curves, traffic and drive mode), and the deepest glide band the time budget allows at that speed
   (never more than MAX_UNDER_MPH under the set speed).
3. Downhill carry: on open downhill stretches the comma drove, the energy spent regenerating or braking to hold the
   set speed, and what letting the car run up to DOWNHILL_OVER_MPH over the set speed would have kept, plus the time
   that wins back.
"""
from __future__ import annotations

import json
import math
import statistics
from datetime import date, datetime
from dataclasses import dataclass, field
from pathlib import Path

from openpilot.starpilot.controllers.coast import FEATHER_MAX_SPEED_MPS
from openpilot.starpilot.efficiency.experiment import DOWNHILL_CARRY_MPH
from openpilot.starpilot.efficiency.ledger import BATTERY_KWH, FLOW_LEN, GAL_PER_BATTERY_KWH, MPH

METERS_PER_MILE = 1609.344
TIME_BUDGET_MIN_PER_HR = 4.0  # the driver's budget: 4 extra minutes an hour, 2 per half hour (2026-11-15)
TIME_LIMIT_MIN_PER_HR = TIME_BUDGET_MIN_PER_HR
MAX_UNDER_MPH = 5.0
MIN_BAND_MPH = 1.0
DOWNHILL_OVER_MPH = DOWNHILL_CARRY_MPH  # what the experiments may carry over the set speed
STEADY_MODES = ('chill', 'experimental')
PULSE_GLIDE_MODE = 'pulse-glide'

# EV cut-off: flat-road accelerations (2 mph x 0.05 m/s^2 histogram bins) that a feather glide asks for.
FEATHER_BINS = (-0.10, -0.05)
EV_SHARE = 0.85  # electric at least this share of the time
MIN_BIN_SAMPLES = 200  # 10 s at 20 Hz in one 2 mph bin
EV_SCAN_FROM_MPH = 40.0
EV_WINDOW_DAYS = 14
# (source, histogram index of the electric count, index of the sample count) in the order they are tried
EV_SOURCES = (('bluedriver', 6, 5), ('power_flow', 1, 0))
EV_SOURCE_NAMES = {'bluedriver': 'BlueDriver engine rpm', 'power_flow': 'power flow', 'power_flow_all': 'power flow, all drives'}

# Pulse and Glide against steady cruise.
MIN_MILES_EACH = 1.0  # per side, per matched context
MIN_BAND_MILES = 5.0  # matched miles in a speed band before it gets a recommendation
MIN_SAVING = 0.02  # below this, the extra speed swings are not worth it

# Downhill carry. Estimates: energy put into the battery comes back at about this share, and a gallon of gasoline
# delivers about this much energy at the wheels through the hybrid powertrain (33.7 kWh at ~30%).
REGEN_ROUND_TRIP = 0.6
WHEEL_J_PER_GAL = 33.7 * 3.6e6 * 0.30
DEFAULT_MASS_KG = 1450.0


def band_depth_mph(set_mph: float, budget_min_per_hr: float = TIME_BUDGET_MIN_PER_HR) -> float:
  """Deepest glide band (mph under the set speed) the time budget allows. The car averages about halfway down the
  band, so the extra time is (depth / 2) / (set - depth / 2) of the trip."""
  if not math.isfinite(set_mph) or set_mph <= 0:
    return MIN_BAND_MPH
  f = budget_min_per_hr / 60.0
  return max(MIN_BAND_MPH, min(MAX_UNDER_MPH, 2.0 * set_mph * f / (1.0 + f)))


def band_time_cost(set_mph: float, depth_mph: float) -> float:
  """Extra minutes per hour a glide band this deep costs at this set speed."""
  avg = set_mph - depth_mph / 2.0
  return 60.0 * (set_mph / avg - 1.0) if avg > 0 else math.inf


def _feather_shares(flow: dict[str, list[float]], ev_index: int, n_index: int) -> tuple[dict[float, float], int]:
  """Electric share per speed bin over the feather-glide accelerations, and the samples counted."""
  by_speed: dict[float, list[float]] = {}
  for key, values in flow.items():
    try:
      speed, accel, _ = key.split('|')
      speed_bin, accel_bin = float(speed), round(float(accel), 2)
      samples, ev = float(values[n_index]), float(values[ev_index])
    except (ValueError, IndexError, TypeError):
      continue
    if accel_bin in FEATHER_BINS and samples > 0:
      entry = by_speed.setdefault(speed_bin, [0.0, 0.0])
      entry[0] += samples
      entry[1] += ev
  shares = {b: v[1] / v[0] for b, v in sorted(by_speed.items()) if v[0] >= MIN_BIN_SAMPLES}
  return shares, int(sum(v[0] for v in by_speed.values()))


def learn_ev_cutoff(flow: dict[str, list[float]], recent: dict[str, list[float]] | None = None, *,
                    window_days: float | None = None, ambient_c: float | None = None) -> dict:
  """flow: 'speed|accel|phase' -> the ledger's FLOW_LEN numbers over all drives; recent: the same over the last
  window_days. The recent drives' BlueDriver engine readings are tried first, then their power flow, then all drives'
  power flow: the first that covers at least two speed bins from EV_SCAN_FROM_MPH decides."""
  tries = [(name, recent, ev_i, n_i) for name, ev_i, n_i in EV_SOURCES] if recent is not None else []
  tries.append(('power_flow_all', flow, 1, 0))
  for attempt in tries:
    source = attempt[0]
    shares, samples = _feather_shares(*attempt[1:])
    scanned = [(b, sh) for b, sh in shares.items() if b >= EV_SCAN_FROM_MPH]
    if len(scanned) >= 2:
      break
  windowed = source != 'power_flow_all'
  out = {'current_mph': round(FEATHER_MAX_SPEED_MPS / MPH, 1), 'learned_mph': None, 'at_least': False, 'status': 'collecting',
         'samples': samples, 'ev_share_by_mph': {f'{b:g}': round(sh, 3) for b, sh in shares.items()}, 'source': source,
         'window_days': window_days if windowed else None, 'ambient_c': ambient_c if windowed else None,
         'best_mph': None, 'best_share': None}
  if len(scanned) < 2:
    return out
  best = max(scanned, key=lambda x: x[1])
  out['best_mph'], out['best_share'] = best[0], round(best[1], 3)
  good = 0
  for speed_bin, share in scanned:
    if share < EV_SHARE:
      if good >= 2:  # electric below this bin, the engine starts in it
        out['learned_mph'], out['status'] = speed_bin, 'learned'
      else:
        out['status'] = 'engine_on'  # no electric light glide from EV_SCAN_FROM_MPH up
      return out
    good += 1
  out['learned_mph'], out['at_least'], out['status'] = scanned[-1][0] + 2.0, True, 'learned'  # electric all the way up
  return out


def _adjusted_gal(record: dict) -> float | None:
  gal = record.get('obd_gal')
  if not isinstance(gal, (int, float)):
    return None
  soc_d = record.get('soc_d') if isinstance(record.get('soc_d'), (int, float)) else 0.0
  return gal - soc_d / 100.0 * BATTERY_KWH * GAL_PER_BATTERY_KWH


@dataclass
class _Side:
  meters: float = 0.0
  seconds: float = 0.0
  gal: float = 0.0

  def add(self, record: dict, gal: float) -> None:
    self.meters += float(record['m'])
    self.seconds += float(record['dur'])
    self.gal += gal

  @property
  def miles(self) -> float:
    return self.meters / METERS_PER_MILE


@dataclass
class _Band:
  pg_miles: float = 0.0
  pg_gal: float = 0.0  # Pulse and Glide's fuel on the matched miles
  steady_gal: float = 0.0  # steady cruise's fuel on the same miles, at its own rate
  pg_hours: float = 0.0
  steady_hours: float = 0.0
  contexts: int = 0
  speed_m: list = field(default_factory=lambda: [0.0, 0.0])  # metres, seconds of steady cruise (its mean speed)


def learn_bands(records: list[dict], budget_min_per_hr: float = TIME_BUDGET_MIN_PER_HR) -> dict:
  """Per speed band: Pulse and Glide's battery-adjusted measured fuel against steady cruise on matching roads."""
  sides: dict[tuple, dict[str, _Side]] = {}
  for r in records:
    side = 'pg' if r.get('mode') == PULSE_GLIDE_MODE else 'steady' if r.get('mode') in STEADY_MODES else None
    gal, ctx = _adjusted_gal(r), r.get('ctx')
    if side is None or gal is None or not isinstance(ctx, list) or len(ctx) < 4 or not r.get('m') or not r.get('dur'):
      continue
    key = tuple(ctx[:4]) + (r.get('drive_mode') or 'unknown',)
    sides.setdefault(key, {}).setdefault(side, _Side()).add(r, gal)
  bands: dict[str, _Band] = {}
  for key, pair in sides.items():
    pg, steady = pair.get('pg'), pair.get('steady')
    if pg is None or steady is None or pg.miles < MIN_MILES_EACH or steady.miles < MIN_MILES_EACH:
      continue
    if pg.gal <= 0 or steady.gal <= 0:
      continue
    b = bands.setdefault(key[0], _Band())
    b.pg_miles += pg.miles
    b.pg_gal += pg.gal
    b.steady_gal += steady.gal / steady.miles * pg.miles
    b.pg_hours += pg.seconds / 3600.0
    b.steady_hours += steady.seconds / steady.meters * pg.meters / 3600.0  # steady cruise's time for the same miles
    b.contexts += 1
    b.speed_m[0] += steady.meters
    b.speed_m[1] += steady.seconds
  out = {}
  for name, b in sorted(bands.items()):
    entry = {'matched_miles': round(b.pg_miles, 2), 'contexts': b.contexts, 'saving': None, 'measured_time_cost_min_per_hr': None,
             'recommend': 'collecting', 'depth_mph': None, 'planned_time_cost_min_per_hr': None}
    if b.pg_miles >= MIN_BAND_MILES:
      saving = 1.0 - b.pg_gal / b.steady_gal
      set_mph = b.speed_m[0] / b.speed_m[1] / MPH if b.speed_m[1] > 0 else 0.0
      entry['saving'] = round(saving, 3)
      entry['measured_time_cost_min_per_hr'] = round(60.0 * (b.pg_hours / b.steady_hours - 1.0), 2) if b.steady_hours > 0 else None
      if saving >= MIN_SAVING:
        depth = band_depth_mph(set_mph, budget_min_per_hr)
        entry.update(recommend='pulse-glide', depth_mph=round(depth, 1), planned_time_cost_min_per_hr=round(band_time_cost(set_mph, depth), 2))
      else:
        entry['recommend'] = 'steady cruise'
    out[name] = entry
  return out


def learn_downhill(drives: list[list[dict]], mass_kg: float = DEFAULT_MASS_KG) -> dict:
  """Energy the comma spent holding the set speed on open downhill road, and what running up to DOWNHILL_OVER_MPH
  over it would have kept. Consecutive downhill stretches are one hill: the speed headroom is used once per hill."""
  dv = DOWNHILL_OVER_MPH * MPH
  hills = kept_j = gained_s = comma_m = 0.0
  for records in drives:
    hill: list[dict] = []
    for r in records + [None]:
      if r is not None and r.get('mode') in STEADY_MODES + (PULSE_GLIDE_MODE,):
        comma_m += float(r.get('m') or 0.0)
      ctx = r.get('ctx') if r is not None else None
      downhill = (r is not None and r.get('mode') in STEADY_MODES + (PULSE_GLIDE_MODE,) and isinstance(ctx, list) and len(ctx) >= 4
                  and ctx[1] == 'downhill' and ctx[3] == 'open road' and ctx[2] != 'curvy')
      if downhill:
        hill.append(r)
        continue
      if hill:
        meters = sum(float(h.get('m') or 0.0) for h in hill)
        seconds = sum(float(h.get('dur') or 0.0) for h in hill)
        dumped = sum((1.0 - REGEN_ROUND_TRIP) * float(h.get('regen_j') or 0.0) + float(h.get('fric_j') or 0.0) for h in hill)
        v = meters / seconds if seconds > 0 else 0.0
        if dumped > 0 and v > 0:
          hills += 1
          kept_j += min(dumped, mass_kg * v * dv)
          gained_s += meters / v - meters / (v + dv / 2.0)  # the speed builds up over the hill: about half dv on average
        hill = []
  comma_mi = comma_m / METERS_PER_MILE
  gal = kept_j / WHEEL_J_PER_GAL
  return {'over_mph': DOWNHILL_OVER_MPH, 'hills': int(hills), 'comma_miles': round(comma_mi, 1), 'est_gal_saved': round(gal, 6),
          'gal_per_100mi': round(100.0 * gal / comma_mi, 5) if comma_mi > 0 else None, 'time_won_s': round(gained_s, 1)}


def learn(drives: list[list[dict]], flow: dict[str, list[float]], mass_kg: float = DEFAULT_MASS_KG,
          budget_min_per_hr: float = TIME_BUDGET_MIN_PER_HR, recent_flow: dict[str, list[float]] | None = None,
          window_days: float | None = None, ambient_c: float | None = None) -> dict:
  records = [r for rs in drives for r in rs if isinstance(r, dict)]
  return {'mode': 'report_only', 'time_budget_min_per_hr': budget_min_per_hr, 'max_under_mph': MAX_UNDER_MPH,
          'ev_cutoff': learn_ev_cutoff(flow, recent_flow, window_days=window_days, ambient_c=ambient_c),
          'bands': learn_bands(records, budget_min_per_hr),
          'downhill': learn_downhill([[r for r in rs if isinstance(r, dict)] for rs in drives], mass_kg)}


def _drive_date(doc: dict) -> date | None:
  """The drive id starts with its local date, YYYYMMDD."""
  try:
    return datetime.strptime(str(doc.get('drive', ''))[:8], '%Y%m%d').date()
  except ValueError:
    return None


def _add_flow(into: dict[str, list[float]], flow) -> None:
  for key, values in (flow or {}).items():
    try:
      entry = into.setdefault(key, [0.0] * FLOW_LEN)
      for i, value in enumerate(values[:FLOW_LEN]):
        entry[i] += float(value)
    except (ValueError, TypeError):
      continue


def learn_stored(root: Path, mass_kg: float = DEFAULT_MASS_KG, window_days: float = EV_WINDOW_DAYS,
                 pitch_zero: float | None = None) -> dict:
  """From a folder of drive files (the comma's efficiency/drives, or the PC copy of them), oldest first. The EV
  cut-off also gets the last window_days of drives (counted back from the newest drive, so a PC copy reads the same).
  The stretches' grade classes (matched roads, the downhill carry) are brought onto pitch_zero (store.regrade; None:
  the zero the judge stored under this root)."""
  from openpilot.starpilot.efficiency.store import VERSION, regrade, rescale, stored_pitch_zero
  zero = stored_pitch_zero(root) if pitch_zero is None else pitch_zero
  drives, flow, dated = [], {}, []
  paths = sorted((root / 'drives').glob('*.json'), key=lambda p: p.stat().st_mtime)
  for path in paths:
    try:
      doc = rescale(json.loads(path.read_text()))
    except (OSError, ValueError):
      continue
    if not isinstance(doc, dict) or doc.get('version') != VERSION:
      continue
    regrade(doc, zero)
    stretches = list(doc.get('stretches') or [])
    drives.append(stretches)
    _add_flow(flow, doc.get('flow'))
    if (day := _drive_date(doc)) is not None:
      dated.append((day, doc.get('flow'), stretches))
  recent, ambient = None, None
  if dated:
    newest = max(day for day, _, _ in dated)
    recent = {}
    temps = []
    for day, drive_flow, stretches in dated:
      if (newest - day).days < window_days:
        _add_flow(recent, drive_flow)
        temps += [s['ambient_c'] for s in stretches if isinstance(s, dict) and isinstance(s.get('ambient_c'), (int, float))]
    ambient = round(statistics.median(temps), 1) if temps else None
  result = learn(drives, flow, mass_kg, recent_flow=recent, window_days=window_days if recent is not None else None,
                 ambient_c=ambient)
  result['engine'] = stored_engine(root)
  return result


ENGINE_NAMES = {'dials': 'the learned dials drive', 'shadow': 'fixed variants drive, the dials only log',
                'presets': 'presets drive'}


def stored_engine(root: Path) -> str | None:
  """The comma's experiment engine from its experiment.json, or None when there is no copy of it (unknown, rather than
  the engine's own 'shadow' default for a missing file)."""
  if not (root / 'experiment.json').is_file():
    return None
  from openpilot.starpilot.efficiency.experiment_learn import engine
  return engine(root)


def report_lines(result: dict) -> list[str]:
  """Plain-language summary for the terminal."""
  driving = ENGINE_NAMES.get(result.get('engine'), 'unknown, no experiment.json copy')
  lines = [f"Fuel experiments on the comma: {result.get('engine') or 'unknown'} ({driving}), "
           + f"budget {result['time_budget_min_per_hr']:g} min/hr",
           "Efficiency learner (report only: the recommendations below do not drive the car):"]
  ev = result['ev_cutoff']
  where = EV_SOURCE_NAMES.get(ev.get('source'), 'power flow')
  if ev.get('window_days'):
    where += f", last {ev['window_days']:g} days"
  if ev.get('ambient_c') is not None:
    where += f", ~{ev['ambient_c']:g} C outside"
  if ev.get('status') == 'engine_on':
    best = f"best {ev['best_share']:.0%} electric at {ev['best_mph']:g} mph"
    lines.append(f"  EV cut-off: the engine runs in light glides from {EV_SCAN_FROM_MPH:g} mph ({best}; "
                 + f"fixed at {ev['current_mph']:g} mph; {where})")
  elif ev['learned_mph'] is None:
    lines.append(f"  EV cut-off: collecting ({ev['samples']} light-glide samples; fixed at {ev['current_mph']:g} mph)")
  else:
    lines.append(f"  EV cut-off: {'at least ' if ev['at_least'] else ''}{ev['learned_mph']:g} mph learned "
                 + f"(fixed at {ev['current_mph']:g} mph; {where})")
  if not result['bands']:
    lines.append('  Pulse and Glide vs steady cruise: no matched miles yet')
  for band, b in result['bands'].items():
    if b['recommend'] == 'collecting':
      lines.append(f"  {band}: collecting ({b['matched_miles']:.1f} of {MIN_BAND_MILES:g} matched mi)")
    else:
      line = f"  {band}: Pulse and Glide {'saves' if b['saving'] >= 0 else 'costs'} {abs(b['saving']):.0%} -> {b['recommend']}"
      if b['depth_mph'] is not None:
        line += f", band {b['depth_mph']:g} mph under (about {b['planned_time_cost_min_per_hr']:.1f} min/hr)"
      lines.append(line)
  d = result['downhill']
  if d['hills']:
    kept = f"would keep ~{d['est_gal_saved']:.3f} gal ({d['gal_per_100mi']:.3f} gal/100 mi)"
    lines.append(f"  Downhill +{d['over_mph']:g} mph: {d['hills']} hills, {kept} and win back {d['time_won_s']:.0f} s")
  else:
    lines.append('  Downhill carry: no open downhill stretches held at speed yet')
  return lines
