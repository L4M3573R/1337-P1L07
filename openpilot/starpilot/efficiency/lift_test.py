"""The lift test: does a full lift at the start of a highway glide put the car in EV sooner, and does it save fuel?

The driver, 2026-12-03: "I wanted it to test the lift off and see if that'd help put the car in EV before gliding."
The logs say it should (coast.py: a full lift stopped the engine in 62 % of light-load stretches at 63-66 mph, a light
request like the feather in 25 %), but those were stretches of ordinary driving, not Pulse and Glide. So it is tested
on the car: each of the learner's glides is drawn lift or no lift (the plain glide, as every glide before), in
shuffled blocks so neither side always follows the other, and each cycle - a glide and the pulse that brings the
speed back - is written to lift_test.jsonl. Every speed group is its own test with its own result (the driver:
"the lift might work better at other speeds as well"): the engine stops far more readily at 40 mph than at 65.

  t        wall time the glide began
  ctx      the speed group ('25-30', '30-45', '45-60', '60+'); a record without it is the highway's
  lift     this glide began with the full lift
  band     the band (mph); v0, v1: speed (mph) where the glide began and ended
  glide_s  how long the glide lasted
  on0      the engine was running when the glide began (None: no reading)
  off_s    seconds into the glide when the engine stopped (None: it never did); off_v: the speed (mph) there,
           which is where the glide's band is counted from (coast.PulseGlideTuning.anchor)
  ev_s     seconds of the glide with the engine stopped
  read     the engine was read through the whole glide; src: from the car's own power-flow mode ('car', what the
           glide acts on: hybrid.EngineWatch) or the BlueDriver's rpm alone ('obd')
  obd_off_s  seconds into the glide when the BlueDriver's rpm read 0 (the engine really stopped turning)
  cycle_s, m, fuel_g, soc_d   the whole cycle to the next glide: seconds, meters, grams of fuel, battery points
           (absent when the cycle did not end in the next glide, or a reading was missing on the way)

The fuel is the BlueDriver's; without it the glides still run on the car's signal, but no fuel is written down.

Used, per speed group: once both sides have MIN_CYCLES whole cycles, the side that burns MIN_GAIN less fuel per mile (charge counted
as fuel, as everywhere in the ledger) with CONFIDENCE gets three glides in four; the other keeps one in four, so the
answer is checked for as long as the car drives. Until then it stays half and half.
"""
from __future__ import annotations

import itertools
import json
import math
import random
import statistics
import time
from pathlib import Path

from openpilot.starpilot.efficiency.ledger import BATTERY_KWH, GAL_PER_BATTERY_KWH
from openpilot.starpilot.obd.bluedriver import GRAMS_PER_GALLON

FILE = 'lift_test.jsonl'
MPH = 0.44704
GRAMS_PER_SOC_POINT = BATTERY_KWH * GAL_PER_BATTERY_KWH / 100.0 * GRAMS_PER_GALLON
MIN_CYCLES = 20                       # whole cycles per side before the result is used
MIN_GAIN = 0.03                       # as the dials: 3 % less fuel
CONFIDENCE = 0.95
WINNER_SHARE = 0.75                   # the better side's share of glides; the rest keeps testing
MAX_GLIDE_S = 180.0                   # longer than this is not one glide (a hill, a stale state): not written down
MAX_CYCLE_S = 300.0
FULL_GLIDE = 0.5                      # a glide that fell through at least this share of its band ran its course
KEEP_RECORDS = 1200                   # the newest this many decide; the file is cut back to them now and then
TRIM_BYTES = 512 * 1024
HIGHWAY = '60+'


def _number(x) -> bool:
  return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


class Recorder:
  """Draws each glide's side and measures its cycle. step() runs every planner cycle; it returns a finished record
  (a dict for the file) when a glide's cycle has ended."""

  def __init__(self, share: float = 0.5, rng: random.Random | None = None, ctx: str = HIGHWAY):
    self.share = share   # of glides that lift
    self.ctx = ctx       # the speed group this recorder tests
    self.rng = rng if rng is not None else random.Random()
    self.block: list[bool] = []
    self.lift = self._draw()   # the side of the next glide (held from the end of one glide through the next)
    self.cycle: dict | None = None
    self.gliding = False
    self.last_now: float | None = None

  def _draw(self) -> bool:
    if not self.block:
      lifts = {0.5: 1, WINNER_SHARE: 3, 1.0 - WINNER_SHARE: 1}.get(self.share, 1)
      size = 2 if self.share == 0.5 else 4
      self.block = [True] * lifts + [False] * (size - lifts)
      self.rng.shuffle(self.block)
    return self.block.pop()

  def _close(self, whole: bool, fuel_g, soc) -> dict | None:
    c, self.cycle = self.cycle, None
    if c is None or c['gliding'] or not 0.0 < c['glide_s'] <= MAX_GLIDE_S:
      return None   # the glide itself was cut short: says nothing about the engine
    out = {'t': round(c['t'], 1), 'ctx': self.ctx, 'lift': c['lift'], 'band': round(c['band'] / MPH, 2), 'v0': round(c['v0'] / MPH, 1),
           'v1': round(c['v1'] / MPH, 1), 'glide_s': round(c['glide_s'], 1), 'on0': c['on0'],
           'off_s': None if c['off_s'] is None else round(c['off_s'], 1),
           'off_v': None if c['off_v'] is None else round(c['off_v'] / MPH, 1), 'ev_s': round(c['ev_s'], 1),
           'read': c['read']}
    if c['src'] is not None:
      out.update(src=c['src'], obd_off_s=None if c['obd_off_s'] is None else round(c['obd_off_s'], 1))
    if (whole and c['fuel_ok'] and _number(fuel_g) and _number(c['fuel0']) and fuel_g >= c['fuel0'] and
        _number(soc) and _number(c['soc0']) and c['s'] <= MAX_CYCLE_S and c['m'] > 0):
      out.update(cycle_s=round(c['s'], 1), m=round(c['m'], 1), fuel_g=round(fuel_g - c['fuel0'], 3),
                 soc_d=round(soc - c['soc0'], 2))
    return out

  def step(self, now: float, *, active: bool, coasting: bool, band_mps: float, v_ego: float, engine_on: bool | None,
           fuel_g: float | None, soc: float | None, wall: float | None = None,
           obd_engine_on: bool | None | str = 'same', source: str | None = None) -> dict | None:
    """active: the learner's Pulse and Glide is driving in this speed group; coasting: it is in a glide. engine_on: what the
    glide acts on; obd_engine_on: the BlueDriver's rpm alone (left out: the same reading)."""
    obd = engine_on if isinstance(obd_engine_on, str) else obd_engine_on
    dt = min(max(now - self.last_now, 0.0), 0.2) if self.last_now is not None else 0.0
    self.last_now = now
    coasting = bool(active and coasting)
    done = None
    if not active:
      self.gliding = False
      return self._close(False, None, None) if self.cycle is not None else None
    if coasting and not self.gliding:
      # a glide begins: the cycle before it ends here, at the same speed it began
      done = self._close(True, fuel_g, soc)
      self.cycle = {'t': time.time() if wall is None else wall, 'lift': self.lift, 'band': band_mps, 'v0': v_ego,
                    'v1': v_ego, 'glide_s': 0.0, 'on0': engine_on, 'off_s': None, 'off_v': None, 'ev_s': 0.0,
                    'read': engine_on is not None, 'gliding': True, 's': 0.0, 'm': 0.0, 'fuel0': fuel_g, 'soc0': soc,
                    'fuel_ok': obd is not None, 'src': source, 'obd_off_s': None}
    elif not coasting and self.gliding:
      if self.cycle is not None:
        self.cycle['gliding'] = False
      self.lift = self._draw()   # the next glide's side, set a whole pulse before it begins
    self.gliding = coasting
    c = self.cycle
    if c is not None:
      c['s'] += dt
      c['m'] += max(v_ego, 0.0) * dt
      c['fuel_ok'] &= obd is not None   # no reading: the BlueDriver dropped out, its fuel has a hole
      if c['gliding']:
        c['glide_s'] += dt
        c['v1'] = v_ego
        c['read'] &= engine_on is not None
        if engine_on is False:
          c['ev_s'] += dt
          if c['off_s'] is None:
            c['off_s'], c['off_v'] = c['glide_s'], v_ego
        if obd is False and c['obd_off_s'] is None:
          c['obd_off_s'] = c['glide_s']
      if c['s'] > MAX_CYCLE_S + MAX_GLIDE_S:
        self.cycle = None   # never closed: not a cycle
    return done


# ---------- the file ----------
def load(path: Path, keep: int = KEEP_RECORDS) -> list[dict]:
  """The newest records; a torn or foreign line is skipped."""
  try:
    with open(path, 'rb') as f:
      f.seek(0, 2)
      size = f.tell()
      f.seek(max(size - TRIM_BYTES, 0))
      lines = f.read().decode('utf-8', 'replace').splitlines()
  except OSError:
    return []
  out = []
  for line in lines[1 if size > TRIM_BYTES else 0:]:
    try:
      doc = json.loads(line)
    except ValueError:
      continue
    if (isinstance(doc, dict) and isinstance(doc.get('lift'), bool) and _number(doc.get('glide_s')) and
        _number(doc.get('band')) and _number(doc.get('v0')) and _number(doc.get('v1'))):
      out.append(doc)
  return out[-keep:]


def append(path: Path, record: dict) -> None:
  """One line more (no sync: a line lost to a power cut is one glide of hundreds). Past TRIM_BYTES the file is cut
  back to the newest records first."""
  path.parent.mkdir(parents=True, exist_ok=True)
  try:
    if path.stat().st_size > 2 * TRIM_BYTES:
      from openpilot.starpilot.background_io import write_synced
      write_synced(path, ''.join(json.dumps(r) + '\n' for r in load(path)))
  except OSError:
    pass
  with open(path, 'a') as f:
    f.write(json.dumps(record) + '\n')


_WRITES = itertools.count()


def append_later(path: Path, record: dict) -> None:
  """From plannerd's loop: the write happens on the background thread."""
  from openpilot.starpilot.background_io import SAVER
  SAVER.submit(f'{path}#{next(_WRITES)}', lambda: append(path, record))   # its own key: the saver keeps one job per key


# ---------- what it says ----------
def context_of(r: dict) -> str:
  return r['ctx'] if isinstance(r.get('ctx'), str) else HIGHWAY


def contexts(records: list[dict]) -> list[str]:
  """The speed groups with records, slowest first."""
  return sorted({context_of(r) for r in records}, key=lambda c: float(c.rstrip('+').split('-')[0]) if c[:1].isdigit() else 1e9)


def _full(r: dict) -> bool:
  return r['v0'] - r['v1'] >= FULL_GLIDE * r['band']


def _fuel_per_mile(r: dict) -> float | None:
  """Grams per mile over the whole cycle, charge gained counted as fuel banked; None when the cycle is not whole."""
  if not all(_number(r.get(k)) for k in ('fuel_g', 'soc_d', 'm', 'cycle_s')) or r['m'] < 100.0 or not _full(r):
    return None
  return (r['fuel_g'] - r['soc_d'] * GRAMS_PER_SOC_POINT) / (r['m'] / 1609.344)


def side_summary(records: list[dict], lift: bool, ctx: str = HIGHWAY) -> dict:
  mine = [r for r in records if r['lift'] is lift and context_of(r) == ctx]
  # the engine question: glides that began with the engine running, read all the way, and ran their course
  glides = [r for r in mine if r.get('read') and r.get('on0') is True and _full(r)]
  stopped = [r for r in glides if _number(r.get('off_s'))]
  cycles = [x for x in (_fuel_per_mile(r) for r in mine) if x is not None]
  grams = sum(r['fuel_g'] - r['soc_d'] * GRAMS_PER_SOC_POINT for r in mine if _fuel_per_mile(r) is not None)
  miles = sum(r['m'] for r in mine if _fuel_per_mile(r) is not None) / 1609.344
  return {'glides': len(glides), 'stopped': len(stopped),
          'stopped_share': len(stopped) / len(glides) if glides else None,
          'median_off_s': statistics.median(r['off_s'] for r in stopped) if stopped else None,
          'median_ev_s': statistics.median(r['ev_s'] for r in stopped) if stopped else None,
          'ev_share': (sum(r['ev_s'] for r in glides) / sum(r['glide_s'] for r in glides)) if glides else None,
          'median_glide_s': statistics.median(r['glide_s'] for r in glides) if glides else None,
          'cycles': len(cycles), 'g_per_mile': grams / miles if miles > 0 else None, '_per_cycle': cycles}


def verdict(records: list[dict], ctx: str = HIGHWAY) -> dict:
  """One speed group's result: {'result': 'testing' | 'lift' | 'feather' | 'no difference', 'lift': {...},
  'feather': {...}, 'gain': the lift's fuel saving (share; negative: it costs fuel), 'sure': the chance the side
  ahead really is}."""
  lift, feather = side_summary(records, True, ctx), side_summary(records, False, ctx)
  a, b = lift.pop('_per_cycle'), feather.pop('_per_cycle')
  out = {'result': 'testing', 'lift': lift, 'feather': feather, 'gain': None, 'sure': None}
  if len(a) < 2 or len(b) < 2 or not lift['g_per_mile'] or not feather['g_per_mile'] or feather['g_per_mile'] <= 0:
    return out
  gain = 1.0 - lift['g_per_mile'] / feather['g_per_mile']
  se = math.sqrt(statistics.variance(a) / len(a) + statistics.variance(b) / len(b))
  diff = statistics.fmean(b) - statistics.fmean(a)   # positive: the lift burns less
  sure = 0.5 * (1.0 + math.erf(abs(diff) / (se * math.sqrt(2.0)))) if se > 0 else 1.0
  out.update(gain=gain, sure=sure)
  if len(a) < MIN_CYCLES or len(b) < MIN_CYCLES:
    return out
  if abs(gain) >= MIN_GAIN and sure >= CONFIDENCE and (gain > 0) == (diff > 0):
    out['result'] = 'lift' if gain > 0 else 'feather'
  elif len(a) >= 3 * MIN_CYCLES and len(b) >= 3 * MIN_CYCLES:
    out['result'] = 'no difference'
  return out


def lift_share(records: list[dict], ctx: str = HIGHWAY) -> float:
  """The share of this speed group's glides that lift from here on."""
  return {'lift': WINNER_SHARE, 'feather': 1.0 - WINNER_SHARE}.get(verdict(records, ctx)['result'], 0.5)


def describe(records: list[dict]) -> str:
  def line(name: str, s: dict) -> str:
    if not s['glides'] and not s['cycles']:
      return f'  {name}: no glides yet'
    engine = (f"engine stopped in {s['stopped']} of {s['glides']} glides"
              + (f" (median {s['median_off_s']:.1f} s in, then {s['median_ev_s']:.0f} s electric), electric "
                 f"{100 * s['ev_share']:.0f} % of the glide time, "
                 f"median glide {s['median_glide_s']:.1f} s" if s['stopped'] else '')) if s['glides'] else 'no glides read'
    fuel = (f"{s['g_per_mile']:.1f} g/mile over {s['cycles']} whole cycles" if s['g_per_mile'] is not None
            else 'no whole cycles yet')
    return f'  {name}: {engine}; {fuel}'

  lines = []
  for ctx in contexts(records) or [HIGHWAY]:
    v = verdict(records, ctx)
    lines += [f'{ctx} mph', line('lift', v['lift']), line('no lift', v['feather'])]
    if v['gain'] is not None:
      lines.append(f"  fuel: the lift {'saves' if v['gain'] >= 0 else 'costs'} {100 * abs(v['gain']):.1f} % "
                   f"({100 * v['sure']:.0f} % sure of the direction)")
    lines.append('  ' + {'testing': f'still testing (needs {MIN_CYCLES} whole cycles a side): half the glides lift',
                         'lift': 'the lift wins: three glides in four lift',
                         'feather': 'no lift wins: one glide in four lifts',
                         'no difference': 'no clear difference: half the glides lift'}[v['result']])
  return '\n'.join(lines)


if __name__ == '__main__':
  import sys
  from openpilot.starpilot.efficiency.experiment_host import efficiency_root
  print(describe(load(Path(sys.argv[1]) if len(sys.argv) > 1 else efficiency_root() / FILE)))
