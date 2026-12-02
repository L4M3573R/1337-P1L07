#!/usr/bin/env python3
"""PC side of the fuel comparison: pull the comma's efficiency ledger and summarize it for a graph.

  python -m openpilot.starpilot.efficiency.pc_summary --host <comma ip> [--host <other ip>] [--out summary.json]

Copies /data/starpilot/efficiency/drives/*.json from the first reachable host into --data (default
./fuel_data), then writes per-drive MPG for the driver and the comma (BlueDriver, battery-adjusted), the
running averages, the matched comma-versus-driver comparison per comma mode, trip reports (per drive, MPG by
drive mode, tire pressure, outside temperature and road type, fill-ups and a tank-level fuel check) and the
latest BlueDriver health check, measured MPG by steady speed (speed_curve.py), and the shadow efficiency learner's
findings (learner.py), as JSON. With
<efficiency>/learner_ledger.json {"start": epoch s} on the comma, also the self-learner's own ledger: its drives from
that moment to the next fill-up, MPG per drive, running MPG and the matched comparison with the driver.
"""
import argparse
import json
import subprocess
import time
from pathlib import Path

from openpilot.starpilot.efficiency import coolant_backfill, compare, experiment_learn, learner, levers, speed_curve, trend, trips
from openpilot.starpilot.efficiency.store import regrade


def pull(hosts: list[str], local: Path, key: str) -> str | None:
  (local / 'drives').mkdir(parents=True, exist_ok=True)
  for host in hosts:
    r = subprocess.run(['rsync', '-a', '--timeout=20', '-e', f'ssh -i {key} -o BatchMode=yes -o ConnectTimeout=6',
                        f'comma@{host}:/data/starpilot/efficiency/drives/', f'{local}/drives/'], capture_output=True, text=True,
                       check=False)
    if r.returncode == 0:
      (local / 'bluedriver').mkdir(exist_ok=True)
      subprocess.run(['rsync', '-a', '--timeout=60', '-e', f'ssh -i {key} -o BatchMode=yes -o ConnectTimeout=6',
                      f'comma@{host}:/data/starpilot/bluedriver/drives/', f'{local}/bluedriver/'], capture_output=True,
                     check=False)
      for remote, name in (('/data/starpilot/bluedriver/health.json', 'health.json'),
                           ('/data/starpilot/efficiency/learner_ledger.json', 'learner_ledger.json'),
                           ('/data/starpilot/efficiency/tank_history.json', 'tank_history.json'),
                           ('/data/starpilot/efficiency/experiment.json', 'experiment.json'),
                           ('/data/starpilot/efficiency/pump_fills.json', 'pump_fills.json')):
        subprocess.run(['rsync', '-a', '--timeout=20', '-e', f'ssh -i {key} -o BatchMode=yes -o ConnectTimeout=6',
                        f'comma@{host}:{remote}', f'{local}/{name}'], capture_output=True, check=False)
      return host
  return None


def saving_text(c: dict) -> str:
  """One comparison entry of the summary as text: the saving with its 90 % range by drive, on how many matched miles."""
  if not c.get('ready') or c.get('comma_saving') is None:
    return f"not enough matched miles yet ({c.get('matched_miles', 0):.1f})"
  spread = c.get('saving_range')
  around = f" (90% of resampled drives: {spread[0]:+.1%} to {spread[1]:+.1%})" if spread else ' (no range: too few drives)'
  return f"comma {c['comma_saving']:+.1%} fuel saved{around} on {c['matched_miles']:.0f} matched mi"


def stored_drives(local: Path) -> list[tuple[float, list[dict]]]:
  from openpilot.starpilot.efficiency.store import rescale
  drives = []
  for path in (local / 'drives').glob('*.json'):
    try:
      doc = rescale(json.loads(path.read_text()))
      drives.append((path.stat().st_mtime, list(doc.get('stretches', []))))
    except (OSError, ValueError, TypeError):
      continue
  return sorted(drives, key=lambda d: d[0])


def learner_ledger(local: Path, points: list, pitch_zero: float | None = None) -> dict | None:
  """The self-learner's own ledger: comma-driven drives from the start mark to the next fill-up after it (the tank
  tracker's finished-tank record, the same fill-up that resets the fuel tile; the gauge-based fill guess is too noisy).
  The fill-up is placed by the drive it was seen in where the record names it ('filled_drive'): drives before that
  one are the ledger's. The record's 'ended' time is only used for older records (2026-12-02: it was the comma's clock
  a few seconds into the drive, which can still read an earlier day, so the ledger could end early or never)."""
  from openpilot.starpilot.efficiency.store import load_drives
  try:
    start = float(json.loads((local / 'learner_ledger.json').read_text())['start'])
  except (OSError, ValueError, TypeError, KeyError):
    return None
  fills = []   # (when, the drive the fill was seen in or None)
  try:
    for entry in json.loads((local / 'tank_history.json').read_text()):
      if isinstance(entry, dict) and (t := compare.fill_time(entry)) is not None:
        fills.append((t, entry.get('filled_drive') if isinstance(entry.get('filled_drive'), str) else None))
  except (OSError, ValueError, TypeError):
    pass
  end, end_drive = min(((t, d) for t, d in fills if t > start), key=lambda f: f[0], default=(None, None))
  saved = {}   # when each drive file was last saved -> its drive id (the points only carry the time)
  for path in (local / 'drives').glob('*.json'):
    try:
      saved[path.stat().st_mtime] = path.stem
    except OSError:
      continue

  def inside(t: float, drive: str | None = None) -> bool:
    if t < start:
      return False
    if end_drive is not None and drive is not None:
      return drive < end_drive
    return end is None or t < end

  rows, miles, gal = [], 0.0, 0.0
  for p in points:
    if inside(p.t, saved.get(p.t)) and p.comma_mi > 0 and p.comma_mpg:
      miles += p.comma_mi
      gal += p.comma_mi / p.comma_mpg
      rows.append({'date': time.strftime('%m-%d %H:%M', time.localtime(p.t)), 'comma_mi': round(p.comma_mi, 2),
                   'comma_mpg': round(p.comma_mpg, 1), 'running_mpg': round(miles / gal, 1)})
  window = {drive for t, drive in saved.items() if inside(t, drive)}
  c = compare.compare_drives(load_drives(local, warm_only=True, pitch_zero=pitch_zero), window=window)
  return {'start': time.strftime('%m-%d %H:%M', time.localtime(start)),
          'ended_at_fill': time.strftime('%m-%d %H:%M', time.localtime(end)) if end else None,
          'ended_before_drive': end_drive,
          'drives': rows, 'comma_miles': round(miles, 2), 'comma_mpg': round(miles / gal, 1) if gal else None,
          'vs_you': {'matched_miles': round(c.matched_miles, 2), 'ready': c.ready, 'comma_saving': c.comma_saving,
                     'saving_range': list(c.saving_range) if c.saving_range else None}}


def pump_tanks(local: Path) -> list[dict]:
  """Real tank MPG from the receipt gallons (tank.py --pump-gal): every mile the comma logged from the fill that began
  the tank up to the fill that ended it, over the pump gallons; who drove it; and how far the BlueDriver's own count
  of the tank's fuel is from the pump (scaled to all the tank's miles; it reads low)."""
  from openpilot.starpilot.efficiency.store import rescale
  from openpilot.starpilot.efficiency.tank import load_pump_log
  docs = []
  for path in sorted((local / 'drives').glob('*.json')):
    try:
      docs.append((path.stem, rescale(json.loads(path.read_text()))))
    except (OSError, ValueError, TypeError):
      continue
  out = []
  for entry in load_pump_log(local):
    since, filled, pump = entry.get('since_drive'), entry.get('filled_drive'), entry.get('pump_gal')
    if not since or not filled or not isinstance(pump, (int, float)) or pump <= 0:
      continue
    meters = obd_gal = obd_m = comma_m = driver_m = 0.0
    for name, doc in docs:
      if since <= name < filled:
        total = doc.get('total') or {}
        meters += float(total.get('distance') or 0.0)
        obd_gal += float(total.get('obd_fuel_gal') or 0.0)
        obd_m += float(total.get('obd_distance') or 0.0)
        for st in doc.get('stretches') or []:
          if st.get('mode') == 'driver':
            driver_m += float(st.get('m') or 0.0)
          else:
            comma_m += float(st.get('m') or 0.0)
    miles = meters / 1609.344
    bd_gal = obd_gal * meters / obd_m if obd_m > 0 else None
    out.append({'since': since, 'filled': filled, 'pump_gal': pump, 'miles': round(miles, 1),
                'mpg': round(miles / pump, 1) if miles > 0 else None,
                'comma_share': round(comma_m / (comma_m + driver_m), 3) if comma_m + driver_m > 0 else None,
                'bluedriver_gal': round(bd_gal, 2) if bd_gal else None,
                'bluedriver_reads_low': round(1.0 - bd_gal / pump, 3) if bd_gal else None})
  return out


FILL_LEVEL_SLACK_GAL = 0.5   # how much fuller or emptier one fill-up can stop than another (the gauge after the
                             # three fills so far: 96.5, 89.8 and 95.3 %, about 0.8 gal apart)


def pump_scale(tanks: list[dict]) -> dict | None:
  """How far the BlueDriver's fuel count is from the pump, from the receipts: {'scale': pump gallons per BlueDriver
  gallon, 'reads_low': the same as a share, 'plus_minus': how uncertain that share is, 'receipts': how many}. A
  BlueDriver MPG divided by 'scale' is the MPG the pump would show. None without a usable receipt.

  It is the total over all the receipts, not tank by tank. One receipt is what the tank burned only if both of its
  fills stopped at the same level, and they do not: the 11-23 fill stopped 6 points short of the fills around it, so
  that tank read 11 % low and the next one 18 %. Summed, a short fill between two tanks cancels; only the first and
  the last fill of each unbroken run of tanks still count, about FILL_LEVEL_SLACK_GAL each, a share that shrinks
  with every receipt. Comparisons between settings or drivers do not need any of this (both sides are measured the
  same way); every MPG figure on its own does."""
  usable = [t for t in tanks if t.get('bluedriver_gal') and t.get('pump_gal') and 0.8 <= t['pump_gal'] / t['bluedriver_gal'] <= 1.6]
  if not usable:   # outside that range a receipt or the tank's span is wrong
    return None
  pump, counted = sum(t['pump_gal'] for t in usable), sum(t['bluedriver_gal'] for t in usable)
  starts = {t.get('since') for t in usable}
  runs = sum(1 for t in usable if t.get('filled') not in starts)   # unbroken runs of tanks: each ends on a fill no tank starts from
  scale = pump / counted
  return {'scale': round(scale, 4), 'reads_low': round(1.0 - 1.0 / scale, 3),
          'plus_minus': round(FILL_LEVEL_SLACK_GAL * max(runs, 1) / pump, 3), 'receipts': len(usable),
          'pump_gal': round(pump, 3), 'bluedriver_gal': round(counted, 2)}


def summarize(local: Path, host: str | None, gas_price: float | None = None, tank_gal: float = trips.TANK_GAL) -> dict:
  points = trend.load_points(local)
  you, comma = [p.you_mpg for p in points], [p.comma_mpg for p in points]
  out = {
    'pulled_from': host, 'pulled_at': time.strftime('%Y-%m-%d %H:%M'),
    'drives': [{'t': p.t, 'date': time.strftime('%m-%d %H:%M', time.localtime(p.t)), 'you_mpg': p.you_mpg, 'comma_mpg': p.comma_mpg,
                'you_mi': round(p.you_mi, 2), 'comma_mi': round(p.comma_mi, 2)} for p in points],
    'you_avg': trend.rolling(you), 'comma_avg': trend.rolling(comma),
    'comparison': {},
  }
  drives = stored_drives(local)
  all_drives = [rs for _, rs in drives]
  # The road and speed corrections, fitted once on this copy of the drives as the judge fits them on the comma, and
  # handed to everything below. With them comes the pitch signal's zero (about +0.93 deg): the grade classes of the
  # comparison, the learner and the trip tables are brought onto it here (2026-12-02; they were on the raw pitch).
  corrections = experiment_learn.fit_corrections(all_drives)
  zero = corrections.get('pitch_zero') or 0.0
  out['corrections'] = corrections
  for rs in all_drives:
    regrade({'stretches': rs}, zero)
  for label, modes in (('all', compare.COMMA_MODES), ('chill', ('chill',)), ('experimental', ('experimental',)),
                       ('pulse-glide', ('pulse-glide',))):
    c = compare.stored_comparison(local, modes, pitch_zero=zero)
    out['comparison'][label] = {'matched_miles': round(c.matched_miles, 2), 'contexts': c.contexts, 'ready': c.ready,
                                'comma_saving': c.comma_saving, 'fuel_only_saving': c.fuel_saving,
                                # the 90 % range of comma_saving, whole drives resampled (None: too few drives yet)
                                'saving_range': list(c.saving_range) if c.saving_range else None}
  records = [r for _, rs in drives for r in rs]
  out['trips'] = [{'date': time.strftime('%m-%d %H:%M', time.localtime(t)), **trips.drive_summary(t, rs, gas_price)}
                  for t, rs in drives if rs]
  out['breakdowns'] = trips.breakdowns(records)
  out['drive_modes_vs_eco'] = trips.drive_mode_comparison(records)
  out['fill_ups'] = trips.fill_ups(drives, tank_gal)
  out['tank_check'] = trips.tank_check(drives, tank_gal)
  out['speed_curve'] = speed_curve.speed_curve(all_drives, corrections=corrections)
  out['speed_conditions'] = speed_curve.condition_tables(all_drives, corrections, experiment_learn.current_season(all_drives),
                                                         speed_curve.current_climate(all_drives),
                                                         mode=speed_curve.current_mode(all_drives))
  out['speed_by_mode'] = {m: speed_curve.table(speed_curve.speed_curve(all_drives, corrections=corrections,
                                                                       keep=lambda st, m=m: st.get('drive_mode') == m))
                          for m in sorted({st.get('drive_mode') for d in all_drives for st in d if isinstance(st.get('drive_mode'), str)} - {'unknown'})}
  out['learner'] = learner.learn_stored(local, pitch_zero=zero)
  out['learner_ledger'] = learner_ledger(local, points, zero)
  out['pump_tanks'] = pump_tanks(local)
  out['pump_scale'] = pump_scale(out['pump_tanks'])
  if out['pump_scale']:
    scale = out['pump_scale']['scale']
    for d in out['drives']:
      d['you_mpg_at_pump'] = round(d['you_mpg'] / scale, 1) if d['you_mpg'] else None
      d['comma_mpg_at_pump'] = round(d['comma_mpg'] / scale, 1) if d['comma_mpg'] else None
  out['levers'] = levers.report(local)
  try:
    out['health'] = json.loads((local / 'health.json').read_text())
  except (OSError, ValueError):
    out['health'] = None
  return out


def main():
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
  parser.add_argument('--host', action='append', default=[], help='comma address to try (repeatable, in order)')
  parser.add_argument('--key', default=str(Path.home() / '.ssh' / 'id_ed25519'))
  parser.add_argument('--data', type=Path, default=Path('fuel_data'))
  parser.add_argument('--out', type=Path, default=Path('fuel_summary.json'))
  parser.add_argument('--gas-price', type=float, default=None, help='dollars per gallon, for trip cost')
  parser.add_argument('--tank-gal', type=float, default=trips.TANK_GAL)
  args = parser.parse_args()
  host = pull(args.host, args.data, args.key) if args.host else None
  filled = coolant_backfill.backfill(args.data / 'drives', args.data / 'bluedriver')
  if filled:
    print(f'engine temperature filled in from the BlueDriver logs on {filled} older drives')
  out = summarize(args.data, host, args.gas_price, args.tank_gal)
  args.out.write_text(json.dumps(out, indent=1))
  n = len(out['drives'])
  print(f"pulled from {host or 'nowhere (using the last copy)'}: {n} drives with measured fuel")
  for label, c in out['comparison'].items():
    print(f'comparison {label:13s}', saving_text(c))
  for tk in out['pump_tanks']:
    print(f"tank {tk['since']} .. {tk['filled']}: {tk['miles']} mi / {tk['pump_gal']} gal = {tk['mpg']} mpg real, comma drove " +
          f"{tk['comma_share']}, BlueDriver counted {tk['bluedriver_gal']} gal (reads low {tk['bluedriver_reads_low']})")
  print('current averages by the BlueDriver: you', out['you_avg'][-1] if n else None, '| comma', out['comma_avg'][-1] if n else None)
  ps = out['pump_scale']
  if ps and n:
    at_pump = [round(v / ps['scale'], 1) if v else None for v in (out['you_avg'][-1], out['comma_avg'][-1])]
    print(f"  at the pump that is about: you {at_pump[0]} | comma {at_pump[1]} (the BlueDriver reads "
          f"{100 * ps['reads_low']:.0f} % low, give or take {100 * ps['plus_minus']:.0f}, over {ps['receipts']} "
          f"receipt{'s' if ps['receipts'] != 1 else ''}: {ps['pump_gal']} gal at the pump, {ps['bluedriver_gal']} counted)")
  print('\n'.join(learner.report_lines(out['learner'])))
  print('\n'.join(speed_curve.report_lines(out['speed_curve'])))
  print('\n'.join(speed_curve.condition_lines(out['speed_conditions'])))
  print('\n'.join(levers.report_lines(out['levers'])))


if __name__ == '__main__':
  main()
