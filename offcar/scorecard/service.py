"""Nightly scorecard (DR4L): every settled drive is read once; out come a review of each drive and a score for each
system that only logs what it would do, so "is it ready to switch on?" has an answer with numbers.

  /data/drives/<route>.txt    the drive's events (review.py), what the live watch would have printed
  /data/drives/<route>.json   its turns and curves, kept so the scorecard is a sum, not a re-read
  /data/scorecard.txt         the scores, the bar each system has to clear, and the newest drives' one-line summaries

Reads the comma puller's copy of the rlogs (SCORECARD_RLOGS, read-only). Runs at low priority, a few drives at a time.
"""
import json
import os
import sys
import tempfile
import time
import traceback
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import brakes
import curves
import turns
from logs import events
from review import Review

DATA = Path(os.environ.get('SCORECARD_DATA', '/data'))
RLOGS = Path(os.environ.get('SCORECARD_RLOGS', '/comma'))
DRIVES, CARD = DATA / 'drives', DATA / 'scorecard.txt'
VERSION = 2                   # bump to read every drive again (2: hard braking by the comma)
SETTLE_S = 3 * 3600           # a drive is read once no segment of it has arrived for this long
WORKERS = max(1, min(4, (os.cpu_count() or 2) // 3))
# The bars. Each is what the system must show on your own drives before switching it on is worth proposing.
TURN_MIN, TURN_GAIN, TURN_GOOD = 30, 0.10, 0.60     # turns; share of well-timed starts above stock's; and at least
CURVE_MIN, CURVE_CATCH, CURVE_FALSE = 50, 0.70, 0.10  # curves that needed slowing; caught; slowed for nothing
RECENT_DAYS = 30


def log(*a):
  print(time.strftime('%Y-%m-%d %H:%M:%S'), *a, flush=True)


def save(path: Path, text: str) -> None:
  fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=f'.{path.name}.')
  try:
    with os.fdopen(fd, 'w') as f:
      f.write(text)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, path)
  finally:
    if os.path.exists(tmp):
      os.unlink(tmp)


def routes() -> dict[str, list[tuple[int, Path]]]:
  found: dict[str, list[tuple[int, Path]]] = {}
  for p in RLOGS.glob('*/rlog.zst'):
    route, _, n = p.parent.name.rpartition('--')
    if route and n.isdigit():
      found.setdefault(route, []).append((int(n), p))
  return {r: sorted(v) for r, v in found.items()}


def settled(paths, now=None) -> bool:
  now = time.time() if now is None else now
  return now - max(p.stat().st_mtime for _, p in paths) >= SETTLE_S


def read_drive(args) -> tuple[str, dict | None]:
  route, paths = args
  try:
    os.nice(15)
  except OSError:
    pass
  rv, tn, cv, bk = Review(), turns.Turns(), curves.Curves(), brakes.Brakes()
  bad = 0
  for _, p in paths:
    try:
      for e in events(p):
        rv.add(e)
        tn.add(e)
        cv.add(e)
        bk.add(e)
    except Exception as ex:  # noqa: BLE001 - one unreadable segment must not lose the drive
      bad += 1
      print('segment not read', p.parent.name, type(ex).__name__, ex, flush=True)
  if bad == len(paths):
    return route, None
  doc = {'version': VERSION, 'segments': len(paths), 'unread_segments': bad, 'summary': rv.summary(),
         'turns': tn.finish(), 'curves': cv.finish(), 'brakes': bk.finish()}
  save(DRIVES / f'{route}.txt', '\n'.join(rv.lines()) + '\n')
  save(DRIVES / f'{route}.json', json.dumps(doc))
  return route, doc


def todo(found, now=None) -> list:
  out = []
  for route, paths in found.items():
    try:
      old = json.loads((DRIVES / f'{route}.json').read_text())
    except (OSError, ValueError):
      old = None
    if old and old.get('version') == VERSION and old.get('segments') == len(paths):
      continue
    if settled(paths, now):
      out.append((route, paths))
  return sorted(out)


def share(a: int, b: int) -> str:
  return f'{a} of {b} ({100 * a / b:.0f} %)' if b else f'{a} of {b}'


def turn_verdict(s: dict) -> str:
  n = s['turns']
  if n < TURN_MIN:
    return f'collecting: {n} of {TURN_MIN} turns'
  stock, timed = s['stock']['good'] / n, s['timed']['good'] / n
  if timed >= TURN_GOOD and timed >= stock + TURN_GAIN and s['timed']['early'] <= s['stock']['early']:
    return 'READY: the map timing starts turns at the right moment clearly more often than the stock rule'
  return 'not ready: no clear gain over the stock rule yet'


def curve_verdict(s: dict) -> str:
  if s['needed'] < CURVE_MIN:
    return f"collecting: {s['needed']} of {CURVE_MIN} curves that needed slowing"
  catch = s['needed_slowed'] / s['needed']
  false = s['fine_slowed'] / s['fine'] if s['fine'] else 0.0
  if catch >= CURVE_CATCH and false <= CURVE_FALSE:
    return 'READY: it slows for the curves that need it and rarely for the ones that do not'
  return 'not ready: ' + ('it misses too many curves' if catch < CURVE_CATCH else 'it slows for too many fine curves')


def scorecard(docs: dict[str, dict], now=None) -> str:
  now = time.time() if now is None else now
  def started(d):
    return d['summary'].get('start') or 0.0
  recent = {r: d for r, d in docs.items() if started(d) >= now - RECENT_DAYS * 86400}
  out = [f'updated {time.strftime("%Y-%m-%d %H:%M", time.localtime(now))}   drives read: {len(docs)} ({len(recent)} in the last {RECENT_DAYS} days)', '']
  for label, group in ((f'last {RECENT_DAYS} days', recent), ('all drives', docs)):
    t = turns.summarize([x for d in group.values() for x in d['turns']])
    c = curves.summarize([x for d in group.values() for x in d['curves']])
    out += [f'== {label} ==',
            f"Blinker turns under 20 mph ({t['turns']} turns the car really made)",
            f"  stock rule (steers today):  good {t['stock']['good']}  early {t['stock']['early']}  late {t['stock']['late']}  never {t['stock']['none']}",
            f"  map / nudge timing (logs):  good {t['timed']['good']}  early {t['timed']['early']}  late {t['timed']['late']}  never {t['timed']['none']}",
            f"  bar: {TURN_MIN}+ turns, good at least {100 * TURN_GOOD:.0f} % and {100 * TURN_GAIN:.0f} points above stock, not more early starts",
            f'  -> {turn_verdict(t)}',
            f"Turns at 20 mph and faster (no turn help today): {t['fast_turns']}; the map would have started {share(t['fast_map_would_start'], t['fast_turns'])}",
            f"Map curve speed ({c['needed'] + c['manual'] + c['fine']} curves judged, {c['turns_skipped']} signalled turns left out)",
            f"  needed slowing (taken too fast, or the steering struggled): the map plan slowed for {share(c['needed_slowed'], c['needed'])}; "
            f"{c['needed_not_on_map']} were not on the map",
            f"  the driver slowed by hand: it would have slowed for {share(c['manual_slowed'], c['manual'])}",
            f"  fine as driven: it would have slowed for {share(c['fine_slowed'], c['fine'])}",
            f"  bar: {CURVE_MIN}+ curves that needed slowing, {100 * CURVE_CATCH:.0f} % caught, at most {100 * CURVE_FALSE:.0f} % slowed for nothing",
            f'  -> {curve_verdict(c)}']
    b = brakes.summarize([x for d in group.values() for x in d.get('brakes', [])])
    out += [f"Hard braking by the comma ({b['hard_brakes']} times at 2 m/s2 or harder, the driver's foot off the brake)",
            f"  behind a lead {b['behind_a_lead']}, to a stop {b['to_a_stop']}, into a curve {b['into_a_curve']}, for a turn "
            f"{b['for_a_turn']}, a stop that let go {b['stop_let_go']}, unexplained {b['unexplained']} "
            f"({b['unexplained_over_45']} of them above 45 mph)", '']
  odd = sorted(((started(d), route, x) for route, d in recent.items() for x in d.get('brakes', []) if brakes.kind(x) == 'unexplained'),
               key=lambda v: v[0], reverse=True)[:10]
  if odd:
    out.append('== unexplained hard braking, newest first (no lead, curve, turn or stop explains it) ==')
    for when, route, x in odd:
      day = time.strftime('%m-%d %H:%M', time.localtime(when)) if when else '(no clock)'
      out.append(f"{day}  {route}  at {x['mph']:.0f} mph, {x['decel']:.1f} m/s2"
                 + (', Experimental mode' if x['experimental'] else '') + (', blinker on' if x['blinker'] else ''))
    out.append('')
  out.append('== newest drives ==')
  for route in sorted(docs, key=lambda r: started(docs[r]), reverse=True)[:12]:
    s = docs[route]['summary']
    when = time.strftime('%m-%d %H:%M', time.localtime(s['start'])) if s.get('start') else '  (no clock) '
    out.append(f"{when}  {route}  {s['minutes']:.0f} min {s['miles']:.1f} mi  engaged {100 * s['engaged_share']:.0f} %  "
               f"disengaged {s['disengagements']}x  stalls {s['stalls']}  events {s['events']}")
  return '\n'.join(out) + '\n'


def load_docs() -> dict[str, dict]:
  docs = {}
  for p in DRIVES.glob('*.json'):
    try:
      d = json.loads(p.read_text())
    except (OSError, ValueError):
      continue
    if d.get('version') == VERSION:
      docs[p.stem] = d
  return docs


def cycle() -> int:
  work = todo(routes())
  if work:
    with ProcessPoolExecutor(WORKERS) as ex:
      done = [r for r, d in ex.map(read_drive, work) if d is not None]
    log(f'read {len(done)} of {len(work)} drives')
  save(CARD, scorecard(load_docs()))
  return len(work)


def main():
  DRIVES.mkdir(parents=True, exist_ok=True)
  log('scorecard started')
  while True:
    try:
      cycle()
    except Exception:  # noqa: BLE001
      log('cycle failed:\n' + traceback.format_exc())
    time.sleep(900)


if __name__ == '__main__':
  sys.exit(main())
