#!/usr/bin/env python3
"""The scorecard of the systems that only log what they would do, and the review of a drive (read from DR4L).

  scripts/scorecard.py                 # the scores: blinker turn timing, map curve speed, stop-line finder
  scripts/scorecard.py --drive last    # what the live watch would have shown for the newest drive
  scripts/scorecard.py --drive 108     # ...for the drive whose name starts with 00000108 (or contains the text)

The scores come from the scorecard service on the Unraid box (offcar/scorecard), which reads every drive the puller
brought home. The stop-line finder is scored by its own 4 AM run on this PC; its last result is shown beside them.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

HOST = 'root@192.168.1.3'
DATA = '/mnt/user/appdata/scorecard'
STOP_LINE = Path('/mnt/Projects/stopline-train')
# The stop-line finder may be proposed for more than logging once it places the line within 5 m this often on
# first-in-line stops and raises a false alarm at most this often (today Force Stop does not use it).
STOP_WITHIN5, STOP_FALSE = 0.70, 0.05
SSH = ['ssh', '-n', '-o', 'ConnectTimeout=8', '-o', 'BatchMode=yes', HOST]


def remote(command: str) -> str:
  out = subprocess.run(SSH + [command], capture_output=True, text=True, timeout=60)
  if out.returncode != 0:
    raise SystemExit(f'DR4L: {out.stderr.strip() or "no answer"}')
  return out.stdout


def stop_line_lines(root: Path = STOP_LINE) -> list[str]:
  try:
    night = sorted(p for p in (root / 'nightly').iterdir() if (p / 'gate.json').is_file())[-1]
    gate = json.loads((night / 'gate.json').read_text())
  except (OSError, ValueError, IndexError):
    return ['Stop-line finder: no nightly result on this PC']
  live = gate.get('live') or gate.get('new') or {}
  within, false = live.get('hybrid_within5'), live.get('false_alarms')
  if within is None or false is None:
    return ['Stop-line finder: the last nightly result has no scores']
  verdict = ('READY to be proposed for more than logging' if within >= STOP_WITHIN5 and false <= STOP_FALSE else
             'not ready: ' + ('too many false alarms' if within >= STOP_WITHIN5 else 'the line is not placed well enough yet'))
  new = gate.get('new') or {}
  return [f"Stop-line finder (model on the comma, trained {live.get('trained', '?')}; last night {night.name})",
          f"  line within 5 m on first-in-line stops: {100 * within:.0f} % for the driving model and the finder together "
          f"(finder alone {100 * live.get('ours_within5', 0):.0f} %, driving model alone {100 * live.get('chestnut_within5', 0):.0f} %); "
          f"false alarms {100 * false:.1f} %",
          f"  last night's candidate: {100 * new.get('hybrid_within5', 0):.0f} % within 5 m, false alarms {100 * new.get('false_alarms', 0):.1f} % "
          f"-> {'replaced the live model' if gate.get('passed') else 'not better, the live model stays'}",
          f'  bar: {100 * STOP_WITHIN5:.0f} % within 5 m and at most {100 * STOP_FALSE:.0f} % false alarms',
          f'  -> {verdict}']


def pick_drive(names: list[str], want: str) -> str | None:
  names = sorted(names)
  if not names:
    return None
  if want == 'last':
    return names[-1]
  hits = [n for n in names if n.startswith(want) or n.startswith(want.rjust(8, '0')) or want in n]
  return hits[-1] if hits else None


def main() -> int:
  ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
  ap.add_argument('--drive', help="'last' or a part of the drive's name")
  args = ap.parse_args()
  if args.drive:
    names = [n[:-4] for n in remote(f'ls {DATA}/drives').split() if n.endswith('.txt')]
    route = pick_drive(names, args.drive)
    if route is None:
      print(f'no drive like {args.drive!r} has been read yet (a drive is read about 3 hours after its last segment arrives)')
      return 1
    print(route)
    print(remote(f'cat {DATA}/drives/{route}.txt'), end='')
    return 0
  print(remote(f'cat {DATA}/scorecard.txt'), end='')
  print('\n'.join(stop_line_lines()))
  return 0


if __name__ == '__main__':
  sys.exit(main())
