#!/usr/bin/env python3
"""Install a branch on the comma over SSH, by hand, one run at a time (no watcher, no automation).

  scripts/comma_update.py                      # update the comma's current target branch
  scripts/comma_update.py --branch eps-test    # switch the target branch, then update to it
  scripts/comma_update.py --status             # only show what the comma runs and whether it is parked

Steps, each printed: find the comma (home Wi-Fi first, then Tailscale); refuse unless the car is off or in Park, stopped
and disengaged; set UpdaterTargetBranch (block=True: a plain put is lost); force Offroad if onroad; ask the running
updater for its fast update (StarPilot's updater: only changed files, falls back to a full update when the OS
changes; it reboots the comma itself); wait for the comma to come back on the branch tip; then check the AOL safety
link (aolSafetyWire: seen, valid and not empty) and the Chestnut. Exit code 0 only when the comma runs the tip with
AOL up; 3 when the install took but the car was never seen, so AOL could not be checked.
"""
from __future__ import annotations

import argparse
import json
import shlex
import subprocess
import sys
import time

HOSTS = ('192.168.1.157', '100.117.14.62')   # home Wi-Fi, Tailscale
SSH = ['ssh', '-o', 'ConnectTimeout=6', '-o', 'BatchMode=yes', '-o', 'ServerAliveInterval=10']
AOL_WAIT_S = 180
REMOTE_PY = 'cd /data/openpilot && PYTHONPATH=/data/openpilot:/data/openpilot/openpilot /usr/local/venv/bin/python -'

STATUS = r'''
import json, os, time
from openpilot.cereal import messaging as m
from openpilot.common.params import Params
p = Params()
sm = m.SubMaster(['carState', 'selfdriveState', 'deviceState', 'aolSafetyWire'])
t = time.time()
while time.time() - t < 3: sm.update(100)
cs = sm['carState']
def text(k):
  v = p.get(k)
  return v.decode() if isinstance(v, bytes) else v
print(json.dumps({
  'commit': os.popen('git -C /data/openpilot rev-parse HEAD').read().strip(),
  'branch': os.popen('git -C /data/openpilot branch --show-current').read().strip(),
  'target': text('UpdaterTargetBranch'), 'agnos': open('/VERSION').read().strip(),
  'onroad': bool(sm['deviceState'].started), 'offroad_param': open('/data/params/d/IsOffroad').read().strip() == '1',
  'car_seen': bool(sm.seen['carState']), 'gear': str(cs.gearShifter), 'speed': float(cs.vEgo),
  'engaged': bool(sm['selfdriveState'].enabled),
  # pandad still publishes the message (invalid, empty) when the panda's AOL safety does not match: seen is not enough
  'aol_link': bool(sm.seen['aolSafetyWire'] and sm.valid['aolSafetyWire'] and len(sm['aolSafetyWire']) > 0),
  'chestnut': (open('/data/params/d/ChestnutActive').read().strip() == '1') if os.path.exists('/data/params/d/ChestnutActive') else False,
  'updater_state': text('UpdaterState'), 'uptime': float(open('/proc/uptime').read().split()[0]),
}))
'''

PREPARE = r'''
import json, os, sys
from openpilot.common.params import Params
from openpilot.starpilot.drive_state.owner import DriveStateOwner
from openpilot.starpilot.storage import starpilot_storage_root
args = json.loads(os.environ['COMMA_UPDATE'])
p = Params()
if args.get('release'):
  # an install that did not start: give back the Offroad this script forced (the comma is as it was found)
  o = DriveStateOwner(p, starpilot_storage_root() / 'drive-state')
  s = o.snapshot()
  o.request('auto', expected_revision=s.revision, authorized=lambda: True, override_allowed=lambda: True)
  print(json.dumps({'released': True}))
  sys.exit(0)
if args['force_offroad']:
  # the PC checked Park seconds ago (and may have copied a file since): look again here, right before forcing
  import time
  from openpilot.cereal import messaging as m
  sm = m.SubMaster(['carState', 'selfdriveState', 'deviceState'])
  t = time.time()
  while time.time() - t < 2: sm.update(100)
  cs = sm['carState']
  if sm.seen['carState']:
    ok = str(cs.gearShifter) == 'park' and abs(cs.vEgo) < 0.1 and not sm['selfdriveState'].enabled
  else:
    ok = not sm['deviceState'].started   # onroad without the car's data: not known to be parked
  if not ok:
    print(json.dumps({'refused': 'the car is not in Park, stopped and disengaged'}))
    sys.exit(0)
if args['branch']:
  p.put('UpdaterTargetBranch', args['branch'], block=True)
target = p.get('UpdaterTargetBranch')
target = target.decode() if isinstance(target, bytes) else target
if args['force_offroad']:
  o = DriveStateOwner(p, starpilot_storage_root() / 'drive-state')
  s = o.snapshot()
  o.request('offroad', expected_revision=s.revision, authorized=lambda: True, override_allowed=lambda: True)
print(json.dumps({'target': target}))
'''

REQUEST = r'''
import json, os, subprocess, time
from openpilot.starpilot.software import update_control
args = json.loads(os.environ['COMMA_UPDATE'])
deadline = time.time() + 30
pid = None
while time.time() < deadline:
  out = subprocess.run(['pgrep', '-f', '[s]ystem\\.updated\\.updated'], capture_output=True, text=True).stdout.split()
  if out and open('/data/params/d/IsOffroad').read().strip() == '1':
    pid = int(out[0]); break
  time.sleep(1)
if pid is None:
  raise SystemExit('updater is not running offroad')
commit = subprocess.run(['git', '-C', '/data/openpilot', 'rev-parse', 'HEAD'], capture_output=True, text=True).stdout.strip()
update_control.send(pid, update_control.process_start(pid), 'update', branch=args['target'], commit=commit)
print(json.dumps({'pid': pid, 'from_commit': commit}))
'''


def say(msg: str) -> None:
  print(f'[{time.strftime("%H:%M:%S")}] {msg}', flush=True)


def remote(host: str, code: str, env: dict | None = None, timeout: float = 60) -> dict:
  prefix = f'export COMMA_UPDATE={shlex.quote(json.dumps(env))}; ' if env is not None else ''   # export: REMOTE_PY starts with cd
  r = subprocess.run(SSH + [f'comma@{host}', prefix + REMOTE_PY], input=code, capture_output=True, text=True, timeout=timeout)
  lines = [l for l in r.stdout.splitlines() if l.startswith('{')]
  if r.returncode != 0 or not lines:
    raise RuntimeError((r.stderr or r.stdout).strip().splitlines()[-1] if (r.stderr or r.stdout).strip() else f'exit {r.returncode}')
  return json.loads(lines[-1])


def reachable(host: str) -> bool:
  try:
    return subprocess.run(SSH + [f'comma@{host}', 'true'], capture_output=True, timeout=12).returncode == 0
  except subprocess.TimeoutExpired:   # an address that accepts the connection and then stalls: try the next one
    return False


def find_host() -> str:
  for host in HOSTS:
    if reachable(host):
      return host
  raise SystemExit('the comma is not reachable on home Wi-Fi or Tailscale')


def branch_tip(branch: str) -> str | None:
  out = subprocess.run(['git', 'ls-remote', 'origin', f'refs/heads/{branch}'], capture_output=True, text=True).stdout.split()
  return out[0] if out else None


def show(st: dict) -> str:
  where = 'off' if not st['car_seen'] else f"{st['gear']}, {st['speed'] * 2.237:.0f} mph, {'engaged' if st['engaged'] else 'disengaged'}"
  parts = [f"{st['commit'][:8]} on {st['branch']} (target {st['target']})", f"AGNOS {st['agnos']}", f"car {where}",
           'onroad' if st['onroad'] else 'offroad', f"AOL link {'up' if st['aol_link'] else 'DOWN'}",
           f"Chestnut {'on' if st['chestnut'] else 'off'}"]
  return ', '.join(parts)


def push_stop_line() -> None:
  """A stop-line model the PC staged goes along (shadow only, the comma just logs with it). Never blocks the install."""
  try:
    import datetime as dt
    import fcntl
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'openpilot' / 'starpilot' / 'stop_line'))
    import nightly
    if not (nightly.RUNS / 'staged' / 'stop_line.onnx').exists():
      return
    with open(nightly.RUNS / 'nightly.lock', 'w') as lock:
      try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
      except BlockingIOError:
        say('stop-line model: the nightly run holds it, not pushed this time')
        return
      sent = nightly.deploy(nightly.Night(f'{dt.date.today():%Y-%m-%d}'), parked=True)
    say('stop-line model: pushed to the comma' if sent else 'stop-line model: NOT pushed (see the nightly log)')
  except Exception as e:
    say(f'stop-line model: not pushed ({e})')


def main() -> int:
  ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  ap.add_argument('--branch', help='switch UpdaterTargetBranch to this branch first')
  ap.add_argument('--status', action='store_true', help='only show the comma state')
  ap.add_argument('--host', help='skip discovery and use this address')
  ap.add_argument('--timeout', type=float, default=1200, help='seconds to wait for the install (default 1200)')
  a = ap.parse_args()

  host = a.host or find_host()
  st = remote(host, STATUS)
  say(f'comma at {host}: {show(st)}')
  if a.status:
    return 0

  # parked: the car's data says Park, stopped, disengaged; or the comma is offroad (car off). Onroad without the car's
  # data (just started, or card died) is NOT known to be parked: until 2026-12-02 it passed, and Offroad was forced.
  parked = (st['gear'] == 'park' and abs(st['speed']) < 0.1 and not st['engaged']) if st['car_seen'] else not st['onroad']
  if not parked:
    say('refusing: put the car in Park (stopped, disengaged) or turn it off first'
        + ('' if st['car_seen'] else ' (the comma is onroad but has no data from the car yet)'))
    return 2
  push_stop_line()
  target = a.branch or st['target']
  tip = branch_tip(target)
  if tip is None:
    say(f'refusing: branch {target!r} is not on origin')
    return 2
  if tip == st['commit']:
    say(f'already on the tip of {target} ({tip[:8]}); nothing to install')
    if a.branch and a.branch != st['target']:
      prep = remote(host, PREPARE, {'branch': a.branch, 'force_offroad': False})
      say(f"target branch set to {prep['target']} (it was {st['target']})")
    if not st['car_seen']:
      say('AOL NOT CHECKED: the comma does not see the car; run --status with the car on')
      return 3
    return 0 if st['aol_link'] else 1

  forced = not st['offroad_param']
  prep = remote(host, PREPARE, {'branch': a.branch, 'force_offroad': forced})
  if prep.get('refused'):
    say(f"refusing: {prep['refused']} (checked on the comma)")
    return 2
  say(f"target branch {prep['target']}; {'forced Offroad' if forced else 'already offroad'}")

  def give_back() -> None:
    if forced:
      try:
        remote(host, PREPARE, {'branch': None, 'force_offroad': False, 'release': True})
        say('the forced Offroad is released (drive state back to Auto)')
      except (RuntimeError, subprocess.TimeoutExpired) as e:
        say(f'could not release the forced Offroad: {e}; a reboot of the comma resets it')
  try:
    req = remote(host, REQUEST, {'target': prep['target']})
  except (RuntimeError, subprocess.TimeoutExpired) as e:
    say(f'the updater did not take the request: {e}')
    give_back()
    return 1
  say(f"fast update requested from the updater (pid {req['pid']}): {req['from_commit'][:8]} -> {tip[:8]}")

  start, last_state, rebooting = time.monotonic(), None, False
  while time.monotonic() - start < a.timeout:
    time.sleep(8)
    try:
      now = remote(host, STATUS, timeout=40)
    except (RuntimeError, subprocess.TimeoutExpired):
      if not rebooting:
        say('comma went down: installing / rebooting')
        rebooting = True
      continue
    if now['updater_state'] != last_state:
      say(f"updater: {now['updater_state']}")
      last_state = now['updater_state']
    # The fast updater puts the new files in place first and reboots after, so the tip alone is not done: it counts
    # only once the comma has rebooted since the request (uptime shorter than the time since then).
    if now['commit'] == tip and now['uptime'] < time.monotonic() - start:
      # pandad, the panda flash and the car's data take a while after the reboot: wait for the car before judging AOL
      checked = time.monotonic()
      while not (now['car_seen'] and now['aol_link']) and time.monotonic() - checked < AOL_WAIT_S:
        time.sleep(10)
        try:
          now = remote(host, STATUS, timeout=40)
        except (RuntimeError, subprocess.TimeoutExpired):
          continue
      say(f'installed: {show(now)}')
      if not now['car_seen']:
        say(f'AOL NOT CHECKED: the comma has not seen the car in {AOL_WAIT_S} s; run --status with the car on')
        return 3
      if not now['aol_link']:
        say('WARNING: AOL safety link is down; do not drive engaged until this is checked')
        return 1
      return 0
    if rebooting and now['uptime'] > 300 and now['commit'] != tip:
      say(f"comma came back on {now['commit'][:8]}, not {tip[:8]}: the install did not take")
      return 1
  say('timed out waiting for the install')
  if not rebooting:
    give_back()   # it never went down: nothing was installed, do not leave the comma held offroad
  return 1


if __name__ == '__main__':
  sys.exit(main())
