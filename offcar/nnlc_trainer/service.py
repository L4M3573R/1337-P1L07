"""NNLC trainer service: pull drives from the comma, learn, test, deploy, and judge on the road.

Loop (every minute):
  1. comma reachable on the LAN -> pull new finished segments (rlogs only, lowest priority on the comma)
  2. extract each new segment once (training rows + the drive's NNLC mode); a segment that could not be read, or
     whose rlog grew since, is extracted again
  3. score the settled drives: a running trial (the verdict switches the car once), and every drive of the model
     that is on (its latest drives against its first: has it gone stale?)
  4. at TRAIN_HOUR (4 AM, with the other trainers) with enough new driving -> train candidates with the recipe that
     made the model on the car (learn.py) on the older drives and test the best on the newest, held-out drives against
     the model that is on. A clear winner (learn.gate) is retrained on every drive and sent to the car, where it
     alternates drive by drive WITH THE MODEL THAT IS ON (never with standard steering again) until the road confirms
     it or rejects it (score.compare versus='current'). Nightly at most; weekly once gains flatten.
Never changes anything on the comma except /data/starpilot/nnlc (model files and config.json).
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import traceback
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime, timedelta
from pathlib import Path

import numpy as np

import learn
import score
from logs import events
from extract import COL, UNKNOWN, VERSION as EXTRACT_VERSION, extract, resolve_route

DATA = Path(os.environ.get('NNLC_DATA', '/data'))
ROWS, MODELS = DATA / 'rows', DATA / 'models'
# The comma puller (its own container) keeps the one copy of the drives; this reads the rlogs from there, read-only, and
# never deletes them (NNLC_RLOGS). Without it, the old behavior: pull rlogs into DATA/rlogs and prune them.
SHARED_RLOGS = 'NNLC_RLOGS' in os.environ
RLOGS = Path(os.environ['NNLC_RLOGS']) if SHARED_RLOGS else DATA / 'rlogs'
STATE, STATUS = DATA / 'state.json', DATA / 'status.txt'
COMMA = os.environ.get('COMMA_HOST', '192.168.1.157')
KEY = str(DATA / 'ssh' / 'id_ed25519')
REMOTE_LOGS = '/data/media/0/realdata'
REMOTE_NNLC = '/data/starpilot/nnlc'
TRAIN_HOUR = int(os.environ.get('TRAIN_HOUR', '4'))  # every trainer trains at 4 AM
MIN_NEW_MINUTES = 30          # engaged minutes of new data before retraining
MIN_TRAIN_GAP_H = 20          # at most about once a day
ACCEPT_GAIN = 0.02            # candidate must miss 2% less than the model that is on, on held-out drives (learn.gate)
FLAT_RUNS_FOR_WEEKLY = 4      # diminishing returns: this many runs under the gain -> train weekly
KEEP_RLOG_DAYS = 90           # rows are kept forever; raw logs are pruned after this
SSH_OPTS = ['-i', KEY, '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', '-o', 'ServerAliveInterval=10',
            '-o', 'StrictHostKeyChecking=accept-new', '-o', f'UserKnownHostsFile={DATA / "ssh" / "known_hosts"}']


def log(*a):
  print(time.strftime('%Y-%m-%d %H:%M:%S'), *a, flush=True)


def load_state():
  try:
    return json.loads(STATE.read_text())
  except (OSError, ValueError):
    return {'version': 1, 'deployed': None, 'candidate': None, 'mode': 'off', 'pending_deploy': False, 'trial': {},
            'last_train': 0, 'flat_runs': 0, 'history': [], 'verdicts': []}


def save_json(path: Path, doc):
  fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=f'.{path.name}.')
  try:
    with os.fdopen(fd, 'w') as f:
      json.dump(doc, f, indent=1)
    os.replace(tmp, path)
  finally:
    if os.path.exists(tmp):   # a failed write (disk full, 2026-11-27: 922 empty files) leaves nothing behind
      os.unlink(tmp)


def ssh(cmd, timeout=60):
  return subprocess.run(['ssh', *SSH_OPTS, f'comma@{COMMA}', cmd], capture_output=True, text=True, timeout=timeout)


def comma_up():
  try:
    return ssh('true', timeout=15).returncode == 0
  except subprocess.TimeoutExpired:
    return False


# ---------- 1. pull ----------
PROGRESS_REMOTE = '/data/starpilot/dr4l_pull.json'
PARKED = DATA / 'parked_segments.txt'  # segments where the car never moved: never pulled (nothing to train on)
MOVING_MPS = 2.0


def moving(qlog_path) -> bool:
  """Whether the car moved in a segment, from its small qlog. Unreadable means yes (pull it rather than lose it)."""
  try:
    for e in events(qlog_path):
      if e.which() == 'carState' and e.carState.vEgo > MOVING_MPS:
        return True
    return False
  except Exception:  # noqa: BLE001
    return True


def drop_parked(want: list, rsh: str) -> list:
  """Fetch the qlogs (under 1 MB each) of the segments to pull and keep only those where the car moved."""
  parked = set(PARKED.read_text().split()) if PARKED.exists() else set()
  want = [d for d in want if d not in parked]
  if not want:
    return want
  qdir = DATA / 'qlog_check'
  qdir.mkdir(exist_ok=True)
  lst = DATA / '.qlog_list'
  lst.write_text(''.join(f'{d}/qlog.zst\n' for d in want))
  subprocess.run(['rsync', '-a', f'--files-from={lst}', '--rsync-path=nice -n 19 rsync', '-e', rsh,
                  f'comma@{COMMA}:{REMOTE_LOGS}/', f'{qdir}/'], capture_output=True, text=True, timeout=1800)
  keep, newly_parked = [], []
  for d in want:
    q = qdir / d / 'qlog.zst'
    if q.exists() and not moving(q):
      newly_parked.append(d)
    else:
      keep.append(d)
    shutil.rmtree(qdir / d, ignore_errors=True)
  if newly_parked:
    with open(PARKED, 'a') as f:
      f.write(''.join(f'{d}\n' for d in newly_parked))
    log(f'skipped {len(newly_parked)} parked segments (the car never moved)')
  return keep
PROGRESS_EVERY_S = 5.0


def pull_progress(want_sizes: dict, have) -> tuple[int, float]:
  """(segments finished, percent of bytes copied) for a pull; have(seg) -> bytes copied so far for that segment."""
  total = sum(want_sizes.values()) or 1
  copied, done = 0, 0
  for seg, size in want_sizes.items():
    got = min(have(seg), size)
    copied += got
    done += got >= size
  return done, 100.0 * copied / total


def report_progress(done: int, total: int, percent: float, seq: int, state: str = 'pulling') -> None:
  """Write the comma's home-screen upload line (starpilot/ui/dr4l_upload.py). Never fails the pull."""
  doc = json.dumps({'done': done, 'total': total, 'percent': round(percent, 1), 'state': state, 'seq': seq})
  try:
    subprocess.run(['ssh', *SSH_OPTS, f'comma@{COMMA}',
                    f'cat > {PROGRESS_REMOTE}.tmp && mv {PROGRESS_REMOTE}.tmp {PROGRESS_REMOTE}'],
                   input=doc, capture_output=True, text=True, timeout=15)
  except (subprocess.TimeoutExpired, OSError):
    pass


def _copied_bytes(seg: str) -> int:
  for path in (RLOGS / seg / 'rlog.zst', RLOGS / seg / '.partial' / 'rlog.zst'):
    try:
      return path.stat().st_size
    except OSError:
      continue
  return 0


def pull():
  """Returns (segments copied, segments still missing); missing is None when the listing failed. While it pulls, the
  comma's home screen shows the progress (report_progress). With the shared rlogs the comma puller copies them (and
  shows the progress): this only counts the rlogs that arrived since the last extraction."""
  if SHARED_RLOGS:
    fresh = [p for p in RLOGS.glob('*/rlog.zst') if not (ROWS / f'{p.parent.name}.npz').exists()]
    return len(fresh), 0
  listing = ssh(f'cd {REMOTE_LOGS} && for d in */; do d=${{d%/}}; [ -f "$d/rlog.zst" ] && [ ! -e "$d/rlog.lock" ] && '
                f'echo "$d $(stat -c %s "$d/rlog.zst")"; done; true')
  if listing.returncode != 0:
    return 0, None
  sizes = {}
  for line in listing.stdout.splitlines():
    parts = line.split()
    if len(parts) == 2 and parts[1].isdigit():
      sizes[parts[0]] = int(parts[1])
  want = [d for d in sizes if not (RLOGS / d / 'rlog.zst').exists()]
  if not want:
    return 0, 0
  want.sort(reverse=True)  # newest drives first
  rsh = 'ssh ' + ' '.join(SSH_OPTS)
  want = drop_parked(want, rsh)
  if not want:
    return 0, 0
  want_sizes = {d: sizes[d] for d in want}
  files = DATA / '.pull_list'
  files.write_text(''.join(f'{d}/rlog.zst\n' for d in want))
  proc = subprocess.Popen(['rsync', '-a', '--partial-dir=.partial', f'--files-from={files}', '--rsync-path=nice -n 19 rsync',
                           '-e', rsh, f'comma@{COMMA}:{REMOTE_LOGS}/', f'{RLOGS}/'],
                          stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
  started, seq = time.time(), 0
  while True:
    try:
      proc.wait(timeout=PROGRESS_EVERY_S)
      break
    except subprocess.TimeoutExpired:
      if time.time() - started > 3600:
        proc.kill()
        proc.wait()
        break
      seq += 1
      done, percent = pull_progress(want_sizes, _copied_bytes)
      report_progress(done, len(want), percent, seq)
  got = sum((RLOGS / d / 'rlog.zst').exists() for d in want)
  report_progress(got, len(want), 100.0 * got / len(want), seq + 1, 'done' if got == len(want) else 'stopped')
  log(f'pulled {got}/{len(want)} new segments' + ('' if proc.returncode == 0 else f' (rsync stopped: {proc.returncode})'))
  return got, len(want) - got


# ---------- 2. extract ----------
INDEX = DATA / 'extract_index.json'  # {segment: {'size': rlog bytes when extracted, 'ok': bool, 'tries': n, 'time': t}}
RETRY_AFTER_S = 3600          # a segment whose extraction failed is tried again after this long...
MAX_TRIES = 5                 # ...this many times in all (then only when its rlog changes or the extraction version does)


def load_index() -> dict:
  try:
    doc = json.loads(INDEX.read_text())
    return doc if isinstance(doc, dict) else {}
  except (OSError, ValueError):
    return {}


def _extract_one(seg):
  """Returns (segment, rlog size read, worked). A failure writes NO rows file: until 2026-12-02 it wrote an empty
  one, which passed for "extracted, nothing in it" forever, so one bad read (a half-copied rlog, a full disk) lost
  the segment for good."""
  out = ROWS / f'{seg}.npz'
  rlog = RLOGS / seg / 'rlog.zst'
  try:
    size = rlog.stat().st_size
    rows, mode, wall, mode_end = extract(rlog)
  except Exception as e:  # noqa: BLE001
    print('extract failed', seg, type(e).__name__, e, flush=True)
    return seg, 0, False
  # when the drive happened: the log's own wall clock, else the file time (the comma preserves it)
  when = wall or os.path.getmtime(rlog)
  tmp = out.with_suffix('.tmp')   # written whole, then renamed: a cut-off write must not pass for an extracted segment
  try:
    with open(tmp, 'wb') as f:
      np.savez_compressed(f, rows=rows, mode=json.dumps(mode), mtime=when, mode_end=mode_end)
    os.replace(tmp, out)
  except OSError as e:
    print('extract not stored', seg, e, flush=True)
    return seg, 0, False
  finally:
    if tmp.exists():
      tmp.unlink()
  return seg, size, True


def extract_todo(index: dict, now: float) -> list[str]:
  """Segments to extract now: new ones, ones whose rlog has changed size since (it was still being copied: a cut-off
  log reads without an error, just short), and failed ones that are due for another try."""
  todo = []
  for p in RLOGS.glob('*/rlog.zst'):
    seg = p.parent.name
    entry = index.get(seg)
    have = (ROWS / f'{seg}.npz').exists()
    if entry is None:
      if not have:
        todo.append(seg)
      continue
    try:
      size = p.stat().st_size
    except OSError:
      continue
    if entry.get('ok'):
      if not have or entry.get('size') != size:
        todo.append(seg)
    elif entry.get('size_seen') != size or (entry.get('tries', 0) < MAX_TRIES and now - entry.get('time', 0) >= RETRY_AFTER_S):
      todo.append(seg)
  return todo


def extract_new(now=None):
  now = time.time() if now is None else now
  index = load_index()
  todo = extract_todo(index, now)
  if not todo:
    return 0
  with ProcessPoolExecutor(max(1, (os.cpu_count() or 2) - 2)) as ex:
    results = list(ex.map(_extract_one, todo))
  failed = 0
  for seg, size, ok in results:
    old = index.get(seg) or {}
    if ok:
      index[seg] = {'size': size, 'ok': True, 'time': now}
    else:
      failed += 1
      try:
        seen = (RLOGS / seg / 'rlog.zst').stat().st_size
      except OSError:
        seen = 0
      tries = old.get('tries', 0) + 1 if not old.get('ok') and old.get('size_seen') == seen else 1
      index[seg] = {'ok': False, 'tries': tries, 'time': now, 'size_seen': seen}
      stale = ROWS / f'{seg}.npz'
      if stale.exists():
        stale.unlink()   # rows of an older, shorter copy of this rlog
  save_json(INDEX, index)
  log(f'extracted {len(todo) - failed} segments' + (f', {failed} failed (tried again later)' if failed else ''))
  return len(todo)


def route_rows(paths):
  """A drive's rows per segment, in order, with the drive mode resolved across its segments."""
  loaded = []
  for n, p in paths:
    with np.load(p) as d:
      loaded.append((n, d['rows'], float(d['mode_end']) if 'mode_end' in d else UNKNOWN))
  return resolve_route(loaded)


def segments():
  """{route: [(seg number, npz path)]}"""
  routes = {}
  for p in ROWS.glob('*.npz'):
    route, n = p.stem.rsplit('--', 1)
    routes.setdefault(route, []).append((int(n), p))
  return {r: sorted(v) for r, v in routes.items()}


# ---------- 3. on the road ----------
def route_mode(paths):
  for _, p in paths:
    with np.load(p) as d:
      mode = json.loads(str(d['mode']))
    if mode:
      return mode
  return None


def route_time(paths) -> float:
  with np.load(paths[0][1]) as d:
    return float(d['mtime'])


SETTLE_S = 3 * 3600   # a drive counts once no new segment of it has arrived for this long (the puller is done with it)
KEEP_ON_DRIVES = 80   # scored drives of the model that is on, kept for the health check


def parked_segments() -> set[str] | None:
  """Segments the comma puller left out for good because the car never moved in them (its parked.txt on the shared
  copy). None when there is no such list: then a gap cannot be told from a segment still on its way."""
  try:
    return set((RLOGS / '.state' / 'parked.txt').read_text().split())
  except OSError:
    return None


def route_settled(route, paths, parked, now=None) -> bool:
  """Every segment from 0 to the newest is here (or was skipped as parked) and none arrived lately. Segments reach
  the share over hours (and not at all until the comma is home), so a drive scored at first sight was often a
  fraction of itself: the 2026-11-24 verdict judged one drive on 4 of its 37 engaged minutes."""
  now = time.time() if now is None else now
  have = {n for n, _ in paths}
  missing = [n for n in range(max(have) + 1) if n not in have]
  if parked is not None and any(f'{route}--{n}' not in parked for n in missing):
    return False
  return now - max(p.stat().st_mtime for _, p in paths) >= SETTLE_S


def score_route(paths, mode_label):
  """A settled drive's stats, labelled: drives with almost no engaged steering (parked, idling) are recorded but not
  compared, and so are drives mostly in Sport (heavier steering) or Smart (unmeasured)."""
  rows = np.concatenate(route_rows(paths))
  if len(rows) == 0:
    return None
  stats = score.drive_stats(rows)
  label = ('short' if stats['engaged_min'] < 3 else 'sport' if stats.get('sport_share', 0.0) > 0.5 else
           'smart' if stats.get('smart_share', 0.0) > 0.5 else mode_label)
  return {**stats, 'mode': label, 'segments': len(paths), 'score_version': score.VERSION}


def trial_info(state) -> dict | None:
  """The trial being scored: {'versus': 'standard' | 'current', 'nnlc': the challenger's checksum, 'standard': the
  reference model's checksum (versus 'current' only)}. Trials from before 2026-12-02 carry no record: they were the
  deployed model against standard steering."""
  if state.get('trial_info'):
    return state['trial_info']
  dep = state['deployed']
  return {'versus': 'standard', 'nnlc': dep['sha'], 'standard': None} if dep else None


def trial_side(info, mode) -> str | None:
  """Which side of the trial a drive belongs to, from the mode the car announced at its start: 'nnlc' (the
  challenger), 'standard' (the reference) or None (not a trial drive: a driver override would bias the comparison).
  Against the current model both sides are steered by a personal model and told apart by its checksum."""
  if not mode or mode.get('reason') != 'trial':
    return None
  if info['versus'] == 'current':
    if mode.get('mode') != 'nnlc':
      return None
    return 'nnlc' if mode.get('model_sha256') == info['nnlc'] else 'standard' if mode.get('model_sha256') == info['standard'] else None
  if mode.get('model_sha256') != info['nnlc'] or mode.get('mode') not in ('nnlc', 'standard'):
    return None
  return mode['mode']


def update_trial(state, routes, now=None):
  """Score the trial drives and give the verdict once. A drive is scored again whenever more of it has arrived or
  the scoring changed; after the verdict a new result is only reported (status.txt, the log).
    - a first personal model against standard steering: the verdict switches the car on or off, and it is never
      switched a second time without the driver's word.
    - a candidate against the personal model that is on (state['candidate']): 'on' makes the candidate the model
      that is on, 'off' drops it; either way the car stays on a personal model."""
  info = trial_info(state)
  if info is None:
    return False
  judged = next((v for v in reversed(state['verdicts']) if v['sha'] == info['nnlc']), None)
  if state['mode'] != 'trial' and not judged:
    return False
  changed = False
  parked = parked_segments()
  for route, paths in routes.items():
    done = state['trial'].get(route)
    if done and done.get('segments') == len(paths) and done.get('score_version') == score.VERSION:
      continue
    side = trial_side(info, route_mode(paths))
    if side is None or not route_settled(route, paths, parked, now):
      continue
    stats = score_route(paths, side)
    if stats is None:
      continue
    state['trial'][route] = stats
    changed = True
  if not changed:
    return False
  # a drive still carrying an older score (its segments not settled yet) would mix two definitions of a correction
  current = [d for d in state['trial'].values() if d.get('score_version') == score.VERSION]
  result = score.compare(current, versus=info['versus'])
  result['waiting'] = len(state['trial']) - len(current)
  state['last_trial_result'] = result
  log(f"trial: {result['drives']} drives, {({k: round(v) for k, v in result['engaged_min'].items()})} min, verdict {result['verdict']}"
      + (f" ({result['waiting']} drives not rescored yet)" if result['waiting'] else ''))
  if judged:
    if result['verdict'] != judged['verdict']:
      log(f"rescore says {result['verdict']} ({result['why']}); nothing changes on the car: a verdict is applied once per model")
    return True
  if result['verdict'] in ('on', 'off') and not result['waiting']:
    state['verdicts'].append({'time': time.time(), 'sha': info['nnlc'], **{k: result[k] for k in ('verdict', 'why')}})
    cand = state.get('candidate')
    if cand:
      if result['verdict'] == 'on':
        state['previous_deployed'], state['deployed'] = state['deployed'], cand
        log(f"the new model {cand['sha'][:12]} is now the one that is on ({result['why']})")
      else:
        log(f"the new model {cand['sha'][:12]} is dropped ({result['why']}); {state['deployed']['sha'][:12]} stays on")
      state['candidate'], state['mode'] = None, 'on'
    else:
      state['mode'] = result['verdict']
    state['pending_deploy'] = True
  return True


def update_health(state, routes, now=None):
  """Score every settled drive steered by the model that is on, in a trial or not (until 2026-12-02 nothing was
  scored once a model was on, so a model going stale would never have been noticed), and compare its latest drives
  with its first ones (score.health)."""
  dep = state['deployed']
  if not dep or state['mode'] not in ('on', 'trial'):
    return
  if state.get('on_sha') != dep['sha']:   # another model: its record starts over (its own trial drives are found again)
    state['on_sha'], state['on_drives'] = dep['sha'], {}
    state.pop('health', None)
  drives = state.setdefault('on_drives', {})
  parked = parked_segments()
  changed = False
  for route, paths in routes.items():
    done = drives.get(route)
    if done and done.get('segments') == len(paths) and done.get('score_version') == score.VERSION:
      continue
    mode = route_mode(paths)
    if not mode or mode.get('mode') != 'nnlc' or mode.get('model_sha256') != dep['sha']:
      continue
    if not route_settled(route, paths, parked, now):
      continue
    stats = score_route(paths, 'nnlc')
    if stats is None:
      continue
    drives[route] = {**stats, 'time': route_time(paths)}
    changed = True
  if not changed:
    return
  # the first and the latest drives are what the health check reads; older ones in between keep only a stub
  order = sorted(drives, key=lambda r: drives[r].get('time', 0.0))
  for route in order[score.HEALTH_DRIVES:-KEEP_ON_DRIVES]:
    d = drives[route]
    drives[route] = {'mode': 'old', 'segments': d['segments'], 'score_version': d['score_version'], 'time': d.get('time', 0.0)}
  current = [d for d in drives.values() if d.get('score_version') == score.VERSION]
  was = (state.get('health') or {}).get('degraded', False)
  state['health'] = score.health(current)
  if state['health'] and state['health']['degraded'] and not was:
    state['flat_runs'] = 0   # back to nightly training: the model no longer fits the car as it did
    log(f"health: the model tracks {100 * (state['health']['ratio'] - 1):.0f} % worse than on its first drives; training nightly again")


# ---------- 4. learn ----------
# What a training night tries. Each is trained on the older drives only; the one with the lowest loss on the
# held-out segments (the same ones for all) goes to the test on the newest drives (picking by the test itself would
# flatter the winner).
VARIANTS = {
  'same recipe': {},
  'newer drives count more': {'half_life_days': 60.0},   # the car changes: tires, alignment, season
  'wider network': {'hidden': (64, 32)},
}
RECENCY_FLOOR = 0.25          # a drive never counts less than this, so rare situations from old drives still count


def recency_weight(age_days, half_life_days):
  if half_life_days is None:
    return 1.0
  return max(RECENCY_FLOOR, 0.5 ** (max(age_days, 0.0) / half_life_days))


def load_drives(routes):
  """{route: (when recorded, [rows per segment])} for the drives that carry the recipe's columns."""
  drives = {}
  for route, paths in routes.items():
    segs = [r for r in route_rows(paths) if len(r) >= 40 and learn.has_recipe_columns(r)]
    if segs:
      drives[route] = (route_time(paths), segs)
  return drives


def split(drives, holdout_share=0.2):
  """Train on the older drives, test on the newest (by when they were recorded)."""
  order = sorted(drives, key=lambda r: drives[r][0])
  n_test = max(1, int(len(order) * holdout_share))
  return order[:-n_test], order[-n_test:]


def training_set(drives, routes, lag, half_life_days=None):
  """(x, y, segment of each moment, weight of each moment) over these drives."""
  newest = max(drives[r][0] for r in routes)
  xs, ys, groups, weights, g = [], [], [], [], 0
  for route in routes:
    w = recency_weight((newest - drives[route][0]) / 86400.0, half_life_days)
    for rows in drives[route][1]:
      f = learn.features(rows, lag)
      g += 1
      if f is None:
        continue
      xs.append(f[0])
      ys.append(f[1])
      groups.append(np.full(len(f[1]), g))
      weights.append(np.full(len(f[1]), w))
  if not xs:
    return None
  return np.concatenate(xs), np.concatenate(ys), np.concatenate(groups), np.concatenate(weights)


def fit(drives, routes, lag, variant, quiet=False):
  data = training_set(drives, routes, lag, VARIANTS[variant].get('half_life_days'))
  if data is None:
    return None
  x, y, groups, w = data
  net, mean, std, loss = learn.train(x, y, groups, log=(lambda *a: None) if quiet else log, sample_weight=w,
                                     hidden=VARIANTS[variant].get('hidden', learn.HIDDEN))
  return learn.model_document(net, mean, std, loss), loss, len(y)


def engaged_minutes(routes):
  total = 0.0
  for paths in routes.values():
    for _, p in paths:
      r = np.load(p)['rows']
      total += float((r[:, COL['active']] > 0).sum()) / 20 / 60 if len(r) else 0.0
  return total


CAPABILITY_EVERY_S = 3600


def comma_can_trial_models() -> bool | None:
  """Whether the comma's code can alternate a new model with the one that is on (config.json 'baseline_model',
  trial.py since 2026-12-02); None when it could not be asked. Older code would alternate the new model with STANDARD
  steering instead, taking the proven model off every other drive, so nothing is trained for it until then."""
  try:
    got = ssh("grep -c baseline_model /data/openpilot/openpilot/starpilot/lateral/nnlc/trial.py", timeout=20)
  except subprocess.TimeoutExpired:
    return None
  return got.returncode == 0 if got.returncode in (0, 1) else None


def why_not_training(state, routes, now):
  """None when a training round is due, else the reason it is not (shown in status.txt)."""
  if state.get('hold_training'):
    return f"on hold: {state['hold_training']}"
  if state.get('candidate') or state['mode'] == 'trial':
    return 'a road trial is running'
  if state['deployed'] and state['mode'] == 'on' and not state.get('comma_trials_models'):
    return 'the comma cannot trial a new model against the current one yet (it needs the update with nnlc/trial.py baseline_model)'
  if state['last_train']:
    weekly = state['flat_runs'] >= FLAT_RUNS_FOR_WEEKLY
    gap = timedelta(days=7) - timedelta(hours=1) if weekly else timedelta(hours=MIN_TRAIN_GAP_H)
    if now - datetime.fromtimestamp(state['last_train']) < gap:
      return f"last trained {datetime.fromtimestamp(state['last_train']):%m-%d %H:%M} ({'weekly' if weekly else 'nightly'})"
  if now.hour != TRAIN_HOUR:
    return f'waiting for {TRAIN_HOUR}:00'
  new = engaged_minutes(routes) - state.get('trained_minutes', 0.0)
  if new < MIN_NEW_MINUTES:
    return f'only {new:.0f} new engaged minutes (needs {MIN_NEW_MINUTES})'
  return None


def train_round(state, routes):
  """Train the variants on the older drives, test the best against the model that is on, on the newest drives
  (which neither has trained on). A winner is retrained on every drive and goes to the road: against the model that
  is on (state['candidate']) or, when none is on, against standard steering."""
  log('training a candidate')
  drives = load_drives(routes)
  state['last_train'] = time.time()
  state['trained_minutes'] = engaged_minutes(routes)
  if len(drives) < 10:
    log(f'not enough drives with the recipe columns to train ({len(drives)})')
    return
  train_routes, test_routes = split(drives)
  train_segs = [r for route in train_routes for r in drives[route][1]]
  lag = learn.measure_lag(train_segs)
  formula = learn.fit_formula(train_segs)
  fitted = {}
  for variant in VARIANTS:
    got = fit(drives, train_routes, lag, variant)
    if got is not None:
      fitted[variant] = got
      log(f"  {variant}: loss on the held-out segments {got[1]:.5f} ({got[2]} moments)")
  if not fitted:
    log('not enough clean moments to train')
    return
  variant = min(fitted, key=lambda k: fitted[k][1])   # every variant is validated on the same held-out segments
  doc = fitted[variant][0]
  test = {route: learn.stack([learn.features(r, lag) for r in drives[route][1]]) for route in test_routes}
  dep = state['deployed']
  current = None
  if dep:
    # A model retrained on every drive has seen some of today's test drives; its reference twin (the same recipe
    # without the newest drives of its day) is the fair yardstick. Models from elsewhere are their own reference.
    current = json.loads((MODELS / (dep.get('reference') or dep['file'])).read_text())
  result = learn.gate(test, doc, current, formula, accept_gain=ACCEPT_GAIN)
  raw, sha = learn.encode(doc)
  accept = bool(result['accepted'])
  state['flat_runs'] = 0 if accept else state['flat_runs'] + 1
  misses = result.get('median_miss') or {}
  entry = {'time': time.time(), 'candidate': sha[:12], 'variant': variant, 'lag': lag, 'test_drives': result.get('drives', 0),
           'held_out_moments': result.get('moments', 0), 'candidate_miss': misses.get('candidate'),
           'deployed_miss': misses.get('current') if dep else None, 'formula_miss': None if dep else misses.get('current'),
           'balanced_ratio': result.get('balanced_ratio'), 'worst_bin_ratio': result.get('worst_bin_ratio'),
           'better_drives': result.get('better_drives'), 'accepted': accept, 'why': result['why']}
  state['history'].append(entry)
  log(f"candidate {sha[:12]} ({variant}, lag {lag:.2f} s): {result['why']} -> {'ACCEPT' if accept else 'keep current'}")
  if not accept:
    return
  ref_name = f'reference-{sha[:12]}.json'
  (MODELS / ref_name).write_bytes(raw)
  final_raw, final_sha = raw, sha
  try:
    final_raw, final_sha = refit_all(drives, lag, variant, test, formula, misses['candidate'])
  except Exception:  # noqa: BLE001 - the tested candidate is still a good model to send
    log('retrain on every drive failed; sending the tested candidate\n' + traceback.format_exc())
  entry['deployed_as'] = final_sha[:12]
  name = f'personal-{final_sha[:12]}.json'
  (MODELS / name).write_bytes(final_raw)
  model = {'file': name, 'sha': final_sha, 'time': time.time(), 'reference': ref_name, 'variant': variant}
  state['trial'], state['pending_deploy'] = {}, True
  state.pop('last_trial_result', None)
  if dep and state['mode'] == 'on':
    # a personal model is on: the new one alternates with it, and the car never goes back to standard steering
    state['candidate'] = model
    state['trial_info'] = {'versus': 'current', 'nnlc': final_sha, 'standard': dep['sha']}
  else:
    state['previous_deployed'], state['deployed'], state['candidate'] = dep, model, None
    state['trial_info'] = {'versus': 'standard', 'nnlc': final_sha, 'standard': None}
  state['mode'] = 'trial'


def refit_all(drives, lag, variant, test, formula, cand_miss):
  """The candidate passed on the newest drives: train the same recipe once more on every drive, the newest included,
  so the latest driving shapes the model that steers. It has seen the test drives, so its score there only proves it
  is not broken: it must fit them at least as well as the candidate did, or the candidate is sent instead."""
  log('candidate passed: retraining on every drive, the newest included')
  got = fit(drives, list(drives), lag, variant)
  if got is None:
    raise ValueError('nothing to train on')
  doc = got[0]
  parts = [f for f in test.values() if f is not None]
  x, y, la, jerk, roll = (np.concatenate([p[i] for p in parts]) for i in range(5))
  miss = learn.median_miss(y, learn.on_car(doc, x, la, jerk, roll, formula)[0])
  if not miss <= cand_miss:
    raise ValueError(f'retrained model fits the newest drives worse ({miss:.4f} vs {cand_miss:.4f})')
  raw, sha = learn.encode(doc)
  log(f'retrained on every drive: {sha[:12]} (newest drives miss {miss:.4f})')
  return raw, sha


# ---------- deploy ----------
def comma_config(state) -> dict:
  """config.json for the comma. With a candidate on trial, 'model' is the candidate and 'baseline_model' the model
  that is on: the comma alternates them drive by drive (and uses the baseline when the driver's tile says on)."""
  dep, cand = state['deployed'], state.get('candidate')
  top = cand or dep
  config = {'version': 1, 'mode': state['mode'], 'model': f"models/{top['file']}", 'model_sha256': top['sha']}
  if cand:
    config['baseline_model'], config['baseline_sha256'] = f"models/{dep['file']}", dep['sha']
  return config


def deploy(state):
  config = comma_config(state)
  files = [state['deployed']['file']] + ([state['candidate']['file']] if state.get('candidate') else [])
  local_cfg = DATA / '.config.json'
  local_cfg.write_text(json.dumps(config))
  steps = [['ssh', *SSH_OPTS, f'comma@{COMMA}', f'mkdir -p {REMOTE_NNLC}/models']]
  for name in files:
    steps += [['scp', *SSH_OPTS, str(MODELS / name), f'comma@{COMMA}:{REMOTE_NNLC}/models/.{name}.new'],
              ['ssh', *SSH_OPTS, f'comma@{COMMA}', f'mv {REMOTE_NNLC}/models/.{name}.new {REMOTE_NNLC}/models/{name}']]
  steps += [
    ['scp', *SSH_OPTS, str(local_cfg), f'comma@{COMMA}:{REMOTE_NNLC}/.config.json.new'],
    # the model files are in place before the config names them; older model files beyond the newest four go
    ['ssh', *SSH_OPTS, f'comma@{COMMA}', f'mv {REMOTE_NNLC}/.config.json.new {REMOTE_NNLC}/config.json && '
                                          f'cd {REMOTE_NNLC}/models && ls -t | tail -n +5 | xargs -r rm --'],
  ]
  for cmd in steps:
    if subprocess.run(cmd, capture_output=True, timeout=120).returncode != 0:
      log('deploy failed at', cmd[-1][:60])
      return False
  state['pending_deploy'] = False
  log(f"deployed {' + '.join(files)} in mode {state['mode']}")
  return True


def prune():
  if SHARED_RLOGS:
    return   # the comma puller owns the shared copy
  cutoff = time.time() - KEEP_RLOG_DAYS * 86400
  for p in RLOGS.glob('*/rlog.zst'):
    if p.stat().st_mtime < cutoff and (ROWS / f'{p.parent.name}.npz').exists():
      p.unlink()


def write_status(state, routes, up, training=None):
  dep, cand = state['deployed'], state.get('candidate')
  lines = [f'updated {time.strftime("%Y-%m-%d %H:%M")}', f'comma reachable: {up}',
           f'drives stored: {len(routes)}, segments: {sum(len(v) for v in routes.values())}',
           f"mode on the car: {state['mode']}  model: {dep['file'] if dep else '-'}"
           + (f"  on trial against it: {cand['file']}" if cand else '')
           + ('  (waiting to send)' if state['pending_deploy'] else ''),
           f"training: {'weekly (gains flattened)' if state['flat_runs'] >= FLAT_RUNS_FOR_WEEKLY else 'nightly'} at {TRAIN_HOUR}:00 "
           f"with {MIN_NEW_MINUTES}+ new engaged min" + (f'  NOT NOW: {training}' if training else '  DUE')]
  failed = sum(1 for e in load_index().values() if not e.get('ok'))
  if failed:
    lines.append(f'segments that could not be read (tried again): {failed}')
  h = state.get('health')
  if h:
    lines.append(f"health of the model that is on: latest {h['drives']} drives against its first {h['drives']}: tracking error "
                 f"{h['tracking_error']['latest']:.4f} vs {h['tracking_error']['first']:.4f} ({100 * (h['ratio'] - 1):+.0f} %), "
                 f"corrections per hour {h['corrections_per_hour']}" + ('  DEGRADED: training nightly' if h['degraded'] else ''))
  elif dep and state['mode'] in ('on', 'trial'):
    lines.append(f"health of the model that is on: {len(state.get('on_drives', {}))} drives scored so far "
                 f"(compared from {2 * score.HEALTH_MIN_DRIVES})")
  if state.get('last_trial_result'):
    r = state['last_trial_result']
    info = trial_info(state)
    judged = next((v for v in reversed(state['verdicts']) if info and v['sha'] == info['nnlc']), None)
    rescored = judged is not None and r.get('score_version') and r['verdict'] != judged['verdict']
    sides = "'nnlc' = new model, 'standard' = current model" if r.get('versus') == 'current' else 'personal model against standard steering'
    lines.append(f"trial ({sides}): drives {r['drives']}, engaged min {({k: round(v) for k, v in r['engaged_min'].items()})}, "
                 f"tracking error {r['tracking_error']}, corrections per hour {r.get('overrides_per_hour')} "
                 f"(3 s or longer: {r.get('long_overrides_per_hour')}), verdict {r['verdict']} ({r.get('why', '')})"
                 + ("  RESCORE, NOT APPLIED: a verdict is applied once per model" if rescored else '')
                 + (f"  ({r['waiting']} drives not rescored yet)" if r.get('waiting') else ''))
  for h in state['history'][-5:]:
    miss = f"{h['candidate_miss']:.4f}" if h.get('candidate_miss') is not None else '-'
    lines.append(f"train {datetime.fromtimestamp(h['time']):%m-%d %H:%M} candidate {h['candidate']} miss {miss} "
                 f"current {h.get('deployed_miss')} accepted {h['accepted']}" + (f" ({h['why']})" if h.get('why') else ''))
  for v in state['verdicts'][-3:]:
    lines.append(f"verdict {datetime.fromtimestamp(v['time']):%m-%d %H:%M} {v['sha'][:12]}: {v['verdict']} ({v['why']})")
  STATUS.write_text('\n'.join(lines) + '\n')


def main():
  for d in ((ROWS, MODELS) if SHARED_RLOGS else (RLOGS, ROWS, MODELS)):
    d.mkdir(parents=True, exist_ok=True)
  log('nnlc trainer started')
  while True:
    try:
      state = load_state()
      state.setdefault('candidate', None)
      if state.get('extract_version') != EXTRACT_VERSION:
        for old in ROWS.glob('*.npz'):  # re-extract everything with the new columns
          old.unlink()
        if INDEX.exists():
          INDEX.unlink()
        state['extract_version'] = EXTRACT_VERSION
        save_json(STATE, state)   # at once: a restart during the long re-extraction must not start it over
      up = comma_up()
      if up and time.time() - state.get('comma_checked', 0) >= CAPABILITY_EVERY_S:
        can = comma_can_trial_models()
        if can is not None:
          state['comma_trials_models'], state['comma_checked'] = can, time.time()
      new, missing = pull() if up else (0, None)
      if new:
        state['last_pull'] = time.time()
      extracted = extract_new()
      routes = segments()
      update_trial(state, routes)
      update_health(state, routes)
      training = why_not_training(state, routes, datetime.now())
      if training is None:
        train_round(state, routes)
        training = why_not_training(state, routes, datetime.now())
      if up and state['pending_deploy'] and state['deployed']:
        deploy(state)
      if extracted:
        prune()
      save_json(STATE, state)
      write_status(state, routes, up, training)
    except Exception:  # noqa: BLE001
      log('cycle failed:\n' + traceback.format_exc())
    time.sleep(60)


if __name__ == '__main__':
  sys.exit(main())
