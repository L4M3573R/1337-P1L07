"""Chooses, once per drive, whether the personal NNLC feedforward steers this drive.

State lives under <starpilot storage>/nnlc/ and is written by the off-car trainer:
  config.json  {"version": 1, "mode": "off" | "trial" | "on", "model": "models/<file>.json", "model_sha256": "<hex>"}
               and, for a trial of a new model against the personal model that is already on (2026-12-02):
               "baseline_model": "models/<file>.json", "baseline_sha256": "<hex>"
  state.json   written here: drive count and the last choice, so "trial" alternates drive by drive

"trial" alternates the model with standard steering; with a baseline it alternates the new model ("model") with
the proven one ("baseline_model") instead, so a car that has earned its personal model never goes back to standard
steering to test the next one. Then the driver's "on" means the proven model.

Anything missing, malformed or mismatched means a standard drive (a bad new model next to a good baseline means the
baseline). A choice is made only at startup, never mid-drive.
"""
from __future__ import annotations

import json
import os
import re
import tempfile
from dataclasses import dataclass
from pathlib import Path

from openpilot.starpilot.lateral.nnlc.model import ModelError, NnlcModel

VERSION = 1
MODES = ('off', 'trial', 'on')
NNLC, STANDARD = 'nnlc', 'standard'
CANDIDATE, BASELINE = 'candidate', 'baseline'
_MODEL_NAME = re.compile(r'models/[A-Za-z0-9_.-]{1,96}\.json\Z')
_SHA = re.compile(r'[0-9a-f]{64}\Z')
MAX_CONFIG_BYTES = 4096


@dataclass(frozen=True)
class DriveChoice:
  mode: str  # NNLC or STANDARD
  reason: str
  model: NnlcModel | None = None
  model_sha256: str = ''
  drive: int = 0
  side: str = ''  # CANDIDATE or BASELINE in a trial of a new model against the proven one


def default_root() -> Path:
  from openpilot.starpilot.storage import starpilot_storage_root
  return starpilot_storage_root() / 'nnlc'


def _read_json(path: Path) -> dict | None:
  try:
    raw = path.read_bytes()
    if len(raw) > MAX_CONFIG_BYTES:
      return None
    doc = json.loads(raw)
    return doc if isinstance(doc, dict) and doc.get('version') == VERSION else None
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


def user_override(root: Path) -> str | None:
  """The driver's choice from the settings tile (user.json): 'off', 'on', or None to let the trial decide."""
  doc = _read_json(root / 'user.json')
  mode = doc.get('mode') if doc else None
  return mode if mode in ('off', 'on') else None


def _load(root: Path, name, sha) -> tuple[NnlcModel | None, str]:
  """(model, '') or (None, what is wrong with it)."""
  if not isinstance(name, str) or not _MODEL_NAME.fullmatch(name) or not isinstance(sha, str) or not _SHA.fullmatch(sha):
    return None, 'bad model reference'
  try:
    model, loaded_sha = NnlcModel.load(root / name)
  except (OSError, ModelError):
    return None, 'model unreadable'
  if loaded_sha != sha:
    return None, 'model checksum mismatch'
  return model, ''


def _against_baseline(root: Path, config: dict, override: str | None, model: NnlcModel | None, sha, problem: str) -> DriveChoice:
  """A trial of a new model against the personal model that is on: every drive is steered by one of the two."""
  base_sha = config.get('baseline_sha256')
  base, base_problem = _load(root, config.get('baseline_model'), base_sha)
  if base is None:
    return DriveChoice(STANDARD, f'baseline: {base_problem}')   # without its proven half there is nothing to try against
  if model is None:
    return DriveChoice(NNLC, f'new {problem}', base, base_sha, side=BASELINE)
  if override == 'on':
    # The driver's choice is the proven model; no trial bookkeeping, so the trial resumes where it was.
    return DriveChoice(NNLC, 'driver chose on', base, base_sha, side=BASELINE)
  state = _read_json(root / 'state.json') or {'version': VERSION}
  drive = int(state.get('drives', 0)) + 1 if isinstance(state.get('drives', 0), int) else 1
  same_trial = state.get('model_sha256') == sha and state.get('baseline_sha256') == base_sha
  side = BASELINE if same_trial and state.get('last_side') == CANDIDATE else CANDIDATE   # a new model drives first
  choice = (DriveChoice(NNLC, 'trial', model, sha, drive, CANDIDATE) if side == CANDIDATE else
            DriveChoice(NNLC, 'trial', base, base_sha, drive, BASELINE))
  try:
    _write_json(root / 'state.json', {'version': VERSION, 'drives': drive, 'last_choice': NNLC, 'last_side': side,
                                      'model_sha256': sha, 'baseline_sha256': base_sha})
  except OSError:
    # Without a record the next drive could repeat this choice; the proven model is the safe repeat.
    return DriveChoice(NNLC, 'state not writable', base, base_sha, side=BASELINE)
  return choice


def choose_for_drive(root: Path | None = None) -> DriveChoice:
  root = default_root() if root is None else root
  override = user_override(root)
  if override == 'off':
    return DriveChoice(STANDARD, 'driver chose off')
  config = _read_json(root / 'config.json')
  if config is None:
    return DriveChoice(STANDARD, 'not configured')
  mode = config.get('mode')
  if mode not in MODES:
    return DriveChoice(STANDARD, 'bad mode')
  if mode == 'off' and override != 'on':
    return DriveChoice(STANDARD, 'off')
  sha = config.get('model_sha256')
  model, problem = _load(root, config.get('model'), sha)
  if mode == 'trial' and ('baseline_model' in config or 'baseline_sha256' in config):
    return _against_baseline(root, config, override, model, sha, problem)
  if model is None:
    return DriveChoice(STANDARD, problem)

  if override == 'on':
    # The driver's choice: no trial bookkeeping, so the trial resumes where it was when set back to auto.
    return DriveChoice(NNLC, 'driver chose on', model, sha)
  state = _read_json(root / 'state.json') or {'version': VERSION}
  drive = int(state.get('drives', 0)) + 1 if isinstance(state.get('drives', 0), int) else 1
  if mode == 'on':
    choice = DriveChoice(NNLC, 'on', model, sha, drive)
  else:
    same_model = state.get('model_sha256') == sha and 'baseline_sha256' not in state
    last = state.get('last_choice') if same_model else STANDARD
    choice = DriveChoice(STANDARD if last == NNLC else NNLC, 'trial', model, sha, drive)
  try:
    _write_json(root / 'state.json', {'version': VERSION, 'drives': drive, 'last_choice': choice.mode, 'model_sha256': sha})
  except OSError:
    # Without a record the next drive could repeat this choice; a standard drive is the safe repeat.
    return DriveChoice(STANDARD, 'state not writable')
  return choice
