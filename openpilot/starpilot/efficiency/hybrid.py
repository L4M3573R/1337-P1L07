"""Elantra Hybrid powertrain signals on the comma's bus, decoded for the efficiency ledger.

0x595 (power flow): byte 1 tracks battery charge, byte 2 is a power meter (about 211 when no energy
flows; lower while the battery drives, higher while it charges, 255 at the limit), byte 5 is the
power-flow mode. Mode meanings were matched against the dash EV light on a recorded drive:
  16 stopped, 32 EV drive, 96 EV with regen (EV light on), 48 / 144 engine driving (battery assisting),
  128 / 160 engine on while slowing or coasting.

0x50C (CLU13, cluster): CF_Clu_AvgFCI is the dash's average fuel economy since the last fill-up
(0.1 units, US mpg here) and CF_Clu_DTE is the range in miles. Both reset when the tank is filled.

The power-flow mode as the car's own "is it in EV" (the driver, 2026-12-03: "we can't read the status of the EV from
my car? I feel like that'd be 1000 % more accurate"). It is on the bus 10 times a second; the BlueDriver's rpm comes
every 1.2 s. Matched against that rpm on the 2026-12-03 morning drive (575 highway samples, 13 EV episodes at 55 mph
and up): they agree 97 % of the time. The mode is first both ways: the rpm reads 0 a median 1.4 s after the mode
shows EV (0.1 to 2.8 s; once 7.5 s, the engine idling at 0.2 g/s all the while) and comes back 0.5 s after the mode
shows the engine. But the mode is what the dash shows, not the engine itself: 3 of the 13 were flashes of about 1 s
in which the engine never stopped. So EngineWatch calls the engine stopped when the mode shows EV and either the rpm
has read 0 or the mode has held for EV_CONFIRM_S, and calls it running the moment the mode shows it (or the rpm
comes back first). efficiencyd, which reads the bus anyway, hands the mode to plannerd through CAR_ENGINE_PATH.
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

POWER_FLOW_ADDR = 0x595
CLUSTER_ADDR = 0x50C
POWER_METER_NEUTRAL = 211

FLOW_CLASS = {16: 'stopped', 32: 'ev', 96: 'regen', 48: 'engine', 144: 'engine', 128: 'engine', 160: 'engine'}
FLOW_CLASSES = ('stopped', 'ev', 'regen', 'engine', 'other')


@dataclass(frozen=True)
class PowerFlow:
  mode: int
  flow: str  # one of FLOW_CLASSES
  meter: int
  charge: int  # battery charge, raw units


@dataclass(frozen=True)
class Cluster:
  avg_mpg: float  # average since the last fill-up
  range_mi: int


def decode_power_flow(dat: bytes) -> PowerFlow | None:
  if len(dat) < 6:
    return None
  return PowerFlow(dat[5], FLOW_CLASS.get(dat[5], 'other'), dat[2], dat[1])


def decode_cluster(dat: bytes) -> Cluster | None:
  if len(dat) != 8:
    return None
  raw = int.from_bytes(dat, 'little')
  return Cluster(((raw >> 6) & 0x3FF) * 0.1, (raw >> 24) & 0x3FF)


def scan(frames) -> tuple[PowerFlow | None, Cluster | None]:
  """Latest power flow and cluster readings in one batch of bus-0 CAN frames (address, dat, src)."""
  flow = cluster = None
  for address, dat, src in frames:
    if src != 0:
      continue
    if address == POWER_FLOW_ADDR:
      flow = decode_power_flow(dat) or flow
    elif address == CLUSTER_ADDR:
      cluster = decode_cluster(dat) or cluster
  return flow, cluster


# ---------- the car's own engine state, live (efficiencyd -> plannerd) ----------
CAR_ENGINE_PATH = Path('/dev/shm/starpilot_car_engine.json')
CAR_ENGINE_MAX_AGE_S = 1.0     # ten frames missed: the bus reading is gone, not just late
CAR_ENGINE_REWRITE_S = 0.25    # an unchanged state is written again this often, so the reader can tell it is fresh


def engine_running(flow: PowerFlow | None) -> bool | None:
  """False in EV (driving or regenerating), True with the engine in the power flow, None when the car says neither
  (stopped, a mode not seen before, no reading)."""
  if flow is None:
    return None
  return False if flow.flow in ('ev', 'regen') else True if flow.flow == 'engine' else None


class EnginePublisher:
  """efficiencyd's side: writes the state when it changes and every CAR_ENGINE_REWRITE_S while frames keep coming."""

  def __init__(self, path: Path = CAR_ENGINE_PATH):
    self.path = path
    self.last: tuple | None = None
    self.last_t = -1e9

  def publish(self, flow: PowerFlow | None, now: float) -> bool:
    if flow is None:
      return False   # no frame in this batch: nothing new to say (the file ages by itself)
    state = (engine_running(flow), flow.mode)
    if state == self.last and now - self.last_t < CAR_ENGINE_REWRITE_S:
      return False
    self.last, self.last_t = state, now
    try:
      tmp = self.path.with_suffix('.tmp')
      tmp.write_text(json.dumps({'t': round(now, 3), 'engine_on': state[0], 'mode': state[1]}, separators=(',', ':')))
      tmp.replace(self.path)
    except OSError:
      return False
    return True


def read_car_engine(now: float, path: Path = CAR_ENGINE_PATH, max_age: float = CAR_ENGINE_MAX_AGE_S) -> bool | None:
  """plannerd's side: the car's engine state, or None when it says neither or the reading is missing or old (both
  processes are on the monotonic clock)."""
  try:
    doc = json.loads(path.read_bytes())
    if isinstance(doc, dict) and isinstance(doc.get('t'), (int, float)) and 0.0 <= now - doc['t'] <= max_age:
      state = doc.get('engine_on')
      return state if isinstance(state, bool) else None
  except (OSError, ValueError, TypeError):
    pass
  return None


EV_CONFIRM_S = 1.5   # the mode's EV flashes without an engine stop lasted 0.9-1.1 s


class EngineWatch:
  """Is the engine running, from the car's power-flow mode and the BlueDriver's rpm together.

  The car's mode decides while it is there. The engine counts as stopped once the mode shows EV and that is
  confirmed: the rpm has read 0, or the mode has held EV_CONFIRM_S (a flash of EV with the engine still turning is
  not a stop). It counts as running the moment the mode shows the engine, or when an rpm that had read 0 comes
  back. Without the car's mode (another car, efficiencyd down) the rpm decides alone."""

  def __init__(self):
    self.car_ev = False       # the car is showing EV
    self.ev_since = 0.0       # ...since this time
    self.rpm_was_zero = False   # ...and the rpm has read 0 since it began to
    self.restarted = False    # ...and has come back since
    self.source: str | None = None   # 'car', 'obd' or None: what the last answer rests on

  def update(self, car: bool | None, obd: bool | None, now: float) -> bool | None:
    if car is None:
      self.car_ev = False
      self.source = 'obd' if obd is not None else None
      return obd
    self.source = 'car'
    if car:
      self.car_ev = False
      return True
    if not self.car_ev:
      self.car_ev, self.ev_since, self.rpm_was_zero, self.restarted = True, now, False, False
    if obd is False:
      self.rpm_was_zero, self.restarted = True, False
    elif obd is True and self.rpm_was_zero:
      self.restarted = True
    if self.restarted:
      return True
    return not (self.rpm_was_zero or now - self.ev_since >= EV_CONFIRM_S)

