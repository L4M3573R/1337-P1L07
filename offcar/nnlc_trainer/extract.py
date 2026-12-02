"""Per-segment extraction, done once per segment and cached as .npz.

Rows at 20 Hz whenever the torque controller reports state: inputs in NNLC order (desired-based, kept
for reference) plus the columns training and scoring need. The drive's NNLC mode event is kept too.
"""
from collections import deque

import numpy as np

from logs import events, feature_event

T_IDXS = [10.0 * (i / 32) ** 2 for i in range(33)]
FUTURE = [0.3, 0.6, 1.0, 1.5]
PAST_FRAMES = [30, 20, 10]
E = 18
EXTRA = ['v', 'a', 'dla', 'ala', 'jerk', 'ff_cur', 'out', 'pressed', 'active', 'saturated', 'lag', 't', 'steer_mode', 'drive_mode',
         'blinker',
         # v6, what the NNLC-FLM recipe learns from (learn.py): the torque actually sent (same sign as 'out'), the
         # driver's steering torque, gas, brake, the car's own network input (desiredCurvature * v^2, the request for
         # after the delay) now and 0.3/0.2/0.1 s ago, the desired lateral jerk the car feeds the network, and the
         # torque factor in use
         'applied', 'driver_torque', 'gas', 'brake', 'fdla', 'fdla_30', 'fdla_20', 'fdla_10', 'djerk', 'laf']
VERSION = 6  # bump to re-extract every stored segment (v2: steering mode flag; v3: drive mode; v4: drive mode from
            # the car's own announcement, carried across a drive's segments by resolve_route; v5: blinker, so the
            # trial can tell a lane-change nudge or a turn from a correction of the steering; v6: the NNLC-FLM
            # columns, so this trainer can retrain the model the car drives)
MDPS11 = 0x381  # byte 7 bits 3-4: the power steering's mode, 1 in Sport (heavier assist)
MODE = 0x2FC  # byte 7 announces a mode change for a few frames: 0x40 Eco, 0x60 Sport, 0xA0 Smart (0 otherwise)
ECO, SPORT, SMART_MODE, UNKNOWN = 0.0, 1.0, 2.0, -1.0  # drive_mode column (UNKNOWN until resolve_route fills it)
ANNOUNCED = {0x40: ECO, 0x60: SPORT, 0xA0: SMART_MODE}
COL = {name: E + i for i, name in enumerate(EXTRA)}


def drive_mode(steer_mode: float, announced: float) -> float:
  """This segment's view: Sport while the steering flag says so, else the mode announced earlier in this segment."""
  return SPORT if steer_mode == 1 else announced


def resolve_route(segments: list[tuple[int, np.ndarray, float]]) -> list[np.ndarray]:
  """Fill UNKNOWN drive modes across one drive's segments, in order: [(segment number, rows, mode at segment end)].

  The car starts every drive in Eco; the mode button cycles Eco > Sport > Smart > Eco, so Sport ending with no
  announcement seen means Smart. A drive whose first segment is missing starts UNKNOWN (trained on as Eco is)."""
  out = []
  carry = ECO if segments and segments[0][0] == 0 else UNKNOWN
  for _, rows, end in segments:
    rows = rows.copy()
    if len(rows):
      dm, sm = rows[:, COL['drive_mode']], rows[:, COL['steer_mode']]
      for i in range(len(rows)):
        if sm[i] == 1 or dm[i] == SPORT:  # the flag, or Sport announced a moment before the flag flips
          dm[i] = carry = SPORT
        elif dm[i] >= 0:
          carry = dm[i]
        else:
          if carry == SPORT:
            carry = SMART_MODE  # Sport ended (possibly across a segment boundary) without an announcement seen
          dm[i] = carry
    if end >= 0:
      carry = end
    out.append(rows)
  return out


def extract(path):
  """Returns (rows, nnlc mode event dict or None, wall-clock seconds of the segment or 0, drive mode at its end)."""
  model = cs = None
  roll, laf, lag = 0.0, 2.964, 0.25
  dla_hist, roll_hist, fdla_hist = deque(maxlen=30), deque(maxlen=30), deque(maxlen=30)
  rows, last, mode, t0, wall = [], 0, None, None, 0.0
  applied = 0.0
  steer_mode = -1.0  # unknown until the first MDPS11 frame
  announced = UNKNOWN
  for e in events(path):
    w = e.which()
    if w == 'clocks' and e.clocks.wallTimeNanos > 1.6e18:
      wall = e.clocks.wallTimeNanos / 1e9  # the last one: the clock is synced by then
    elif w == 'modelV2':
      model = e.modelV2
    elif w == 'vehicleParameters':
      roll = e.vehicleParameters.roll
    elif w == 'lateralDelay':
      if e.lateralDelay.lateralDelay > 0:
        lag = e.lateralDelay.lateralDelay
    elif w == 'lateralTorqueParameters':
      tp = e.lateralTorqueParameters
      if tp.useParams and tp.latAccelFactorFiltered > 0:
        laf = tp.latAccelFactorFiltered
    elif w == 'carState':
      cs = e.carState
    elif w == 'carOutput':
      applied = -e.carOutput.actuatorsOutput.torque  # actuators carry -output_torque; 'out' is -torqueState.output
    elif w == 'can':
      for c in e.can:
        if c.address == MDPS11 and c.src == 0 and len(c.dat) == 8:
          new = float((c.dat[7] >> 3) & 3)
          if new == 1:
            announced = SPORT
          elif steer_mode == 1 and announced == SPORT:
            announced = SMART_MODE  # Sport ended with no announcement seen: the next mode in the cycle
          steer_mode = new
        elif c.address == MODE and c.src == 0 and len(c.dat) == 8 and c.dat[7] in ANNOUNCED:
          announced = ANNOUNCED[c.dat[7]]
    elif w == 'logMessage' and mode is None:
      mode = feature_event(e.logMessage, 'nnlc')
    elif w == 'controlsState' and model is not None and cs is not None:
      ctl = e.controlsState
      lcs = ctl.lateralControlState
      if lcs.which() != 'torqueState':
        continue
      ts = lcs.torqueState
      dla_hist.append(ts.desiredLateralAccel)
      roll_hist.append(roll)
      fdla_hist.append(ctl.desiredCurvature * cs.vEgo ** 2)
      if len(dla_hist) < 30 or e.logMonoTime - last < 50_000_000 or cs.vEgo < 2.0:
        continue
      last = e.logMonoTime
      t0 = e.logMonoTime if t0 is None else t0
      acc_y, ori_x = list(model.acceleration.y), list(model.orientation.x)
      if len(acc_y) != 33 or len(ori_x) != 33:
        continue
      v, a = cs.vEgo, cs.aEgo
      dla, ala = ts.desiredLateralAccel, ts.actualLateralAccel
      fut_t = [t + lag for t in FUTURE]
      fut_t = [t + 0.5 * a * (t / max(v, 1.0)) for t in fut_t]
      jerk = (np.interp(lag, T_IDXS, acc_y) - dla) / lag
      x = [v, dla, (dla - ala) + 0.4 * jerk, roll] + [dla_hist[-f] for f in PAST_FRAMES] + \
          [float(np.interp(t, T_IDXS, acc_y)) for t in fut_t] + [roll_hist[-f] for f in PAST_FRAMES] + \
          [float(np.interp(t, T_IDXS, ori_x)) + roll for t in fut_t]
      rows.append(x + [v, a, dla, ala, jerk, ts.f / laf, -ts.output, float(cs.steeringPressed), float(ts.active),
                       float(ts.saturated), lag, (e.logMonoTime - t0) / 1e9,  # seconds into the segment (float32-safe)
                       steer_mode, drive_mode(steer_mode, announced), float(cs.leftBlinker or cs.rightBlinker),
                       applied, cs.steeringTorque, float(cs.gasPressed), float(cs.brakePressed), fdla_hist[-1],
                       fdla_hist[-30], fdla_hist[-20], fdla_hist[-10], ts.desiredLateralJerk, laf])
  return np.array(rows, dtype=np.float32).reshape(-1, E + len(EXTRA)), mode, wall, announced
