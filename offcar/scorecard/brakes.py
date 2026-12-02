"""Hard braking by the comma that nothing on the road explains: the trace a phantom stop leaves.

One record for every time the comma itself (the driver's foot off the brake) braked at HARD_MPS2 or harder for
HARD_S, with what was going on: its speed, whether a lead was close or closing, whether the car was in a curve,
whether Experimental mode or a Force Stop was active, the blinker, and whether the car came to a stop within
STOP_WITHIN_S. kind() sorts them: behind a car there is a lead, at a red light the car stops, into a bend there is
a curve, under TURN_MAX_MPH with the blinker on it is slowing for a turn, and a Force Stop that let go again was a
light turning green. What is left ("unexplained") is what a phantom stop looks like (2026-11-25: hard braking at
75 mph in a lane change for a light that was not there).
"""
import json

HARD_MPS2 = -2.0
HARD_S = 0.5
STOP_WITHIN_S = 20.0
STOPPED_MPS = 2.0
LEAD_NEAR_S = 3.0        # a lead within this many seconds of travel...
LEAD_CLOSING_MPS = -1.0  # ...or one being closed on this fast explains braking
CURVE_MPS2 = 1.5         # lateral acceleration: braking into a bend
TURN_MAX_MPH = 30.0      # under this with the blinker on: slowing for a turn


class Brakes:
  def __init__(self):
    self.done: list[dict] = []
    self.open: list[dict] = []      # records still waiting to see whether the car stops
    self.below_since = None
    self.active = False             # inside a hard-braking stretch already recorded
    self.long_active = False
    self.experimental = False
    self.forcing = False
    self.lead = None                # (dRel, vRel) or None

  def add(self, e) -> None:
    w, t = e.which(), e.logMonoTime / 1e9
    if w == 'carControl':
      self.long_active = bool(e.carControl.longActive)
    elif w == 'selfdriveState':
      self.experimental = bool(e.selfdriveState.experimentalMode)
    elif w == 'radarState':
      lead = e.radarState.leadOne
      self.lead = (float(lead.dRel), float(lead.vRel)) if getattr(lead, 'present', getattr(lead, 'status', False)) else None
    elif w == 'logMessage' and '"force_stop"' in e.logMessage:
      try:
        msg = json.loads(e.logMessage)['msg']
        if isinstance(msg, dict) and msg.get('feature') == 'force_stop':
          self.forcing = bool({k.split('$', 1)[0]: v for k, v in msg.items()}.get('forcing'))
      except (ValueError, KeyError, TypeError):
        pass
    elif w == 'carState':
      cs = e.carState
      for r in self.open:
        r['min_mps'] = min(r['min_mps'], cs.vEgo)
      for r in [r for r in self.open if t - r['t'] >= STOP_WITHIN_S or r['min_mps'] < STOPPED_MPS]:
        self.open.remove(r)
        self._close(r)
      hard = self.long_active and not cs.brakePressed and cs.aEgo <= HARD_MPS2 and cs.vEgo > STOPPED_MPS
      if not hard:
        self.below_since, self.active = None, False
        return
      self.below_since = t if self.below_since is None else self.below_since
      if self.active or t - self.below_since < HARD_S:
        return
      self.active = True
      near = self.lead is not None and (self.lead[0] < max(cs.vEgo, 5.0) * LEAD_NEAR_S or self.lead[1] < LEAD_CLOSING_MPS)
      self.open.append({'t': t, 'mph': cs.vEgo * 2.237, 'min_mps': cs.vEgo, 'decel': float(cs.aEgo), 'lead': bool(near),
                        'curve': bool(abs(cs.yawRate) * cs.vEgo > CURVE_MPS2), 'experimental': self.experimental,
                        'force_stop': self.forcing, 'blinker': bool(cs.leftBlinker or cs.rightBlinker)})

  def _close(self, r: dict) -> None:
    r['stopped'] = r.pop('min_mps') < STOPPED_MPS
    r['unexplained'] = kind(r) == 'unexplained'
    self.done.append(r)

  def finish(self) -> list[dict]:
    for r in self.open:
      self._close(r)
    self.open = []
    return self.done


def kind(r: dict) -> str:
  """What explains one hard braking, the first that applies; 'unexplained' when nothing does."""
  if r['lead']:
    return 'behind_a_lead'
  if r['stopped']:
    return 'to_a_stop'
  if r['curve']:
    return 'into_a_curve'
  if r['blinker'] and r['mph'] < TURN_MAX_MPH:
    return 'for_a_turn'
  if r['force_stop']:
    return 'stop_let_go'
  return 'unexplained'


def summarize(rows: list[dict]) -> dict:
  out = {'hard_brakes': len(rows), 'behind_a_lead': 0, 'to_a_stop': 0, 'into_a_curve': 0, 'for_a_turn': 0,
         'stop_let_go': 0, 'unexplained': 0}
  for r in rows:
    out[kind(r)] += 1
  out['unexplained_over_45'] = sum(kind(r) == 'unexplained' and r['mph'] >= 45 for r in rows)
  return out
