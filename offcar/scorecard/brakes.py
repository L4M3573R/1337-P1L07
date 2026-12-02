"""Hard braking by the comma that nothing on the road explains: the trace a phantom stop leaves.

One record for every time the comma itself (the driver's foot off the brake) braked at HARD_MPS2 or harder for
HARD_S, with what was going on: its speed, whether a lead was close or closing, whether the car was in a curve,
whether Experimental mode or a Force Stop was active, the blinker, and whether the car came to a stop within
STOP_WITHIN_S. "Unexplained" is braking with no lead, no curve and no stop after it: at a red light the car stops,
behind a car there is a lead, into a bend there is a curve. What is left is what a phantom stop looks like
(2026-11-25: hard braking at 75 mph in a lane change for a light that was not there).
"""
import json

HARD_MPS2 = -2.0
HARD_S = 0.5
STOP_WITHIN_S = 20.0
STOPPED_MPS = 2.0
LEAD_NEAR_S = 3.0        # a lead within this many seconds of travel...
LEAD_CLOSING_MPS = -1.0  # ...or one being closed on this fast explains braking
CURVE_MPS2 = 1.5         # lateral acceleration: braking into a bend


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
    r['unexplained'] = not (r['lead'] or r['curve'] or r['stopped'])
    self.done.append(r)

  def finish(self) -> list[dict]:
    for r in self.open:
      self._close(r)
    self.open = []
    return self.done


def summarize(rows: list[dict]) -> dict:
  return {'hard_brakes': len(rows), 'behind_a_lead': sum(r['lead'] for r in rows),
          'to_a_stop': sum(r['stopped'] and not r['lead'] for r in rows),
          'into_a_curve': sum(r['curve'] and not r['lead'] and not r['stopped'] for r in rows),
          'unexplained': sum(r['unexplained'] for r in rows),
          'unexplained_over_45': sum(r['unexplained'] and r['mph'] >= 45 for r in rows)}
