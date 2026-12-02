"""Signalled turns: when did the stock turn desire start, when would the map/nudge timing have started, and when
did the car really turn?

One record per blinker during which the car turned (heading changed TURNED_DEG, from the car's yaw rate). The moment
of the turn is when the wheel passed WHEEL_DEG toward the blinker (the mark the timing was fitted on, 2026-11-14)
or, in a fast shallow turn, when the heading had turned HEADING_DEG.
The decision log (starpilot_feature turn_intent, modeld) gives both starts: 'desire' is what was sent to the model
(the stock rule while blinker_turns.json is "shadow"), 'timed_turning' what the map/nudge timing decided.

A start is  good   0.3 to 3.5 s before the wheel passed the mark,
            early  more than that (the car was told to turn while still driving toward the road),
            late   after it (the driver was already turning),
            none   never during the blinker.
"""
import json
import math

TURNED_DEG = 45.0
FAST_TURNED_DEG = 30.0       # at 20 mph and faster: forks and slip roads turn less (lane changes on a curve stay under it mostly)
WHEEL_DEG = 45.0
HEADING_DEG = 15.0           # ...or the heading has turned this far: fast, shallow turns never reach the wheel mark
GOOD_S = (0.3, 3.5)
FAST_MPS = 20 * 0.44704      # the cutoff: above it a blinker is not a turn to the car


def grade(start, turn):
  if start is None:
    return 'none'
  lead = (turn - start) / 1e9
  return 'early' if lead > GOOD_S[1] else 'late' if lead < GOOD_S[0] else 'good'


class Turns:
  def __init__(self):
    self.done: list[dict] = []
    self.cur = None
    self.last_cs = None
    self.intent = {}

  def _close(self):
    c, self.cur = self.cur, None
    if c is None or c['turn'] is None:
      return
    if abs(c['heading']) < (FAST_TURNED_DEG if c['v_turn'] >= FAST_MPS else TURNED_DEG):
      return
    t = c['turn']
    self.done.append({
      't': c['t0'] / 1e9, 'side': c['side'], 'mph_at_blinker': c['v0'] * 2.237, 'mph_at_turn': c['v_turn'] * 2.237,
      'heading_deg': abs(c['heading']), 'stock': grade(c['stock'], t), 'timed': grade(c['timed'], t),
      'stock_lead_s': None if c['stock'] is None else (t - c['stock']) / 1e9,
      'timed_lead_s': None if c['timed'] is None else (t - c['timed']) / 1e9,
      'timed_by': c['timed_by'], 'timed_start_m': c['timed_start_m'], 'reasons': sorted(c['reasons'])[:6],
      'above_cutoff': bool(c['v_turn'] >= FAST_MPS), 'hands_share': c['pressed'] / max(c['n'], 1),
      'comma_steering_share': c['lat'] / max(c['n'], 1)})

  def add(self, e) -> None:
    w, t = e.which(), e.logMonoTime
    if w == 'carState':
      cs = e.carState
      dt = 0.0 if self.last_cs is None else min(max((t - self.last_cs) / 1e9, 0.0), 0.5)
      self.last_cs = t
      side = 'left' if cs.leftBlinker and not cs.rightBlinker else 'right' if cs.rightBlinker and not cs.leftBlinker else None
      if self.cur is not None and side != self.cur['side']:
        self._close()
      if side is None:
        return
      if self.cur is None:
        self.cur = {'t0': t, 'side': side, 'v0': cs.vEgo, 'heading': 0.0, 'turn': None, 'v_turn': cs.vEgo, 'stock': None,
                    'timed': None, 'timed_by': '', 'timed_start_m': None, 'reasons': set(), 'pressed': 0, 'lat': 0, 'n': 0}
        self._apply_intent(t)   # a decision logged a moment before the blinker's first carState
      c = self.cur
      c['heading'] += math.degrees(cs.yawRate) * dt
      c['n'] += 1
      c['pressed'] += bool(cs.steeringPressed)
      toward = cs.steeringAngleDeg if side == 'left' else -cs.steeringAngleDeg
      if c['turn'] is None and (toward >= WHEEL_DEG or abs(c['heading']) >= HEADING_DEG):
        c['turn'], c['v_turn'] = t, cs.vEgo
    elif w == 'carControl':
      if self.cur is not None:
        self.cur['lat'] += bool(e.carControl.latActive)
    elif w == 'logMessage' and '"turn_intent"' in e.logMessage:
      try:
        msg = json.loads(e.logMessage)['msg']
      except (ValueError, KeyError, TypeError):
        return
      if not isinstance(msg, dict) or msg.get('feature') != 'turn_intent':
        return
      self.intent = {k.split('$', 1)[0]: v for k, v in msg.items()}
      self.intent['_t'] = t
      if self.cur is not None:
        self._apply_intent(t)

  def _apply_intent(self, t: int) -> None:
    c, i = self.cur, self.intent
    if not i or t - i.get('_t', 0) > 2e9 and i.get('_t') != t:
      return
    if c['stock'] is None and i.get('desire') in (1, 2):
      c['stock'] = max(i['_t'], c['t0'])
    if c['timed'] is None and i.get('timed_turning'):
      c['timed'], c['timed_by'], c['timed_start_m'] = max(i['_t'], c['t0']), str(i.get('timed', '')), i.get('timed_start_m')
    if i.get('timed'):
      c['reasons'].add(str(i['timed']))

  def finish(self) -> list[dict]:
    self._close()
    return self.done


def summarize(turns: list[dict]) -> dict:
  """Both timings over the same turns under the cutoff, and what the faster turns (no turn help today) looked like."""
  slow = [t for t in turns if not t['above_cutoff']]
  fast = [t for t in turns if t['above_cutoff']]
  out = {'turns': len(slow), 'fast_turns': len(fast)}
  for who in ('stock', 'timed'):
    out[who] = {g: sum(1 for t in slow if t[who] == g) for g in ('good', 'early', 'late', 'none')}
  out['fast_map_would_start'] = sum(1 for t in fast if any('at the mapped road' in r for r in t['reasons']))
  return out
