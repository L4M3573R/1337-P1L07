"""Map curve speed (shadow): for every curve the car has driven, did the map plan slow where slowing was needed?

curvemapd logs one line per finished curve (starpilot_feature curve_map): the verdict from how the curve was
actually driven, whether the map had seen it, and whether its plan would have slowed for it.
  needed slowing:  'too fast' (taken faster than comfortable), 'struggled' (steering at its limit)
  driver slowed:   'manual' (for the curve or for traffic: shown beside them, not part of the bar)
  fine as driven:  'confirmed', 'too slow', 'following'
  not counted:     'turn' (signalled turns have their own speed)
"""
import json

NEEDED = ('too fast', 'struggled')     # the car itself showed it: these are what the plan is held to
MANUAL = ('manual',)                   # the driver slowed, for the curve or for something else: shown, not scored
FINE = ('confirmed', 'too slow', 'following')


class Curves:
  def __init__(self):
    self.rows: list[dict] = []

  def add(self, e) -> None:
    if e.which() != 'logMessage' or '"curve_map"' not in e.logMessage:
      return
    try:
      msg = json.loads(e.logMessage)['msg']
    except (ValueError, KeyError, TypeError):
      return
    if not isinstance(msg, dict):
      return
    msg = {k.split('$', 1)[0]: v for k, v in msg.items()}
    if msg.get('feature') == 'curve_map' and 'verdict' in msg:
      self.rows.append({'t': e.logMonoTime / 1e9, 'verdict': str(msg['verdict']), 'map_seen': bool(msg.get('map_seen')),
                        'would_have_slowed': bool(msg.get('would_have_slowed'))})

  def finish(self) -> list[dict]:
    return self.rows


def summarize(rows: list[dict]) -> dict:
  needed = [r for r in rows if r['verdict'] in NEEDED]
  manual = [r for r in rows if r['verdict'] in MANUAL]
  fine = [r for r in rows if r['verdict'] in FINE]
  by = {}
  for r in rows:
    n = by.setdefault(r['verdict'], [0, 0])
    n[0] += 1
    n[1] += r['would_have_slowed']
  return {'needed': len(needed), 'needed_slowed': sum(r['would_have_slowed'] for r in needed),
          'needed_not_on_map': sum(not r['map_seen'] for r in needed),
          'manual': len(manual), 'manual_slowed': sum(r['would_have_slowed'] for r in manual),
          'fine': len(fine), 'fine_slowed': sum(r['would_have_slowed'] for r in fine),
          'turns_skipped': sum(r['verdict'] == 'turn' for r in rows), 'by_verdict': by}
