"""A drive's events, read back from its logs: what the live watch on the comma printed, without the comma online.

Fed every message of a drive in order (Review.add), it collects lines like the live watch: alerts, engage and
disengage with the pedal that did it, selfdrived stalls over 25 ms, always-on lateral going on and off with the
reason, steering faults, blocking events, processes that died, tracebacks. lines() also sums the drive up.
"""
import json
import time

IGNORE = {'preEnableStandstill', 'brakeHold', 'wrongCarMode', 'pedalPressed', 'wrongGear', 'reverseGear',
          'seatbeltNotLatched', 'parkBrake', 'doorOpen', 'gasPressedOverride', 'steerOverride', 'buttonCancel',
          'buttonEnable', 'pcmEnable', 'pcmDisable', 'silentButtonEnable', 'silentPedalPressed', 'silentBrakeHold',
          'silentWrongGear', 'silentDoorOpen', 'silentSeatbeltNotLatched', 'silentParkBrake'}
STALL_MS = 25.0
MPH = 2.237


class Review:
  def __init__(self):
    self.out: list[tuple[int, str]] = []
    self.wall_offset = None      # wall clock seconds minus log seconds, once the clock is synced
    self.mph = 0.0
    self.brake = self.gas = False
    self.steer = (False, False)
    self.last_sd = None
    self.engaged = None
    self.alert = ''
    self.lat = None
    self.fault = None
    self.events: set[str] = set()
    self.dead: set[str] = set()
    self.seen_procs = False
    self.clear_count = None
    self.first = self.last = None
    self.miles = 0.0
    self.last_cs = None
    self.engaged_s = self.aol_s = self.moving_s = 0.0
    self.stalls = 0
    self.worst_stall = 0.0
    self.disengagements = 0

  def say(self, t: int, text: str) -> None:
    self.out.append((t, text))

  def add(self, e) -> None:
    w, t = e.which(), e.logMonoTime
    if w == 'clocks':
      if e.clocks.wallTimeNanos > 1.6e18:
        self.wall_offset = e.clocks.wallTimeNanos / 1e9 - t / 1e9
    elif w == 'carState':
      c = e.carState
      dt = 0.0 if self.last_cs is None else min(max((t - self.last_cs) / 1e9, 0.0), 0.5)
      self.last_cs = t
      self.first = t if self.first is None else self.first   # the drive's length is the car's, not the boot messages'
      self.last = t
      self.mph, self.brake, self.gas = c.vEgo * MPH, c.brakePressed, c.gasPressed
      self.miles += c.vEgo * dt / 1609.344
      if c.vEgo > 1.0:
        self.moving_s += dt
        self.engaged_s += dt if self.engaged else 0.0
        self.aol_s += dt if self.lat else 0.0
      s = (c.steerFaultTemporary, c.steerFaultPermanent)
      if s != self.steer:
        if any(s):
          self.say(t, f'STEER FAULT temporary={s[0]} permanent={s[1]} at {self.mph:.0f} mph')
        self.steer = s
    elif w == 'selfdriveState':
      if self.last_sd is not None:
        gap = (t - self.last_sd) / 1e6
        if gap > STALL_MS and gap < 5000:   # a longer gap is a missing segment, not a stall
          self.stalls += 1
          self.worst_stall = max(self.worst_stall, gap)
          self.say(t, f'STALL selfdrived {gap:.1f} ms at {self.mph:.0f} mph, AOL steering {self.lat}')
      self.last_sd = t
      sd = e.selfdriveState
      if sd.enabled != self.engaged:
        if self.engaged is not None:
          why = 'brake' if self.brake else 'gas' if self.gas else 'no pedal'
          self.disengagements += not sd.enabled
          self.say(t, f'{"ENGAGED" if sd.enabled else "DISENGAGED (" + why + ")"} at {self.mph:.0f} mph, alert: {sd.alertText1 or "-"}')
        self.engaged = sd.enabled
      a1 = (sd.alertText1 or '').strip()
      if a1 != self.alert:
        if a1:
          self.say(t, f'ALERT "{a1}" / "{sd.alertText2}" ({sd.alertStatus}) at {self.mph:.0f} mph')
        self.alert = a1
    elif w == 'aolAxisState':
      a = e.aolAxisState
      if a.lateralActive != self.lat:
        if self.lat is not None:
          self.say(t, f'AOL {"ON" if a.lateralActive else "OFF"} ({a.faultReason}) at {self.mph:.0f} mph')
        self.lat = a.lateralActive
      fr = str(a.faultReason)
      if fr != self.fault:
        if self.fault is not None and fr != 'none':
          self.say(t, f'AOL faultReason {fr} at {self.mph:.0f} mph')
        self.fault = fr
    elif w == 'onroadEvents':
      now = set()
      for ev in e.onroadEvents:
        n = str(ev.name)
        if n in IGNORE and not ev.immediateDisable:
          continue
        if ev.immediateDisable or ev.softDisable or ev.permanent or ev.noEntry or ev.userDisable:
          kind = ('IMMEDIATE' if ev.immediateDisable else 'SOFT' if ev.softDisable else 'PERM' if ev.permanent else
                  'NOENTRY' if ev.noEntry else 'USERDIS')
          now.add(f'{n}[{kind}]')
      for x in sorted(now - self.events):
        self.say(t, f'EVENT {x} at {self.mph:.0f} mph')
      self.events = now
    elif w == 'logMessage':
      s = e.logMessage
      if '"aol"' in s and 'latch_clear_count' in s:
        try:
          d = json.loads(s)['msg']
        except (ValueError, KeyError, TypeError):
          return
        c = d.get('latch_clear_count')
        if self.clear_count is not None and c != self.clear_count:
          self.say(t, f"AOL latch cleared: {d.get('latch_clear_reason')} (inhibit {d.get('fault_inhibit')}, gear {d.get('gear')}) at {self.mph:.0f} mph")
        self.clear_count = c
      elif ('Traceback' in s or '"levelnum": 50' in s) and len(s) < 4000:
        self.say(t, 'LOG ' + s[:300].replace('\n', ' '))
    elif w == 'managerState':
      dead = {p.name for p in e.managerState.processes if p.shouldBeRunning and not p.running}
      if self.seen_procs:
        for x in sorted(dead - self.dead):
          self.say(t, f'PROCESS DOWN {x}')
        for x in sorted(self.dead - dead):
          self.say(t, f'process back {x}')
      self.dead, self.seen_procs = dead, True

  def stamp(self, t: int) -> str:
    into = (t - (self.first or t)) / 1e9
    if self.wall_offset is None:
      return f'+{int(into // 60):3d}:{int(into % 60):02d}'
    return time.strftime('%H:%M:%S', time.localtime(t / 1e9 + self.wall_offset))

  def summary(self) -> dict:
    return {'start': None if self.wall_offset is None or self.first is None else self.first / 1e9 + self.wall_offset,
            'minutes': 0.0 if self.first is None else (self.last - self.first) / 6e10, 'miles': self.miles,
            'engaged_share': self.engaged_s / self.moving_s if self.moving_s else 0.0,
            'aol_share': self.aol_s / self.moving_s if self.moving_s else 0.0,
            'disengagements': self.disengagements, 'stalls': self.stalls, 'worst_stall_ms': self.worst_stall,
            'events': len(self.out)}

  def lines(self) -> list[str]:
    s = self.summary()
    when = time.strftime('%Y-%m-%d %H:%M', time.localtime(s['start'])) if s['start'] else 'clock not set'
    head = (f"{when}  {s['minutes']:.0f} min, {s['miles']:.1f} mi, engaged {100 * s['engaged_share']:.0f} % of the moving time "
            f"(always-on lateral {100 * s['aol_share']:.0f} %), {s['disengagements']} disengagements, "
            f"{s['stalls']} stalls over {STALL_MS:.0f} ms (worst {s['worst_stall_ms']:.0f} ms)")
    return [head] + [f'{self.stamp(t)} {text}' for t, text in self.out]
