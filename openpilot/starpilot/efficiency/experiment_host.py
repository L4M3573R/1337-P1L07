"""plannerd's side of the fuel experiments (experiment.py): builds the experimenter's frame from the planner's inputs,
applies Pulse and Glide on/off through the wheel-coast owner, publishes the episode for the fuel ledger and logs
every change to the decision log. Everything else the plan carries (a lower cruise target, the downhill carry, an
acceleration cap) is applied by the longitudinal planner, after its own limits.

Config <efficiency>/experiment.json: {"mode": "on"} (default) or {"mode": "off"}; read once per drive.
"""
from __future__ import annotations

import json
import math
import time
from pathlib import Path

from openpilot.starpilot.efficiency.experiment import (BUDGET_FILE, PULSE_GLIDE_EV_CONTEXTS, STATUS_PATH, STOP_GAP_M,
                                                       DialExperimenter, Experimenter, Frame, Plan, load_budget,
                                                       load_vetoes, load_winners, save_vetoes, write_status)

KPH_TO_MS = 1 / 3.6
SOC_READ_S = 1.0
STATUS_WRITE_S = 0.5
RELOAD_CHECK_S = 5.0   # efficiencyd judges the stored drives as the drive starts: pick its result up when it lands
DRIVER_PULSE_GLIDE = 'driver toggled pulse and glide'
# The engine first stopped by itself at 61 C coolant (2026-11-19, -1 C outside, after a 10 min warm-up in Park); before
# that it ran ~1600 rpm through a whole Pulse and Glide test. Warm from ENGINE_WARM_C, cold again only below ENGINE_COLD_C.
ENGINE_ON_RPM = 50.0   # as efficiencyd: the BlueDriver's rpm at or above this is the engine running
ENGINE_WARM_C = 65.0
ENGINE_COLD_C = 50.0


def efficiency_root() -> Path:
  from openpilot.starpilot.efficiency.store import default_root
  return default_root()


def mode(root: Path) -> str:
  try:
    value = json.loads((root / 'experiment.json').read_text()).get('mode')
  except (OSError, ValueError, TypeError, AttributeError):
    return 'off'   # no (readable) config: nothing drives. It used to mean on, with the fixed presets (3-4 mph under)
  return value if value in ('on', 'off') else 'off'


def cruise_over_mph(root: Path) -> float:
  """How far over the set speed the learner may cruise when this car measures better there: experiment.json
  cruise_over_mph, 0 unless the driver set it, never more than speed_curve.OVER_MAX_MPH."""
  from openpilot.starpilot.efficiency.speed_curve import OVER_MAX_MPH
  try:
    value = json.loads((root / 'experiment.json').read_text()).get('cruise_over_mph')
    return float(min(max(value, 0.0), OVER_MAX_MPH)) if isinstance(value, (int, float)) and not isinstance(value, bool) else 0.0
  except (OSError, ValueError, TypeError, AttributeError):
    return 0.0


def speeds(root: Path) -> dict:
  """The car's measured MPG by speed, as the judge last stored it (experiments.json); {} until it has."""
  try:
    table = json.loads((root / 'experiments.json').read_text()).get('speeds')
    return table if isinstance(table, dict) else {}
  except (OSError, ValueError, TypeError, AttributeError):
    return {}


def testing(root: Path) -> dict:
  """The judge's test plan per situation (experiments.json 'testing'); {} until it has written one."""
  try:
    plan = json.loads((root / 'experiments.json').read_text()).get('testing')
    situations = plan.get('situations') if isinstance(plan, dict) else None
    return situations if isinstance(situations, dict) else {}
  except (OSError, ValueError, TypeError, AttributeError):
    return {}


def pitch_zero(root: Path) -> float:
  """The constant nose-up reading of the pitch signal, as the judge last measured it (experiments.json)."""
  from openpilot.starpilot.efficiency.store import stored_pitch_zero
  return stored_pitch_zero(root)


def stop_distance(force_stop_m: float | None, lead) -> float | None:
  """Metres to the nearer stop: Force Stop's line, or STOP_GAP_M behind a stopped car ahead; None when neither."""
  options = [force_stop_m] if isinstance(force_stop_m, (int, float)) and math.isfinite(force_stop_m) and force_stop_m > 0 else []
  if lead.present and lead.vLead < 1.0 and math.isfinite(lead.dRel):
    options.append(max(0.0, float(lead.dRel) - STOP_GAP_M))
  return min(options) if options else None


class ExperimentHost:
  def __init__(self, root: Path | None = None, status_path: Path = STATUS_PATH, clock=time.monotonic):
    self.root = root
    self.status_path = status_path
    self.clock = clock
    self.drive = None
    self.enabled = False
    self.exp = Experimenter()
    self.shadow: DialExperimenter | None = None   # engine 'shadow': the dials decide and log, the fixed variants drive
    self.driver_pulse_glide = False
    self.we_turned_pulse_glide_on = False
    self.soc: float | None = None
    self.engine_on: bool | None = None   # by the BlueDriver's rpm; None without a reading
    self.fuel_g: float | None = None     # the BlueDriver's fuel burnt this drive (grams)
    self.lift_tests: dict = {}           # speed group -> lift_test.Recorder: draws and measures its glides
    self.lift_records: list = []         # what the lift test has measured so far (read as the drive starts)
    self.lift_ctx: str | None = None     # the speed group of the learner's Pulse and Glide driving now
    # The engine for the learner's glides: the car's own power-flow mode (10 Hz, hybrid.py) with the BlueDriver's rpm
    from openpilot.starpilot.efficiency.hybrid import CAR_ENGINE_PATH, EngineWatch
    self.car_engine_path = CAR_ENGINE_PATH
    self.engine_watch = EngineWatch()
    self.glide_engine_on: bool | None = None
    self.next_soc = 0.0
    self.engine_warm = False   # no BlueDriver coolant reading yet: treated as cold
    self.next_status = 0.0
    self.log = None
    self.last_tag: str | None = None

  def _new_drive(self, drive) -> None:
    root = self.root if self.root is not None else efficiency_root()
    self.drive = drive
    self.enabled = mode(root) == 'on'
    self.root_now = root
    from openpilot.starpilot.efficiency.dials import load_state
    from openpilot.starpilot.efficiency.experiment_learn import engine
    which = engine(root)
    vetoes = load_vetoes(root / 'vetoes.json')
    dials = load_state(root / 'experiments.json')
    measured = {'speeds': speeds(root), 'cruise_over_mph': cruise_over_mph(root), 'testing': testing(root)}
    if which == 'dials':
      self.exp = DialExperimenter(vetoes=vetoes, state=dials, **measured)
      self.shadow = None
    else:
      self.exp = Experimenter(winners=load_winners(root / 'experiments.json'), vetoes=vetoes)
      self.shadow = DialExperimenter(vetoes=dict(vetoes), state=dials, **measured) if which == 'shadow' else None
    carried = load_budget(root / BUDGET_FILE)
    for exp in (self.exp, self.shadow):
      if exp is not None and carried is not None:
        exp.carry_engaged_s, exp.carry_spent_s = carried
        exp.grace_s = 0.0   # only the very first drive has nothing earned yet
    self.pitch_zero = pitch_zero(root)
    self.state_mtime = self._state_mtime()
    self.next_reload = 0.0
    self.shadow_tag: str | None = None
    self.saved_vetoes = dict(self.exp.vetoes)
    self.driver_pulse_glide = False
    self.we_turned_pulse_glide_on = False
    self.engine_warm = False
    from openpilot.starpilot.efficiency import lift_test
    self.lift_records = lift_test.load(root / lift_test.FILE)
    self.lift_tests = {}
    self.lift_ctx = None
    from openpilot.starpilot.diagnostics.features import ChangeLog
    self.log = ChangeLog('efficiency_experiment', min_gap_s=1.0)

  def _state_mtime(self) -> float | None:
    try:
      return (self.root_now / 'experiments.json').stat().st_mtime
    except OSError:
      return None

  def _reload(self, now: float) -> None:
    """The judge wrote a new experiments.json (it runs as the drive starts): take its dial centers, the car's measured
    MPG by speed and the pitch zero."""
    if now < self.next_reload:
      return
    self.next_reload = now + RELOAD_CHECK_S
    mtime = self._state_mtime()
    if mtime == self.state_mtime:
      return
    self.state_mtime = mtime
    from openpilot.starpilot.efficiency.dials import load_state
    state = load_state(self.root_now / 'experiments.json')
    table = speeds(self.root_now)
    plan = testing(self.root_now)
    for exp in (self.exp, self.shadow):
      if isinstance(exp, DialExperimenter):
        exp.state = dict(state)
        exp.speeds = table
        exp.testing = plan
    self.pitch_zero = pitch_zero(self.root_now)

  def _read_soc(self, now: float) -> None:
    if now < self.next_soc:
      return
    self.next_soc = now + SOC_READ_S
    try:
      from openpilot.starpilot.obd.bluedriverd import read_live
      doc = read_live(now=now)
      live = doc if isinstance(doc, dict) and doc.get('connected') else {}
      soc = live.get('soc')
      self.soc = float(soc) if isinstance(soc, (int, float)) and 0 <= soc <= 100 else None
      rpm = live.get('rpm')
      self.engine_on = (rpm >= ENGINE_ON_RPM if isinstance(rpm, (int, float)) and not isinstance(rpm, bool) and
                        0 <= rpm <= 10000 else None)
      fuel = live.get('fuel_g')
      self.fuel_g = float(fuel) if isinstance(fuel, (int, float)) and not isinstance(fuel, bool) and fuel >= 0 else None
      self.observe_coolant(live.get('coolant'))
    except Exception:
      self.soc = None
      self.engine_on = None
      self.fuel_g = None

  def observe_coolant(self, coolant) -> None:
    """Warm once the coolant reaches ENGINE_WARM_C; a missing reading keeps the last call (cold until one arrives)."""
    if isinstance(coolant, (int, float)) and not isinstance(coolant, bool) and -40 <= coolant <= 150:
      if coolant >= ENGINE_WARM_C:
        self.engine_warm = True
      elif coolant < ENGINE_COLD_C:
        self.engine_warm = False

  def sample(self, sm, wheel_coast, *, drive, force_stop_forcing: bool, stop_distance_m: float | None = None) -> Plan | None:
    """The plan for this cycle, or None when experiments are off or cannot run."""
    try:
      # the drive's id is deviceState's start time, which plannerd reports as 0 whenever that message is late or
      # invalid for a cycle. That is the same drive: starting over there lost the time already spent and forgot
      # that an experiment had switched Pulse and Glide on, so nothing switched it off again (2026-12-02 review).
      if drive != self.drive and (drive or self.drive is None):
        self._new_drive(drive)
      if not self.enabled:
        return None
      now = self.clock()
      self._reload(now)
      self._read_soc(now)
      owner = getattr(wheel_coast, 'owner', None)
      if owner is not None and getattr(owner, 'change_reason', '') == DRIVER_PULSE_GLIDE:
        self.driver_pulse_glide = True   # the driver chose: Pulse and Glide stays theirs for the rest of the drive
      cs, cc = sm['carState'], sm['carControl']
      lead = sm['radarState'].leadOne
      v_ego = float(cs.vEgo)
      gap = float(lead.dRel) / max(v_ego, 1.0) if lead.present else math.inf
      pitch = cc.orientationNED[1] if len(cc.orientationNED) == 3 else None
      grade = math.tan(pitch - self.pitch_zero) if pitch is not None and math.isfinite(pitch) else None
      stop_ahead = bool(force_stop_forcing or sm['modelV2'].action.shouldStop or sm['controlsState'].forceDecel or
                        (lead.present and lead.vLead < 1.0 and lead.dRel < 60.0))
      frame = Frame(now, v_ego, float(cs.vCruise) * KPH_TO_MS, bool(cc.longActive and cc.enabled), bool(cs.gasPressed),
                    bool(cs.brakePressed), bool(cs.standstill), grade, gap, stop_ahead, self.soc, self.driver_pulse_glide,
                    float(cs.aEgo), bool(cs.leftBlinker or cs.rightBlinker),
                    stop_distance_m=stop_distance(stop_distance_m, lead), engine_warm=self.engine_warm,
                    lead_d_m=float(lead.dRel) if lead.present and math.isfinite(lead.dRel) else math.inf,
                    lead_v=float(lead.vLead) if lead.present and math.isfinite(lead.vLead) else None,
                    engine_on=self.engine_on)
      plan = self.exp.sample(frame)
      if self.shadow is not None:
        shadow_plan = self.shadow.sample(frame)   # decides and logs only; its vetoes and time are never saved
        if shadow_plan.tag != self.shadow_tag:
          self.shadow_tag = shadow_plan.tag
          from openpilot.starpilot.diagnostics.features import EVENT
          from openpilot.common.swaglog import cloudlog
          cloudlog.event(EVENT, feature='efficiency_dials_shadow', tag=shadow_plan.tag, driving=plan.tag,
                         budget_left_s=round(self.shadow.budget_left_s(), 1))
      if self.exp.vetoes != self.saved_vetoes:   # the driver pressed on during a slower variant: remember it
        # merge with the file (it may have gained entries since the drive began), keeping the higher count
        path = self.root_now / 'vetoes.json'
        merged = load_vetoes(path)
        for key, count in self.exp.vetoes.items():
          merged[key] = max(merged.get(key, 0), count)
        self.exp.vetoes = dict(merged)
        self.saved_vetoes = dict(merged)
        save_vetoes(path, merged, background=True)   # this is the planner's loop: the synced write happens off it
      self._apply_pulse_glide(plan, owner, now)
      self._lift_test_step(now, owner, v_ego)
      if now >= self.next_status or plan.tag != self.last_tag:
        self.next_status = now + STATUS_WRITE_S
        self.last_tag = plan.tag
        write_status({'t': now, **self.exp.status()}, self.status_path)
      if self.log is not None:
        status = self.exp.status()
        self.log.observe({'tag': plan.tag}, {'spent_s': status['spent_s'], 'budget_left_s': status['budget_left_s'],
                                             'v_mph': round(v_ego * 2.237, 1)}, now=now)
      return plan
    except Exception as e:
      from openpilot.starpilot.diagnostics.features import log_error
      log_error('efficiency_experiment', e, where='host')
      return None

  def _apply_pulse_glide(self, plan: Plan, owner, now: float | None = None) -> None:
    if owner is None:
      return
    now = self.clock() if now is None else now
    self.lift_ctx = None
    if hasattr(owner, 'engine_on'):
      # the glide waits for EV and counts its band from there: the car's own EV state while Pulse and Glide is ours
      # (read 20 times a second only then), the BlueDriver's rpm otherwise
      car = None
      if self.we_turned_pulse_glide_on or plan.pulse_glide is True:
        from openpilot.starpilot.efficiency.hybrid import read_car_engine
        car = read_car_engine(now, self.car_engine_path)
      self.glide_engine_on = self.engine_watch.update(car, self.engine_on, now)
      owner.engine_on = self.glide_engine_on
    if self.driver_pulse_glide:
      if getattr(owner, 'tuning', None) is not None:
        owner.tuning = None   # the driver took Pulse and Glide over: their band and the normal pulse and glide
      return
    if plan.pulse_glide is True and not owner.pulse_glide:
      owner.pulse_glide = True
      owner.change_reason = 'efficiency experiment'
      self.we_turned_pulse_glide_on = True
    if plan.pulse_glide is True and self.we_turned_pulse_glide_on:
      from openpilot.starpilot.controllers.coast import PulseGlideTuning
      tuning = plan.pulse_glide_tuning
      # each glide is part of its speed group's lift test (lift_test.py): drawn lift or no lift. A lifting glide
      # counts its band from where the engine stopped (coast.PulseGlideTuning.anchor); on the highway every glide does.
      ctx = tuning[3] if tuning is not None and len(tuning) > 3 and isinstance(tuning[3], str) else None
      self.lift_ctx = ctx
      lift = self._lift_recorder(ctx).lift if ctx is not None else False
      owner.tuning = (PulseGlideTuning(*tuning[:3], lift=lift, anchor=lift or ctx in PULSE_GLIDE_EV_CONTEXTS)
                      if tuning is not None else None)
    elif hasattr(owner, 'tuning'):
      owner.tuning = None   # the driver's own Pulse and Glide, or none: their band, the normal pulse and glide
    if plan.pulse_glide is not True and self.we_turned_pulse_glide_on:
      # the experiment ended: hand back what the driver had (off) unless they took it over meanwhile
      if owner.pulse_glide:
        owner.pulse_glide = False
        owner.change_reason = 'efficiency experiment ended'
      self.we_turned_pulse_glide_on = False

  def _lift_test_step(self, now: float, owner, v_ego: float) -> None:
    """Measures the learner's highway glides for the lift test and writes each finished cycle down."""
    if owner is None:
      return
    tuning = getattr(owner, 'tuning', None)
    driving = tuning is not None and getattr(owner, 'pulse_glide', False)
    for ctx, recorder in self.lift_tests.items():   # the group driving now; any other only closes what it had open
      record = recorder.step(now, active=bool(driving and ctx == self.lift_ctx),
                             coasting=bool(getattr(owner, 'coasting', False)),
                             band_mps=tuning.band_mps if tuning is not None else 0.0, v_ego=v_ego,
                             engine_on=self.glide_engine_on, fuel_g=self.fuel_g, soc=self.soc,
                             obd_engine_on=self.engine_on, source=self.engine_watch.source)
      if record is None:
        continue
      from openpilot.common.swaglog import cloudlog
      from openpilot.starpilot.diagnostics.features import EVENT
      from openpilot.starpilot.efficiency import lift_test
      cloudlog.event(EVENT, feature='pulse_glide_lift_test', **record)
      lift_test.append_later(self.root_now / lift_test.FILE, record)

  def _lift_recorder(self, ctx: str):
    """This speed group's lift test, begun with what the file says about it so far."""
    recorder = self.lift_tests.get(ctx)
    if recorder is None:
      from openpilot.starpilot.efficiency import lift_test
      recorder = self.lift_tests[ctx] = lift_test.Recorder(lift_test.lift_share(self.lift_records, ctx), ctx=ctx)
    return recorder
