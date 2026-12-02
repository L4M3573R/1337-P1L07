"""Energy ledger: split a drive into short stretches, tag each with its driving context, and total
where the wheel energy went. Observe only; this is the measurement layer the efficiency learner uses.
"""
from __future__ import annotations

import math
from collections import defaultdict
from dataclasses import dataclass, field

from openpilot.starpilot.efficiency.car_signals import climate_band
from openpilot.starpilot.efficiency.energy import step
from openpilot.starpilot.efficiency.hybrid import POWER_METER_NEUTRAL

MPH = 0.44704
STRETCH_M = 250.0
STRETCH_S = 30.0
SPEED_BANDS = ((15 * MPH, "<15 mph"), (30 * MPH, "15-30 mph"), (45 * MPH, "30-45 mph"), (60 * MPH, "45-60 mph"),
               (math.inf, "60+ mph"))
GRADE_BAND = 0.02  # +-2 % grade separates uphill / flat / downhill
CURVE_GENTLE = 0.002  # 1/m (500 m radius)
CURVE_TIGHT = 0.01  # 1/m (100 m radius)
G = 9.81
FLOW_SPEED_BIN_MPH = 2.0
FLOW_ACCEL_BIN = 0.05  # m/s^2, acceleration with the road slope removed
# Flow histogram entry: samples, ev, regen, engine (0x595 power flow), power-meter sum, then the samples with a
# BlueDriver engine reading and how many of those had the engine off (rpm), which needs no power-flow decoding.
FLOW_LEN = 7
# The fuel counter dips slightly when the dash refreshes its average (a correction, kept so the sum
# stays exact); a drop larger than this is a fill-up or a reseed, which is never bridged.
FUEL_RESET_DROP_GAL = 0.05
SOC_JUMP = 4.0     # battery % points: a reading this far from the last one is suspect
SOC_CONFIRM = 3    # ...until this many readings in a row agree with it
# Hybrid battery change is converted to fuel so a drive that drained (or charged) the battery is not
# credited (or charged) for it: about 1.32 kWh pack, and roughly 0.09 gal of fuel to put 1 kWh back
# through the engine and generator. Estimates; they only adjust the measured (BlueDriver) fuel.
BATTERY_KWH = 1.32
GAL_PER_BATTERY_KWH = 0.09
# The BlueDriver's fuel count only covers the seconds it had fuel readings for (it never bridges a pause of more
# than 2 s between them, and says how many seconds it did cover: fuel_s). Until 2026-12-02 nothing read that: a
# stretch with a pause in it kept its too-low fuel as "measured" and was judged with the rest. A stretch now needs
# FUEL_COVERAGE_MIN of its time covered. The uncovered time is compared at the BlueDriver's own reading rhythm (about
# every 1.2 to 1.7 s, logs of 2026-11-17/18), which alone moves it by a fraction of a second either way, so less than
# FUEL_GAP_SLACK_S missing (or less than half of a stretch shorter than twice that) is never called a gap; a dropped
# pause is over 2 s, and at least half of it lands in one stretch.
FUEL_COVERAGE_MIN = 0.95
FUEL_GAP_SLACK_S = 1.0


@dataclass(frozen=True)
class Sample:
  t: float  # s, monotonic
  speed: float  # m/s
  accel: float  # m/s^2
  pitch: float | None  # rad, nose up positive
  mass: float  # kg
  curvature: float = 0.0  # 1/m, absolute value is used
  lead: bool = False
  standstill: bool = False
  parked: bool = False  # in Park: car on but not being driven, never counted for anyone (2026-11-17)
  long_active: bool = False
  experimental: bool = False
  battery_raw: float | None = None  # uncalibrated hybrid battery signal, logged for later calibration
  fuel_gal: float | None = None  # gallons used since the last fill-up (dash average), None when unknown
  flow: str | None = None  # hybrid power-flow class (hybrid.FLOW_CLASSES)
  power_meter: float | None = None  # 211 = no battery flow; lower = battery driving, higher = charging
  pulse_glide: str | None = None  # Pulse and Glide phase when the mode is enabled ('off', 'pulse', 'glide', ...)
  obd_fuel_gal: float | None = None  # measured fuel burned so far (BlueDriver), None while the link is down
  soc: float | None = None  # hybrid battery charge, % (BlueDriver)
  obd_engine: bool | None = None  # engine running by the BlueDriver's rpm, None while the link is down
  obd_gap_s: float | None = None  # seconds so far the BlueDriver's fuel count did not cover (running total), None: unknown
  coolant_c: float | None = None  # engine coolant, C (BlueDriver): the comparison leaves out cold-engine driving
  # Context tags (car_signals.py, BlueDriver, GPS); recorded per stretch for the PC trip reports.
  drive_mode: str | None = None  # 'eco' / 'smart' / 'sport'
  tire_avg: float | None = None  # psi, the four tires
  tire_min: float | None = None
  ambient_c: float | None = None
  map_limit: int | None = None  # the car's map speed limit
  road_code: int | None = None  # the car's map road-type code (unverified meaning)
  fuel_level: float | None = None  # tank, %
  lat: float | None = None
  lon: float | None = None
  bearing: float | None = None  # degrees from north
  experiment: str | None = None  # 'category|context|variant' of the fuel experiment in force (experiment.py)
  climate_set_f: int | None = None  # climate setpoint, F; 0 = off (car_signals)
  cabin_f: int | None = None


def make_sample(t: float, mass: float, car_state, car_control=None, radar_state=None, selfdrive_state=None, device_motion=None,
                battery_raw: float | None = None, fuel_gal: float | None = None, power_flow=None,
                pulse_glide: str | None = None, obd_fuel_gal: float | None = None, soc: float | None = None, **tags) -> Sample:
  """Build one ledger sample from the latest messages (shared by the on-device daemon and the log report)."""
  cs, cc = car_state, car_control
  pitch = cc.orientationNED[1] if cc is not None and len(cc.orientationNED) == 3 else None
  yaw_rate = device_motion.angularVelocityDevice.z if device_motion is not None else 0.0
  lead = radar_state.leadOne if radar_state is not None else None
  return Sample(t=t, speed=cs.vEgo, accel=cs.aEgo, pitch=pitch, mass=mass, curvature=abs(yaw_rate) / max(cs.vEgo, 1.0),
                lead=bool(lead is not None and lead.present and lead.dRel < 80.0), standstill=bool(cs.standstill),
                parked=str(getattr(cs, 'gearShifter', '')) == 'park',
                long_active=bool(cc is not None and cc.longActive),
                experimental=bool(selfdrive_state is not None and selfdrive_state.experimentalMode), battery_raw=battery_raw,
                fuel_gal=fuel_gal, flow=power_flow.flow if power_flow is not None else None,
                power_meter=float(power_flow.meter) if power_flow is not None else None, pulse_glide=pulse_glide,
                obd_fuel_gal=obd_fuel_gal, soc=soc, **tags)


def grade_class(pitch: float) -> str:
  """uphill / flat / downhill for a road pitch in rad (the pitch signal's zero already taken off)."""
  grade = math.tan(pitch)
  return "uphill" if grade > GRADE_BAND else "downhill" if grade < -GRADE_BAND else "flat"


def mode_of(sample: Sample) -> str:
  if not sample.long_active:
    return "driver"
  if sample.pulse_glide is not None:
    return "pulse-glide"
  return "experimental" if sample.experimental else "chill"


@dataclass
class Stretch:
  mode: str
  start: float
  end: float = 0.0
  distance: float = 0.0
  propulsion: float = 0.0
  regen: float = 0.0
  friction: float = 0.0
  steady: float = 0.0
  pitch_m: float = 0.0  # distance-weighted pitch sum, as the sensor reads it (the zero is not taken off here)
  pitch_zero: float = 0.0  # the pitch signal's constant offset (rad) taken off for the grade class and the wheel energy
  curve_m: float = 0.0  # distance-weighted |curvature| sum
  lead_s: float = 0.0
  stopped: bool = False
  battery_sum: float = 0.0
  battery_n: int = 0
  fuel_first: float | None = None  # gallons-since-fill at the stretch start (carried from the previous stretch)
  fuel_last: float | None = None
  ev_s: float = 0.0
  regen_s: float = 0.0
  engine_s: float = 0.0
  meter_sum: float = 0.0
  meter_n: int = 0
  obd_first: float | None = None  # measured fuel counter at the stretch start
  obd_last: float | None = None
  obd_ok: bool = True  # the link stayed up for the whole stretch
  gap_first: float | None = None  # the BlueDriver's uncovered seconds (running total) at the stretch start and end
  gap_last: float | None = None
  soc_first: float | None = None
  soc_last: float | None = None
  mode_s: dict = field(default_factory=dict)  # drive mode -> seconds
  limit_s: dict = field(default_factory=dict)  # map speed limit -> seconds
  road_s: dict = field(default_factory=dict)  # map road code -> seconds
  climate_s: dict = field(default_factory=dict)  # climate band (car_signals.climate_band) -> seconds
  set_sum: float = 0.0
  set_n: int = 0
  cabin_sum: float = 0.0
  cabin_n: int = 0
  tire_sum: float = 0.0
  tire_n: int = 0
  tire_low: float | None = None
  ambient_sum: float = 0.0
  ambient_n: int = 0
  level_first: float | None = None
  level_last: float | None = None
  coolant_min: float | None = None  # coldest engine coolant seen in the stretch, C
  experiment: str | None = None  # the fuel experiment in force for the whole stretch
  v_start: float | None = None   # m/s at the stretch's start and end: the fuel judge corrects for a speed change
  v_end: float | None = None
  lat: float | None = None
  lon: float | None = None
  bearing: float | None = None

  def tag(self, sample: Sample, dt: float) -> None:
    """Accumulate the context tags of one sample interval."""
    climate = climate_band(sample.climate_set_f, sample.ambient_c)
    for bucket, key in ((self.mode_s, sample.drive_mode), (self.limit_s, sample.map_limit), (self.road_s, sample.road_code),
                        (self.climate_s, climate)):
      if key is not None:
        bucket[key] = bucket.get(key, 0.0) + dt
    if sample.tire_avg is not None and math.isfinite(sample.tire_avg):
      self.tire_sum += sample.tire_avg
      self.tire_n += 1
      low = sample.tire_min if sample.tire_min is not None else sample.tire_avg
      self.tire_low = low if self.tire_low is None else min(self.tire_low, low)
    if sample.ambient_c is not None and math.isfinite(sample.ambient_c):
      self.ambient_sum += sample.ambient_c
      self.ambient_n += 1
    if sample.climate_set_f:
      self.set_sum += sample.climate_set_f
      self.set_n += 1
    if sample.cabin_f is not None:
      self.cabin_sum += sample.cabin_f
      self.cabin_n += 1
    if sample.fuel_level is not None and math.isfinite(sample.fuel_level):
      if self.level_first is None:
        self.level_first = sample.fuel_level
      self.level_last = sample.fuel_level
    if sample.coolant_c is not None and math.isfinite(sample.coolant_c):
      self.coolant_min = sample.coolant_c if self.coolant_min is None else min(self.coolant_min, sample.coolant_c)
    if self.lat is None and sample.lat is not None and sample.lon is not None:
      self.lat, self.lon, self.bearing = sample.lat, sample.lon, sample.bearing

  def record(self) -> dict:
    """Compact per-stretch record for the drive file (trip reports, commute memory)."""
    def top(bucket):
      return max(bucket, key=bucket.get) if bucket else None
    def r(x, n=2):
      return None if x is None else round(x, n)
    flow = self.ev_s + self.regen_s + self.engine_s
    return {
      't': r(self.start, 1), 'dur': r(self.duration, 1), 'm': r(self.distance, 1), 'mode': self.mode,
      'ctx': list(self.context()[:4]), 'pitch': r(self.pitch_m / self.distance if self.distance > 0 else None, 4),
      'obd_gal': r(self.obd_fuel_gal, 5), 'soc_d': r(self.soc_delta, 2), 'dash_gal': r(self.fuel_gal, 5),
      'prop_j': round(self.propulsion), 'regen_j': round(self.regen), 'fric_j': round(self.friction),
      'ev': r(self.ev_s / flow if flow > 0 else None, 3), 'engine': r(self.engine_s / flow if flow > 0 else None, 3),
      'drive_mode': top(self.mode_s), 'limit': top(self.limit_s), 'road': top(self.road_s),
      'tire': r(self.tire_sum / self.tire_n if self.tire_n else None, 1), 'tire_low': self.tire_low,
      'ambient_c': r(self.ambient_sum / self.ambient_n if self.ambient_n else None, 1),
      'level0': r(self.level_first, 1), 'level1': r(self.level_last, 1),
      'climate': top(self.climate_s), 'set_f': r(self.set_sum / self.set_n if self.set_n else None, 1),
      'cabin_f': r(self.cabin_sum / self.cabin_n if self.cabin_n else None, 1),
      'lat': r(self.lat, 5), 'lon': r(self.lon, 5), 'bearing': r(self.bearing, 0),
      'exp': self.experiment, 'v0': r(self.v_start), 'v1': r(self.v_end), 'coolant': r(self.coolant_min, 0),
      # 'pitch' stays the raw reading (the judge works its zero out of it); 'pz' is the zero this stretch's grade
      # class and wheel energy were worked out with. No 'pz' (every drive before 2026-12-02): none was taken off.
      **({'pz': round(self.pitch_zero, 5)} if self.pitch_zero else {}),
    }

  @property
  def obd_fuel_gal(self) -> float | None:
    """Measured fuel for the stretch, or None unless the BlueDriver covered all of it."""
    if not self.obd_ok or self.obd_first is None or self.obd_last is None or not self.fuel_covered:
      return None
    return max(self.obd_last - self.obd_first, 0.0)

  @property
  def fuel_uncovered_s(self) -> float:
    """Seconds of this stretch the BlueDriver's fuel count did not cover (0 when it does not say)."""
    return 0.0 if self.gap_first is None or self.gap_last is None else self.gap_last - self.gap_first

  @property
  def fuel_covered(self) -> bool:
    """The fuel count covered at least FUEL_COVERAGE_MIN of the stretch (see FUEL_GAP_SLACK_S for what counts)."""
    missing = self.fuel_uncovered_s
    return not (missing > (1.0 - FUEL_COVERAGE_MIN) * self.duration and missing > min(FUEL_GAP_SLACK_S, 0.5 * self.duration))

  @property
  def soc_delta(self) -> float | None:
    return None if self.soc_first is None or self.soc_last is None else self.soc_last - self.soc_first

  @property
  def fuel_gal(self) -> float:
    """Real fuel burned in this stretch (dash average), 0 when unknown. A stretch that only holds a
    dash refresh correction can be slightly negative; summed over a drive the corrections cancel."""
    if self.fuel_first is None or self.fuel_last is None:
      return 0.0
    return self.fuel_last - self.fuel_first

  @property
  def duration(self) -> float:
    return max(self.end - self.start, 0.0)

  @property
  def mean_speed(self) -> float:
    return self.distance / self.duration if self.duration > 0 else 0.0

  def context(self) -> tuple[str, str, str, str, str, str]:
    """(speed band, grade, curves, traffic, who drove, drive mode). Comparisons match on everything but the one compared."""
    speed = next(label for limit, label in SPEED_BANDS if self.mean_speed < limit)
    # 2026-12-02: the pitch signal reads about +0.93 deg on level ground (experiment_learn.PITCH_ZERO_*); classed raw,
    # level road with 0.4 % of rise was "uphill" and only a 3.6 % descent "downhill". The stored zero comes off first.
    grade = grade_class(self.pitch_m / self.distance - self.pitch_zero) if self.distance > 0 else "flat"
    curve_avg = self.curve_m / self.distance if self.distance > 0 else 0.0
    curve = "curvy" if curve_avg > CURVE_TIGHT else "gentle curves" if curve_avg > CURVE_GENTLE else "straight"
    traffic = "stop-and-go" if self.stopped else "following" if self.lead_s > 0.5 * self.duration else "open road"
    drive_mode = max(self.mode_s, key=self.mode_s.get) if self.mode_s else "unknown"
    return speed, grade, curve, traffic, self.mode, drive_mode


@dataclass
class Ledger:
  stretches: list[Stretch] = field(default_factory=list)
  # Power-flow histogram for learning where the hybrid stays electric: key -> [samples, ev, regen, engine, meter sum].
  flow_hist: dict[str, list[float]] = field(default_factory=dict)
  _open: Stretch | None = None
  _last: Sample | None = None
  _fuel_carry: float | None = None
  _obd_carry: float | None = None
  _gap_carry: float | None = None
  _soc_carry: float | None = None
  # Battery readings: a sudden jump of SOC_JUMP points or more is held back until SOC_CONFIRM readings in a row agree
  # with it, so one jumpy BlueDriver reading at a stretch boundary cannot swing that stretch's battery-adjusted MPG.
  # Ordinary changes pass straight through (no lag on the drive's battery total).
  _soc_accepted: float | None = field(default=None, repr=False)
  _soc_pending: list = field(default_factory=list, repr=False)
  # The pitch signal's constant nose-up reading (rad), as the judge last measured it (store.stored_pitch_zero; the
  # recorder loads it once as the drive starts). Taken off for each stretch's grade class and wheel energy.
  pitch_zero: float = 0.0

  def _smoothed_soc(self, t: float, raw: float | None) -> float | None:
    if raw is None or not math.isfinite(raw) or not 0.0 <= raw <= 100.0:
      return self._soc_accepted
    if self._soc_accepted is None or abs(raw - self._soc_accepted) < SOC_JUMP:
      self._soc_accepted, self._soc_pending = raw, []
      return raw
    self._soc_pending = [v for v in self._soc_pending if abs(v - raw) < SOC_JUMP] + [raw]
    if len(self._soc_pending) >= SOC_CONFIRM:  # the jump is real (it stayed): accept it
      self._soc_accepted, self._soc_pending = raw, []
    return self._soc_accepted

  def _new(self, mode: str, t: float, experiment: str | None = None) -> Stretch:
    return Stretch(mode, t, t, fuel_first=self._fuel_carry, fuel_last=self._fuel_carry,
                   obd_first=self._obd_carry, obd_last=self._obd_carry, soc_first=self._soc_carry, soc_last=self._soc_carry,
                   gap_first=self._gap_carry, gap_last=self._gap_carry, experiment=experiment, pitch_zero=self.pitch_zero)

  def _track_obd(self, sample: Sample) -> None:
    s = self._open
    value = sample.obd_fuel_gal
    if value is None or not math.isfinite(value) or (self._obd_carry is not None and value < self._obd_carry):
      self._obd_carry = self._gap_carry = None  # link down, or the counter restarted: this stretch's measured fuel is incomplete
      if s is not None:
        s.obd_ok = False
    else:
      if s is not None and s.obd_first is None:
        s.obd_first = value
        s.obd_ok = s.obd_ok and s.distance == 0.0  # the link came up partway through the stretch
      self._obd_carry = value
      if s is not None:
        s.obd_last = value
      gap = sample.obd_gap_s
      if gap is None or not math.isfinite(gap):
        self._gap_carry = None   # the logger does not say what it covered: as before, the link being up is all there is
        if s is not None:
          s.gap_first = None
      else:
        if s is not None and s.gap_first is None and s.distance == 0.0:
          s.gap_first = gap
        self._gap_carry = gap
        if s is not None:
          s.gap_last = gap
    soc = self._smoothed_soc(sample.t, sample.soc) if sample.soc is not None else None
    if soc is not None:
      if s is not None and s.soc_first is None:
        s.soc_first = soc
      self._soc_carry = soc
      if s is not None:
        s.soc_last = soc

  def add(self, sample: Sample) -> None:
    if sample.parked:
      # Park (warming up, waiting, a parking-lot test): fuel burned here is nobody's driving. It used to land in the
      # driver's slow stop-and-go stretches with no miles, flattering the comma in the comparison. End the open stretch
      # and leave a gap, so nothing is carried across it.
      if self._open is not None and self._last is not None:
        self._close(self._last.t)
      self._open, self._last = None, None
      self._fuel_carry = self._obd_carry = self._gap_carry = self._soc_carry = None
      self._soc_accepted, self._soc_pending = None, []
      return
    last, self._last = self._last, sample
    mode = mode_of(sample)
    dt = sample.t - last.t if last is not None else 0.0
    if self._open is not None and not 0.0 < dt <= 1.0:
      self._obd_carry = self._gap_carry = self._soc_carry = None  # a gap: measured fuel is never carried across it
      self._soc_accepted, self._soc_pending = None, []
    else:
      self._track_obd(sample)
    if sample.fuel_gal is not None and math.isfinite(sample.fuel_gal):
      if self._fuel_carry is not None and sample.fuel_gal < self._fuel_carry - FUEL_RESET_DROP_GAL:
        self._fuel_carry = None  # the counter went backwards (fill-up or reseed): do not bridge it
        if self._open is not None:
          self._open.fuel_first = None
      if self._open is not None and self._open.fuel_first is None:
        self._open.fuel_first = sample.fuel_gal
      self._fuel_carry = sample.fuel_gal
      if self._open is not None:
        self._open.fuel_last = sample.fuel_gal
    if self._open is None:
      self._open = self._new(mode, sample.t, sample.experiment)
      return
    if not 0.0 < dt <= 1.0:  # gap in the log: start a fresh stretch
      self._close(last.t if last is not None else sample.t)
      self._fuel_carry = self._obd_carry = self._gap_carry = self._soc_carry = None
      self._soc_accepted, self._soc_pending = None, []
      self._open = self._new(mode, sample.t, sample.experiment)
      self._track_obd(sample)
      return
    s = self._open
    mode_switch = sample.drive_mode is not None and bool(s.mode_s) and sample.drive_mode not in s.mode_s
    speed = 0.5 * (sample.speed + last.speed)
    # the wheel energy on the true slope (2026-12-02: with the raw pitch every metre "climbed" 1.6 cm, about 230 N of
    # push that was never there, which the stop and approach judging reads as energy)
    e = step(speed, sample.accel, sample.pitch - self.pitch_zero if sample.pitch is not None else None, sample.mass, dt)
    d = max(speed, 0.0) * dt
    s.end = sample.t
    if s.v_start is None:
      s.v_start = last.speed
    s.v_end = sample.speed
    s.distance += d
    s.propulsion += e.propulsion_j
    s.regen += e.regen_j
    s.friction += e.friction_j
    s.steady += e.steady_j
    s.pitch_m += (sample.pitch or 0.0) * d
    s.curve_m += abs(sample.curvature) * d
    s.lead_s += dt if sample.lead else 0.0
    s.tag(sample, dt)
    s.stopped |= sample.standstill
    if sample.battery_raw is not None and math.isfinite(sample.battery_raw):
      s.battery_sum += sample.battery_raw
      s.battery_n += 1
    if sample.flow is not None:
      s.ev_s += dt if sample.flow == 'ev' else 0.0
      s.regen_s += dt if sample.flow == 'regen' else 0.0
      s.engine_s += dt if sample.flow == 'engine' else 0.0
      if sample.long_active and sample.speed > 5.0:
        self._observe_flow(sample)
    if sample.power_meter is not None and math.isfinite(sample.power_meter):
      s.meter_sum += sample.power_meter
      s.meter_n += 1
    # a new fuel experiment variant starts a new stretch, so each stretch's fuel belongs to one variant
    if (mode != s.mode or mode_switch or s.distance >= STRETCH_M or s.duration >= STRETCH_S or
        sample.experiment != s.experiment):
      self._close(sample.t)
      self._open = self._new(mode, sample.t, sample.experiment)

  def _observe_flow(self, sample: Sample) -> None:
    flat_accel = sample.accel + (G * math.sin(sample.pitch) if sample.pitch is not None else 0.0)
    speed_bin = math.floor(sample.speed / MPH / FLOW_SPEED_BIN_MPH) * FLOW_SPEED_BIN_MPH
    accel_bin = round(math.floor(flat_accel / FLOW_ACCEL_BIN) * FLOW_ACCEL_BIN, 2)
    key = f"{speed_bin:g}|{accel_bin:+.2f}|{sample.pulse_glide or mode_of(sample)}"
    entry = self.flow_hist.setdefault(key, [0, 0, 0, 0, 0.0, 0, 0])
    entry[0] += 1
    entry[1] += sample.flow == 'ev'
    entry[2] += sample.flow == 'regen'
    entry[3] += sample.flow == 'engine'
    entry[4] += sample.power_meter if sample.power_meter is not None else POWER_METER_NEUTRAL
    entry[5] += sample.obd_engine is not None
    entry[6] += sample.obd_engine is False

  def finish(self) -> list[Stretch]:
    if self._open is not None and self._last is not None:
      self._close(self._last.t)
    return self.stretches

  def _close(self, t: float) -> None:
    if self._open is not None and self._open.distance > 0:
      self._open.end = max(self._open.end, t)
      self.stretches.append(self._open)
    self._open = None


@dataclass
class Totals:
  distance: float = 0.0
  duration: float = 0.0
  propulsion: float = 0.0
  regen: float = 0.0
  friction: float = 0.0
  steady: float = 0.0
  fuel_gal: float = 0.0  # real fuel (dash average) over the stretches where it was known
  fuel_distance: float = 0.0  # metres covered by those stretches
  ev_s: float = 0.0
  regen_s: float = 0.0
  engine_s: float = 0.0
  obd_fuel_gal: float = 0.0  # measured fuel (BlueDriver) over the stretches it fully covered
  obd_distance: float = 0.0  # metres covered by those stretches
  obd_soc_delta: float = 0.0  # hybrid battery change over those stretches, % points

  def add(self, s: Stretch) -> None:
    self.distance += s.distance
    self.duration += s.duration
    self.propulsion += s.propulsion
    self.regen += s.regen
    self.friction += s.friction
    self.steady += s.steady
    if s.fuel_first is not None and s.fuel_last is not None:
      self.fuel_gal += s.fuel_gal
      self.fuel_distance += s.distance
    self.ev_s += s.ev_s
    self.regen_s += s.regen_s
    self.engine_s += s.engine_s
    if s.obd_fuel_gal is not None:
      self.obd_fuel_gal += s.obd_fuel_gal
      self.obd_distance += s.distance
      self.obd_soc_delta += s.soc_delta or 0.0

  def add_totals(self, other: Totals) -> None:
    for name in ('distance', 'duration', 'propulsion', 'regen', 'friction', 'steady', 'fuel_gal', 'fuel_distance',
                 'ev_s', 'regen_s', 'engine_s', 'obd_fuel_gal', 'obd_distance', 'obd_soc_delta'):
      setattr(self, name, getattr(self, name) + getattr(other, name))

  @property
  def mpg(self) -> float | None:
    """Real MPG where the dash fuel was known (None until there is enough of it)."""
    if self.fuel_gal <= 0.0 or self.fuel_distance < 100.0:
      return None
    return self.fuel_distance / 1609.344 / self.fuel_gal

  @property
  def obd_mpg(self) -> float | None:
    """Measured MPG (BlueDriver fuel flow), None until there is enough of it."""
    if self.obd_fuel_gal <= 0.0 or self.obd_distance < 100.0:
      return None
    return self.obd_distance / 1609.344 / self.obd_fuel_gal

  @property
  def obd_fuel_adjusted_gal(self) -> float:
    """Measured fuel with the hybrid battery change paid back (drained) or credited (charged) in fuel."""
    return self.obd_fuel_gal - self.obd_soc_delta / 100.0 * BATTERY_KWH * GAL_PER_BATTERY_KWH

  @property
  def obd_mpg_battery_adjusted(self) -> float | None:
    """Measured MPG with the hybrid battery change paid back (drained) or credited (charged) in fuel."""
    fuel = self.obd_fuel_adjusted_gal
    if fuel <= 0.0 or self.obd_distance < 100.0:
      return None
    return self.obd_distance / 1609.344 / fuel

  def per_km(self, joules: float) -> float:
    return joules / 3600.0 / (self.distance / 1000.0) if self.distance > 0 else 0.0  # Wh/km

  @property
  def excess(self) -> float:
    """Propulsion beyond what steady cruising at the same speeds and grades needed (speed changes)."""
    return max(self.propulsion - self.steady, 0.0)


def summarize(stretches: list[Stretch]) -> tuple[Totals, dict[tuple, Totals]]:
  total, by_context = Totals(), defaultdict(Totals)
  for s in stretches:
    total.add(s)
    by_context[s.context()].add(s)
  return total, dict(by_context)
