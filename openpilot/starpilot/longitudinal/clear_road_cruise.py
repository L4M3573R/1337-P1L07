"""1337: on a clear road below the set speed, our cruise acceleration takes the car up to it (2026-12-19).

Full-time Experimental since the 2026-12-17 merge (upstream retired Conditional Experimental; the user chose full
Experimental). The planner takes the gentlest of the follow, cruise and driving-model accelerations, and the model
speeds up gently and often settles under the set speed: "my cruise control is set to 45 and it was sticking to 35",
"takes too long to speed up" (driver, 2026-12-18/19); the same as 2026-11-20 (27-31 mph on a 40 set). Under CEM the
car drove clear roads on the cruise acceleration (our profile, the speed-curve learner's target, the Pulse and Glide
pulse), and only lights, stops and slower or stopped cars handed the speed to the model.

This gives the cruise acceleration back while the road is clear by the model's own reading:
- the model neither stops nor brakes (desiredAcceleration >= MAX_MODEL_BRAKE) and its speed forecast for the next
  FORECAST_S does not fall more than MAX_FORECAST_DROP_MPS from its own peak (forecast_drop: no light, sign, curve or
  traffic it is slowing for)
- no lead near: full strength beyond max(LEAD_CLEAR_M, LEAD_CLEAR_S of our speed), fading to nothing at
  max(LEAD_NEAR_M, LEAD_NEAR_S); a lead we are closing on counts as nearer by LEAD_CLOSING_S of the closing speed
- or behind a near lead we are not closing on (2026-12-22): a radar car the camera agrees on, not braking. The follow
  planner's acceleration then closes the gap to the driver's follow setting, as it did under CEM. The model alone let
  it grow: bookmarked 17:20:31, 32 mph on a 75 set, the car ahead at 38 mph went from 26 to 59 m (4 s) away
- at least START_GAP_MPS under the target, at MIN_SPEED_MPS or more, steering gently (fading out toward a bend)
- the planner's own blocks (driver pedals, Force Stop and its approach, stop decisions, curve speed, traffic mode,
  FCW) are passed in as `enabled`

The result never exceeds the follow planner (MPC) or the cruise acceleration, and every later bound (fuel experiment,
acceleration ceiling) still applies. It rises toward the cruise acceleration at RAMP_MPS3 so taking over is not a
jolt, and gives way to the model at once the moment any condition fails. The lead, bend and set-speed limits fade
instead of switching: as switches they pumped the gas (2026-12-21 bookmark: 43 mph, lead 77 m ahead, the 4 s line at
77 m; speeding up put the lead inside it, slowing put it outside, 0 <-> +0.75 m/s2 every second).
"""
import math

MIN_SPEED_MPS = 4.5          # 10 mph: launches stay with the model and the takeoff logic
START_GAP_MPS = 0.9          # 2 mph under the target before it takes over
END_GAP_MPS = 0.3            # ...and it keeps going until within this
END_FADE_MPS = 0.3           # fading out over the last bit before END_GAP_MPS
MAX_MODEL_BRAKE = -0.3       # the model braking harder than this has a reason: it keeps the car
FORECAST_S = 4.0
MAX_FORECAST_DROP_MPS = 0.5
MAX_LATERAL_ACCEL = 1.0      # m/s2: bends are the model's and the curve controller's
BEND_FADE_FROM = 0.7         # m/s2: fading out from here to MAX_LATERAL_ACCEL
LEAD_CLEAR_M = 60.0          # full strength with the lead beyond this and LEAD_CLEAR_S
LEAD_CLEAR_S = 4.0
LEAD_NEAR_M = 45.0           # nothing with the lead within this or LEAD_NEAR_S
LEAD_NEAR_S = 3.0
LEAD_CLOSING_S = 4.0
FOLLOW_MIN_PROB = 0.9        # a near lead to keep up with: the camera agrees with the radar
FOLLOW_CLOSING_FULL = 0.3    # m/s: full strength up to this closing speed...
FOLLOW_CLOSING_NONE = 1.5    # ...nothing from here: the model and the follow planner handle a slower car
FOLLOW_BRAKE_FULL = 0.3      # m/s2 of the lead's braking, the same way
FOLLOW_BRAKE_NONE = 0.8
RAMP_MPS3 = 1.0


def forecast_drop(speeds) -> float:
  """How far the model's own speed forecast falls from its highest point so far (m/s): a plan to slow down.

  Measured against the forecast itself, never against the car's speed: the forecast starts from the model's idea of
  the speed now, and while this boost works the car runs ahead of it, so 'under the car's speed' read as 'plans to
  slow' and cut the boost every second (2026-12-21 drive: 64 cuts against 37 boosts, 14 -> 38 mph in 18 s)."""
  peak, drop = -math.inf, 0.0
  for s in speeds:
    peak = max(peak, s)
    drop = max(drop, peak - s)
  return drop


def fade(value: float, none_at: float, full_at: float) -> float:
  """0 at none_at, 1 at full_at, straight between, clamped outside."""
  return min(1.0, max(0.0, (value - none_at) / (full_at - none_at)))


def lead_share(leads, v_ego: float) -> float:
  """How much of the boost the leads leave (0..1). Raises on a lead that cannot be read."""
  near = max(LEAD_NEAR_M, LEAD_NEAR_S * v_ego)
  clear = max(LEAD_CLEAR_M, LEAD_CLEAR_S * v_ego)
  share, first_m = 1.0, None
  for i, lead in enumerate(leads):
    if lead.present:
      distance, closing, slowing = float(lead.dRel), v_ego - float(lead.vLead), -float(lead.aLeadK)
      if not (math.isfinite(distance) and math.isfinite(closing) and math.isfinite(slowing)):   # max(0.0, nan) is 0.0
        raise ValueError('lead not finite')
      room = distance - LEAD_CLOSING_S * max(0.0, closing)
      # keeping up: the first lead must be a radar car the camera sees too; the second only has to be no nearer than it
      keep_up = 0.0
      if (lead.radar and float(lead.modelProb) >= FOLLOW_MIN_PROB) if i == 0 else (first_m is not None and distance >= first_m):
        keep_up = min(fade(closing, FOLLOW_CLOSING_NONE, FOLLOW_CLOSING_FULL), fade(slowing, FOLLOW_BRAKE_NONE, FOLLOW_BRAKE_FULL))
        if i == 0:
          first_m = distance - 2.0   # the two readings of one car differ a little
      share = min(share, max(fade(room, near, clear), keep_up))
  return share


class ClearRoadCruise:
  def __init__(self):
    self.reset()

  def reset(self):
    self.active = False
    self.extra = 0.0
    self.reason = 'idle'

  def _off(self, model_accel: float, reason: str) -> float:
    self.active = False
    self.extra = 0.0
    self.reason = reason
    return model_accel

  def update(self, *, enabled: bool, v_ego: float, target_mps: float, model_accel: float, model_stop: bool,
             model_speeds, model_times, cruise_accel: float, mpc_accel: float, lateral_accel: float, leads,
             dt: float) -> float:
    """The acceleration to use for the model's plan: the model's own, or more on a clear road below the target."""
    numbers = (v_ego, target_mps, model_accel, cruise_accel, mpc_accel, lateral_accel, dt)
    if not all(isinstance(x, (int, float)) and math.isfinite(x) for x in numbers):
      return self._off(model_accel, 'bad input')
    if not enabled:
      return self._off(model_accel, 'blocked')
    if model_stop or model_accel < MAX_MODEL_BRAKE:
      return self._off(model_accel, 'model slowing')
    if v_ego < MIN_SPEED_MPS:
      return self._off(model_accel, 'slow')
    if target_mps - v_ego < (END_GAP_MPS if self.active else START_GAP_MPS):
      return self._off(model_accel, 'at the set speed')
    if abs(lateral_accel) >= MAX_LATERAL_ACCEL:
      return self._off(model_accel, 'bend')
    try:
      ahead = [float(s) for s, t in zip(model_speeds, model_times, strict=False) if t <= FORECAST_S]
    except (TypeError, ValueError):
      ahead = []
    if len(ahead) < 2 or not all(math.isfinite(s) for s in ahead) or forecast_drop(ahead) > MAX_FORECAST_DROP_MPS:
      return self._off(model_accel, 'model plans to slow')
    try:
      share = lead_share(leads, v_ego)
    except (AttributeError, TypeError, ValueError):
      return self._off(model_accel, 'bad input')
    if share <= 0.0:
      return self._off(model_accel, 'lead')
    share *= fade(abs(lateral_accel), MAX_LATERAL_ACCEL, BEND_FADE_FROM)
    share *= fade(target_mps - v_ego, END_GAP_MPS, END_GAP_MPS + END_FADE_MPS)
    goal = min(cruise_accel, mpc_accel)
    if goal <= model_accel:
      self.active = True
      self.extra = 0.0
      self.reason = 'model fast enough'
      return model_accel
    self.active = True
    self.extra = min(share * (goal - model_accel), self.extra + RAMP_MPS3 * max(dt, 0.0))
    self.reason = 'keeping up' if mpc_accel < cruise_accel and any(lead.present for lead in leads) else 'cruise to set speed'
    return model_accel + self.extra
