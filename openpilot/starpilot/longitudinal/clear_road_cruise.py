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
- no lead within max(LEAD_CLEAR_M, LEAD_CLEAR_S of our speed); nearer ones stay with the follow planner and model
- at least START_GAP_MPS under the target, at MIN_SPEED_MPS or more, steering gently
- the planner's own blocks (driver pedals, Force Stop and its approach, stop decisions, curve speed, traffic mode,
  FCW) are passed in as `enabled`

The result never exceeds the follow planner (MPC) or the cruise acceleration, and every later bound (fuel experiment,
acceleration ceiling) still applies. It rises toward the cruise acceleration at RAMP_MPS3 so taking over is not a
jolt, and gives way to the model at once the moment any condition fails.
"""
import math

MIN_SPEED_MPS = 4.5          # 10 mph: launches stay with the model and the takeoff logic
START_GAP_MPS = 0.9          # 2 mph under the target before it takes over
END_GAP_MPS = 0.3            # ...and it keeps going until within this
MAX_MODEL_BRAKE = -0.3       # the model braking harder than this has a reason: it keeps the car
FORECAST_S = 4.0
MAX_FORECAST_DROP_MPS = 0.5
MAX_LATERAL_ACCEL = 1.0      # m/s2: bends are the model's and the curve controller's
LEAD_CLEAR_M = 60.0
LEAD_CLEAR_S = 4.0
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
    clear_m = max(LEAD_CLEAR_M, LEAD_CLEAR_S * v_ego)
    try:
      if any(lead.present and float(lead.dRel) < clear_m for lead in leads):
        return self._off(model_accel, 'lead')
    except (AttributeError, TypeError, ValueError):
      return self._off(model_accel, 'bad input')
    goal = min(cruise_accel, mpc_accel)
    if goal <= model_accel:
      self.active = True
      self.extra = 0.0
      self.reason = 'model fast enough'
      return model_accel
    self.active = True
    self.extra = min(goal - model_accel, self.extra + RAMP_MPS3 * max(dt, 0.0))
    self.reason = 'cruise to set speed'
    return model_accel + self.extra
