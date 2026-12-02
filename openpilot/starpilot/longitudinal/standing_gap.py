"""1337: stand closer behind a stopped car (2026-11-30).

Stock aims for 6 m (20 ft) behind a standing lead. Measured on 18 stops of the Elantra: 5.8 m median standing gap,
4.9-7.2 m scatter; the driver called the gaps massive. The target is now 3.5 m (11.5 ft): with the same scatter the
closest stops land near 2.4 m (8 ft).

How: the follow planner's desired distance is fixed at STOP_DISTANCE inside the generated solver, so the lead is
placed further away instead, by the difference, fading out with the lead's speed. Above TAPER_MPS (34 mph) nothing
changes: the cruise following distance is the stock one. The fade is slow on purpose: a lead that starts to roll
must not look closer than it did standing (a 5 m/s fade made the planner want to hold until the lead was 1.5 m gone).
Only the planner's target moves; forward-collision checks use the real lead position.
"""
import numpy as np

STOCK_STAND_GAP_M = 6.0        # long_mpc.STOP_DISTANCE
STAND_GAP_M = 3.5
TAPER_MPS = 15.0
CARS = frozenset({"HYUNDAI_ELANTRA_HEV_2024"})


def stand_gap_m(cp) -> float:
  """Where this car comes to rest behind a standing lead."""
  return STAND_GAP_M if getattr(cp, 'carFingerprint', None) in CARS else STOCK_STAND_GAP_M


def closer_gap_m(cp) -> float:
  """How much closer than stock this car stands (0 for every other car)."""
  return STOCK_STAND_GAP_M - stand_gap_m(cp)


# Not closer than this (2026-12-02). The planner comes to rest at different distances for different stops: about a
# meter and a half shorter behind a car that brakes to a stop in front of us than behind one already standing, and the
# closer target moved every one of them by the same 2.5 m. Bookmarked 2026-12-02 17:03:38: the lead braked from 31 mph,
# we stopped 2.2 m (7 ft) behind it. So the closer target now gives way as the real gap gets small for the speed the
# car still has: all of it is there while the lead is FLOOR_M + FLOOR_S of travel + FADE_M away or more, none of it
# once the gap is down to FLOOR_M + FLOOR_S of travel, where the planner brakes for the stock distance again.
FLOOR_M = 3.2
FLOOR_S = 0.8
FADE_M = 2.5


OPENING_MPS = 0.3   # the lead is pulling away by this much: the floor is for closing in, not for setting off


def near_scale(lead_m: float, v_ego: float, lead_mps: float | None = None) -> float:
  """How much of the closer target applies with the lead this near at this speed: 1 (all of it) down to 0. A lead
  that is pulling away gets all of it: holding the target back there would only make the car set off later than
  stock from the closer place it stands in."""
  if not np.isfinite(lead_m) or not np.isfinite(v_ego):
    return 0.0
  if lead_mps is not None and np.isfinite(lead_mps) and lead_mps - v_ego > OPENING_MPS:
    return 1.0
  return float(np.clip((lead_m - (FLOOR_M + FLOOR_S * max(v_ego, 0.0))) / FADE_M, 0.0, 1.0))


def obstacle_shift(closer_m: float, lead_speed):
  """Meters to add to a lead's obstacle position, per horizon step."""
  return closer_m * np.clip(1.0 - np.asarray(lead_speed, dtype=float) / TAPER_MPS, 0.0, 1.0)
