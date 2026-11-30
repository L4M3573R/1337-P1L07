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


def obstacle_shift(closer_m: float, lead_speed):
  """Meters to add to a lead's obstacle position, per horizon step."""
  return closer_m * np.clip(1.0 - np.asarray(lead_speed, dtype=float) / TAPER_MPS, 0.0, 1.0)
