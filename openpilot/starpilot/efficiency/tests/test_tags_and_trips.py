"""Context tags (drive mode, tires, map) per stretch, and the PC trip reports built from them."""
import pytest

from openpilot.starpilot.efficiency import trips
from openpilot.starpilot.efficiency.car_signals import CarSignals
from openpilot.starpilot.efficiency.ledger import Ledger, Sample
from openpilot.starpilot.efficiency.store import drive_document

MILE = 1609.344


def mdps(mode):
  return bytes([0, 0, 0, 0, 0, 0, 0, (mode & 3) << 3])


def announce(byte7):
  return bytes([0, 0, 0, 0, 0, 0, 0, byte7])


def test_car_signals_decode_drive_mode_tires_and_map():
  s = CarSignals()
  assert s.drive_mode is None
  s.update([(0x381, mdps(0), 0)])
  assert s.drive_mode == 'eco'  # every drive starts in Eco
  s.update([(0x2FC, announce(0x60), 0), (0x381, mdps(1), 0)])  # as logged: announcement, then the steering flag
  assert s.drive_mode == 'sport'
  s.update([(0x2FC, announce(0x00), 0)])  # the announcement ends; Sport stays
  assert s.drive_mode == 'sport'
  s.update([(0x2FC, announce(0xA0), 0), (0x381, mdps(0), 0)])
  assert s.drive_mode == 'smart'
  s.update([(0x2FC, announce(0x00), 0), (0x44E, bytes([0x01]), 0)])  # 0x44E is not the mode
  assert s.drive_mode == 'smart'
  s.update([(0x2FC, announce(0x40), 0)])
  assert s.drive_mode == 'eco'
  s.update([(0x593, bytes.fromhex('000122232223'), 0)])  # as on the speed-test drive
  assert s.tires_psi == (34, 35, 34, 35) and s.tire_avg == 34.5 and s.tire_min == 34
  s.update([(0x593, bytes.fromhex('0000ffffffff'), 0)])  # parked: sensors asleep
  assert s.tires_psi is None
  s.update([(0x544, bytes.fromhex('4160413a00000000'), 0)])
  assert s.map_limit == 65 and s.road_code == 1
  s.update([(0x544, bytes.fromhex('ff77ffff00000000'), 0), (0x381, mdps(1), 2)])  # unknown map; other bus ignored
  assert s.map_limit is None and s.drive_mode == 'eco'



def test_missed_smart_announcement_is_inferred_from_sport_ending():
  s = CarSignals()
  s.update([(0x381, mdps(0), 0), (0x381, mdps(1), 0)])  # Sport, its announcement missed
  assert s.drive_mode == 'sport'
  s.update([(0x381, mdps(0), 0)])  # Sport ends, nothing announced: Eco > Sport > Smart, so Smart
  assert s.drive_mode == 'smart'
  s.update([(0x2FC, announce(0x40), 0)])
  assert s.drive_mode == 'eco'


def drive(seconds=60.0, **tags):
  ledger, t = Ledger(), 0.0
  while t < seconds:
    ledger.add(Sample(t=t, speed=20.0, accel=0.0, pitch=0.0, mass=1500.0, long_active=True, obd_fuel_gal=0.0004 * t, **tags))
    t += 0.05
  return ledger.finish()


def test_stretch_records_carry_the_tags():
  stretches = drive(drive_mode='sport', tire_avg=34.5, tire_min=34, ambient_c=7.0, map_limit=65, road_code=1, fuel_level=48.0,
                    lat=40.71234, lon=-74.00123, bearing=90.0)
  rec = drive_document('d', stretches)['stretches'][0]
  assert rec['drive_mode'] == 'sport' and rec['limit'] == 65 and rec['road'] == 1
  assert rec['tire'] == 34.5 and rec['tire_low'] == 34 and rec['ambient_c'] == 7.0 and rec['level0'] == 48.0
  assert rec['lat'] == 40.71234 and rec['bearing'] == 90 and rec['mode'] == 'chill' and rec['obd_gal'] > 0


def rec(miles, gal, mode='driver', **kw):
  return {'m': miles * MILE, 'dur': miles * 80, 'obd_gal': gal, 'soc_d': 0.0, 'mode': mode, **kw}


def test_trip_summary_and_breakdowns():
  records = [rec(10, 0.25, drive_mode='eco', tire=35, ambient_c=10, limit=65),
             rec(10, 0.20, 'pulse-glide', drive_mode='eco', tire=35, ambient_c=10, limit=65),
             rec(5, 0.15, drive_mode='sport', tire=32, ambient_c=-2, limit=35)]
  summary = trips.drive_summary(0.0, records, gas_price=3.0)
  assert summary['miles'] == pytest.approx(25.0) and summary['mpg'] == pytest.approx(25 / 0.60, abs=0.1)
  assert summary['you']['mpg'] == pytest.approx(37.5) and summary['comma']['mpg'] == pytest.approx(50.0)
  assert summary['cost'] == pytest.approx(1.80) and summary['drive_mode_miles'] == {'eco': 20.0, 'sport': 5.0}
  b = trips.breakdowns(records)
  assert b['drive_mode']['eco']['mpg'] == pytest.approx(20 / 0.45, abs=0.1)
  assert b['road_type']['highway (60+)']['miles'] == pytest.approx(20.0)
  assert b['tire_psi_by_temp']['50-60F | 35 psi']['mpg'] == pytest.approx(20 / 0.45, abs=0.1)
  assert b['who_by_road']['highway (60+) | comma']['mpg'] == pytest.approx(50.0)


def test_fill_up_detection_and_tank_check():
  drives = [(1.0, [rec(10, 0.25, level0=60.0, level1=58.0)]), (2.0, [rec(10, 0.25, level0=57.5, level1=55.0)]),
            (3.0, [rec(1, 0.02, level0=95.0, level1=95.0)]),
            (4.0, [rec(30, 0.6, level0=95.0, level1=90.0)])]
  fills = trips.fill_ups(drives, tank_gal=12.0)
  assert len(fills) == 1 and fills[0]['from_pct'] == 55.0 and fills[0]['gallons_added'] == pytest.approx(4.8)
  check = trips.tank_check(drives, tank_gal=12.0)
  assert check['tank_gal'] == pytest.approx(0.6) and check['measured_gal'] == pytest.approx(0.62)


def test_drive_mode_comparison_matches_context_and_driver():
  ctx = ['45-60 mph', 'flat', 'straight', 'open road']
  records = [rec(10, 0.25, ctx=ctx, drive_mode='eco'), rec(10, 0.30, ctx=ctx, drive_mode='sport'),
             rec(10, 0.20, 'chill', ctx=ctx, drive_mode='smart'),  # comma-driven Smart has no comma Eco to match
             rec(10, 0.24, ctx=['15-30 mph', 'flat', 'straight', 'stop-and-go'], drive_mode='smart')]
  out = trips.drive_mode_comparison(records)
  assert out['sport']['matched_miles'] == pytest.approx(10.0) and out['sport']['fuel_vs_eco'] == pytest.approx(0.2)
  assert out['smart']['matched_miles'] == 0 and out['smart']['fuel_vs_eco'] is None


def test_a_drive_mode_switch_starts_a_new_stretch():
  ledger, t = Ledger(), 0.0
  for i in range(200):
    ledger.add(Sample(t=t, speed=20.0, accel=0.0, pitch=0.0, mass=1500.0, drive_mode='eco' if i < 100 else 'sport'))
    t += 0.05
  stretches = ledger.finish()
  assert [s.context()[5] for s in stretches] == ['eco', 'sport']


def test_climate_setpoint_off_and_cabin_from_the_bus():
  from openpilot.starpilot.efficiency.car_signals import CABIN_ADDR, CLIMATE_ADDR
  s = CarSignals()
  assert s.climate_set_f is None and s.cabin_f is None
  s.update([(CLIMATE_ADDR, bytes([0x10, 0x10, 0x10, 0x10, 0x02, 0x88, 0x21, 0x00]), 0),
            (CABIN_ADDR, bytes([0x00, 0x00, 0xFF, 0x4B, 0, 0, 0, 0]), 0)])
  assert s.climate_set_f == 72 and s.cabin_f == 75   # 2026-11-16: 0x10 at 72 F, 0x13 at 75 F, 0x0D at 69 F
  s.update([(CLIMATE_ADDR, bytes([0x0D] * 4 + [0x02, 0x88, 0x21, 0x00]), 0)])
  assert s.climate_set_f == 69
  s.update([(CLIMATE_ADDR, bytes(4) + bytes([0x02, 0x88, 0x21, 0x00]), 0)])
  assert s.climate_set_f == 0
  s.update([(CLIMATE_ADDR, bytes([0x13] * 8), 2)])   # another bus is ignored
  assert s.climate_set_f == 0


def test_climate_band_from_setpoint_and_outside():
  from openpilot.starpilot.efficiency.car_signals import climate_band
  assert climate_band(None, 5.0) is None and climate_band(0, 5.0) == 'off' and climate_band(72, None) == 'on'
  assert climate_band(72, 4.0) == 'heat'      # 22.2 C set, 18 C of heating
  assert climate_band(72, 20.0) == 'mild'
  assert climate_band(68, 32.0) == 'cool'     # 20 C set on a 32 C day


def test_stretch_records_the_climate():
  stretches = drive(ambient_c=4.0, climate_set_f=72, cabin_f=70)
  r = drive_document('d', stretches)['stretches'][0]
  assert r['climate'] == 'heat' and r['set_f'] == 72 and r['cabin_f'] == 70
  r = drive_document('d', drive(ambient_c=4.0, climate_set_f=0))['stretches'][0]
  assert r['climate'] == 'off' and r['set_f'] is None
  r = drive_document('d', drive(ambient_c=4.0))['stretches'][0]
  assert r['climate'] is None and r['cabin_f'] is None


def test_fuel_sloshing_within_a_drive_is_not_a_fill_up():
  # 2026-11-17 review: 31 "fill-ups" in three days, every 12-point swing between two stretch readings counted
  hilly = [{'level0': 55.0, 'level1': 75.0, 'obd_gal': 0.1}, {'level0': 76.0, 'level1': 54.0, 'obd_gal': 0.1},
           {'level0': 53.0, 'level1': 70.0, 'obd_gal': 0.1}, {'level0': 58.0, 'level1': 56.0, 'obd_gal': 0.1}]
  after = [{'level0': 55.0, 'level1': 54.0, 'obd_gal': 0.1}]
  filled = [{'level0': 95.0, 'level1': 93.0, 'obd_gal': 0.1}, {'level0': 94.0, 'level1': 92.0, 'obd_gal': 0.1}]
  assert trips.fill_ups([(1.0, hilly), (2.0, after)]) == []
  fills = trips.fill_ups([(1.0, hilly), (2.0, after), (3.0, filled)], tank_gal=12.0)
  assert len(fills) == 1 and fills[0]['t'] == 3.0 and fills[0]['from_pct'] == 54.0 and fills[0]['to_pct'] == 94.5
