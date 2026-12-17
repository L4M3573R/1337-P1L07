import json

import pytest

from openpilot.common.params import Params
from openpilot.starpilot.ui import l4_custom as s


def test_nnlc_override_defaults_to_auto_and_round_trips(tmp_path):
  assert s.nnlc_override(tmp_path) == 'auto'
  for mode in ('off', 'on', 'auto'):
    s.set_nnlc_override(mode, tmp_path)
    assert s.nnlc_override(tmp_path) == mode
  (tmp_path / 'nnlc' / 'user.json').write_text('{"version": 1, "mode": "sideways"}')
  assert s.nnlc_override(tmp_path) == 'auto'
  with pytest.raises(ValueError):
    s.set_nnlc_override('sideways', tmp_path)


def test_curve_guard_is_off_until_turned_on(tmp_path):
  assert not s.curve_guard_enabled(tmp_path)
  s.set_curve_guard(True, tmp_path)
  assert s.curve_guard_enabled(tmp_path) and json.loads((tmp_path / 'curve_guard.json').read_text()) == {'enabled': True}
  s.set_curve_guard(False, tmp_path)
  assert not s.curve_guard_enabled(tmp_path)
  (tmp_path / 'curve_guard.json').write_text('not json')
  assert not s.curve_guard_enabled(tmp_path)


def test_pulse_glide_band_and_units(tmp_path):
  p = Params(str(tmp_path))
  assert s.pg_delta(p) == 5.0 and s.pg_delta_options(p) == s.PG_DELTAS_MPH
  s.set_pg_delta(p, 3.0)
  assert s.pg_delta(p) == 3.0
  with pytest.raises(ValueError):
    s.set_pg_delta(p, 0.0)
  with pytest.raises(ValueError):
    s.set_pg_delta(p, 7.0)   # never more than 5 mph under the set speed
  assert max(s.PG_DELTAS_MPH) == 5.0 and max(s.PG_DELTAS_KPH) == 8.0
  p.put_bool('IsMetric', True, block=True)
  assert s.pg_delta_options(p) == s.PG_DELTAS_KPH
  s.set_pg_delta(p, 8.0)
  with pytest.raises(ValueError):
    s.set_pg_delta(p, 11.0)



def test_bluedriver_tile_writes_what_the_logger_reads(tmp_path):
  from openpilot.starpilot.obd import bluedriverd
  assert not s.bluedriver_enabled(tmp_path) and not bluedriverd.enabled(tmp_path / 'bluedriver')
  s.set_bluedriver(True, tmp_path)
  assert s.bluedriver_enabled(tmp_path) and bluedriverd.enabled(tmp_path / 'bluedriver')
  s.set_bluedriver(False, tmp_path)
  assert not bluedriverd.enabled(tmp_path / 'bluedriver')


# ---------- the "comma vs you" tile never makes the screen wait (2026-12-03) ----------
# The driver: pressing L4 custom "takes way too long to load to the point it'll go back to the camera view". The panel
# read every stored drive on the screen's thread, when it was built and again when it was shown.
def _store(tmp_path):
  (tmp_path / 'efficiency' / 'drives').mkdir(parents=True)
  (tmp_path / 'efficiency' / 'tank.json').write_text('{}')


def test_the_fuel_tile_answers_at_once_and_fills_in_from_the_background(tmp_path):
  import threading
  _store(tmp_path)
  release, calls = threading.Event(), []

  def slow(root):
    calls.append(root)
    release.wait(5)
    return "this tank: comma saves 16% · 49 mi"

  tile = s.FuelHeadline(tmp_path, slow)
  assert tile.text(now=0.0) == s.FuelHeadline.WAITING      # no waiting for the slow work
  assert tile.text(now=0.1) == s.FuelHeadline.WAITING and len(calls) <= 1
  release.set()
  tile.wait()
  assert tile.text(now=0.2) == "this tank: comma saves 16% · 49 mi" and calls == [tmp_path]
  # nothing changed in the store: never worked out again, however often the screen asks
  for i in range(50):
    assert tile.text(now=10.0 + i) == "this tank: comma saves 16% · 49 mi"
  tile.wait()
  assert len(calls) == 1


def test_the_fuel_tile_shows_the_last_answer_after_a_restart_and_reworks_it_when_a_drive_is_added(tmp_path):
  import threading
  _store(tmp_path)
  answers, release = iter(["first", "second"]), threading.Event()
  release.set()

  def work(root):
    release.wait(5)
    return next(answers)

  first = s.FuelHeadline(tmp_path, work)
  first.text(now=0.0)
  first.wait()
  assert first.text(now=0.1) == "first"
  again = s.FuelHeadline(tmp_path, lambda root: pytest.fail("the store has not changed"))
  assert again.text(now=0.0) == "first"      # from the small file, at once
  again.wait()
  release.clear()
  (tmp_path / 'efficiency' / 'drives' / '20261203-053500-1.json').write_text('{}')
  assert first.text(now=100.0) == "first"    # still the old answer while the new one is worked out
  release.set()
  first.wait()
  assert first.text(now=100.1) == "second"


def test_a_drive_being_recorded_does_not_rework_the_fuel_tile_more_than_twice_a_minute(tmp_path):
  _store(tmp_path)
  calls = []
  tile = s.FuelHeadline(tmp_path, lambda root: calls.append(1) or f"answer {len(calls)}")
  tile.text(now=0.0)
  tile.wait()
  for i in range(1, 25):   # the store changes every second for 24 s
    (tmp_path / 'efficiency' / 'drives' / f'd{i}.json').write_text('{}')
    tile.text(now=float(i))
    tile.wait()
  assert len(calls) == 1
  tile.text(now=40.0)
  tile.wait()
  assert len(calls) == 2 and tile.text(now=40.1) == "answer 2"


def test_building_and_showing_the_panel_never_works_the_fuel_out_on_the_screen_thread_and_lists_it_first(tmp_path, monkeypatch):
  from unittest.mock import Mock, patch
  import openpilot.selfdrive.ui.mici.layouts.settings.l4_custom as panel
  NavScroller = panel.NavScroller  # Umbra's ReadingPage since the 2026-12-17 merge
  monkeypatch.setattr(s, 'fuel_comparison', lambda root=None: pytest.fail("worked out on the screen's thread"))
  monkeypatch.setattr(s, 'fuel_headline', lambda: "this tank: comma saves 16% · 49 mi")
  monkeypatch.setattr(s, 'storage_root', lambda: tmp_path)

  def bare(self, **kwargs):
    self._scroller = Mock()

  made = {}
  with patch.object(NavScroller, '__init__', bare), patch.object(NavScroller, 'show_event', lambda self: None), \
       patch.object(NavScroller, '_update_state', lambda self: None), \
       patch.object(panel, 'ui_state', Mock(params=Params())), \
       patch.object(panel, 'GreyBigButton', lambda title, value: made.setdefault('fuel', Mock(title=title, value=value))), \
       patch.object(panel, 'BigToggle', lambda title, **kw: Mock(title=title)), \
       patch.object(panel, 'BigMultiToggle', lambda title, options, **kw: Mock(title=title)):
    layout = panel.L4CustomLayoutMici()
    layout.show_event()
    layout._update_state()
    order = [w.title for w in layout._scroller.add_widgets.call_args.args[0]]
    assert order == ["comma vs you", "nnlc", "curve guard", "bluedriver fuel", "pulse & glide band"]
    assert made['fuel'].value == "this tank: comma saves 16% · 49 mi"
    made['fuel'].set_value.assert_not_called()   # nothing new: the tile is not redrawn every frame
    monkeypatch.setattr(s, 'fuel_headline', lambda: "this tank: comma saves 21% · 119 mi")
    layout._update_state()
    made['fuel'].set_value.assert_called_once_with("this tank: comma saves 21% · 119 mi")
