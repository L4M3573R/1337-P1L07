# Umbra card pages, as upstream's own settings panels (developer.py) use since Project Umbra (2026-12-17).
from openpilot.starpilot.ui.umbra.menu_rows import ReadingPage as NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigMultiToggle, BigToggle, GreyBigButton
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.starpilot.ui import l4_custom as settings


def _fmt_delta(value: float, metric: bool) -> str:
  return f"{value:g} {'km/h' if metric else 'mph'}"


class L4CustomLayoutMici(NavScroller):
  """One tile per L4 setting. NNLC and curve guard apply from the next drive; BlueDriver logging and the
  P&G band apply live."""

  def __init__(self):
    super().__init__()
    params = ui_state.params

    self._nnlc = BigMultiToggle("nnlc", list(settings.NNLC_MODES), select_callback=self._on_nnlc,
                                description="Neural net lateral control: your own steering model, trained on your drives.\n" +
                                            "auto: the trainer's on-road trial decides.\n" +
                                            "off: always standard steering. on: always your model.\n" +
                                            "Applies from the next drive.")
    self._curve_guard = BigToggle("curve guard", initial_state=settings.curve_guard_enabled(), toggle_callback=self._on_curve_guard,
                                  description="In curves, keeps the car's inside body off a clearly seen inside lane line or road edge.\n" +
                                              "Off with the turn signal and below 18 mph. Applies from the next drive.")
    self._bluedriver = BigToggle("bluedriver fuel", initial_state=settings.bluedriver_enabled(),
                                 toggle_callback=self._on_bluedriver,
                                 description="Reads real fuel flow and hybrid battery charge from your paired BlueDriver Pro " +
                                             "during drives, for the efficiency numbers. Needs comma Bluetooth on.")
    # never worked out on the screen's thread: opening the panel used to stand still for it (settings.FuelHeadline)
    self._fuel_text = settings.fuel_headline()
    self._fuel_compare = GreyBigButton("comma vs you", self._fuel_text)
    self._metric = settings.is_metric(params)
    self._pg_options = settings.pg_delta_options(params)
    self._pg = BigMultiToggle("pulse & glide band", [_fmt_delta(v, self._metric) for v in self._pg_options], select_callback=self._on_pg,
                              description="How far below the set speed each glide coasts before the next pulse.")
    # Umbra card titles (the row keys above stay as they are for the icons and the settings code)
    self._nnlc.trial_title = "NNLC steering"
    self._bluedriver.trial_title = "BlueDriver fuel"
    self._pg.trial_title = "Pulse & glide band"
    # comma vs you first (the driver, 2026-12-03)
    self._scroller.add_widgets([self._fuel_compare, self._nnlc, self._curve_guard, self._bluedriver, self._pg])

  def show_event(self):
    super().show_event()
    self._refresh()

  def _refresh(self):
    params = ui_state.params
    self._nnlc.set_value(settings.nnlc_override())
    self._curve_guard.set_checked(settings.curve_guard_enabled())
    self._bluedriver.set_checked(settings.bluedriver_enabled())
    self._show_fuel()
    pg = settings.pg_delta(params)
    self._pg.set_value(_fmt_delta(min(self._pg_options, key=lambda v: abs(v - pg)), self._metric))

  def _show_fuel(self):
    text = settings.fuel_headline()
    if text != self._fuel_text:
      self._fuel_text = text
      self._fuel_compare.set_value(text)

  def _update_state(self):
    super()._update_state()
    self._show_fuel()   # the background answer, once it is there

  def _on_nnlc(self, value: str):
    settings.set_nnlc_override(value)

  def _on_curve_guard(self, enabled: bool):
    settings.set_curve_guard(enabled)

  def _on_bluedriver(self, enabled: bool):
    settings.set_bluedriver(enabled)

  def _on_pg(self, label: str):
    settings.set_pg_delta(ui_state.params, self._pg_options[[_fmt_delta(v, self._metric) for v in self._pg_options].index(label)])
