"""Bradley's Menu: toggles for 27jwong's car-specific CX-30 changes. Logic lives in opendbc/car/mazda/bradley.py."""
from opendbc.car.mazda import bradley
from openpilot.common.params import Params
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import toggle_item
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.lib.multilang import tr

RESTART_NOTE = " Applies on the next drive; changing it will restart openpilot if the car is powered on."

TOGGLES = (
  (bradley.TIRE_CORRECTION,
   "27jwong Tire Speed Correction",
   "Scales wheel speed by 2285/2179 (+4.9%) for 27jwong's oversized tires. Leave OFF on stock-size tires, " +
   "or openpilot will think you are going ~5% faster than you are."),
  (bradley.STEER_DELAY,
   "27jwong Lateral Tune (Steer Delay)",
   "ON: steerActuatorDelay 0.25 s, identified from 27jwong's CX-30 logs. OFF: 0.1 s, the Mazda default."),
  (bradley.GEN2_LONG_TUNE,
   "27jwong Longitudinal Tune (GEN2)",
   "ON: 27jwong's CX-30 gas/brake PI tune and standstill go-delay (gen2_longitudinal.py). " +
   "OFF: the stock Mazda GEN2 longitudinal PI gains."),
)


class BradleyLayout(Widget):
  def __init__(self):
    super().__init__()
    self._params = Params()
    settings = bradley.load()
    self._toggles = {}
    for key, title, desc in TOGGLES:
      self._toggles[key] = toggle_item(
        lambda t=title: tr(t),
        lambda d=desc: tr(d) + tr(RESTART_NOTE),
        settings[key],
        callback=lambda state, k=key: self._toggle_callback(state, k),
        icon="chffr_wheel.png",
      )
    self._scroller = Scroller(list(self._toggles.values()), line_separator=True, spacing=0)

  def _toggle_callback(self, state: bool, key: str):
    bradley.save(key, state)
    self._toggles[key].action_item.set_state(state)
    self._params.put_bool("OnroadCycleRequested", True, block=True)
    return True

  def show_event(self):
    super().show_event()
    self._scroller.show_event()
    settings = bradley.load()
    for key, toggle in self._toggles.items():
      toggle.action_item.set_state(settings[key])

  def _render(self, rect):
    self._scroller.render(rect)
