"""Bradley's Menu: toggles for 27jwong's car-specific CX-30 changes. Logic lives in opendbc/car/mazda/bradley.py.

StarPilot's settings rail is a fixed, pixel-positioned list that is already full on a comma 3, so the menu is a
section at the top of the Toggles page. The single hook is in starpilot/ui/runtime_app.py (search "Bradley's menu").
"""
from opendbc.car.mazda import bradley
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.widgets.list_view import text_item, toggle_item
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


def _toggle_callback(item, key: str, state: bool) -> bool:
  try:
    bradley.save(key, state)
  except OSError:
    cloudlog.exception("bradley menu: failed to save %s", key)
    item.action_item.set_state(bradley.load()[key])  # show what is actually stored
    return False
  item.action_item.set_state(state)
  Params().put_bool("OnroadCycleRequested", True, block=True)
  return True


def bradley_menu_items() -> list:
  settings = bradley.load()
  items = [text_item(lambda: tr("Bradley's Menu"), lambda: tr("27jwong CX-30 tuning"))]
  for key, title, desc in TOGGLES:
    holder = {}  # the callback needs the item it belongs to, which exists only after toggle_item returns
    item = toggle_item(lambda t=title: tr(t), lambda d=desc: tr(d) + tr(RESTART_NOTE), settings[key],
                       callback=lambda state, h=holder, k=key: _toggle_callback(h["item"], k, state), icon="chffr_wheel.png")
    holder["item"] = item
    items.append(item)
  return items


def add_bradley_menu(items: list) -> None:
  """Insert the menu at the top of a settings scroller's item list."""
  items[0:0] = bradley_menu_items()
