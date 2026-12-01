"""Bradley's Menu: CX-30 settings over 27jwong's branch. Logic lives in opendbc/car/mazda/bradley.py.

StarPilot's settings rail is a fixed, pixel-positioned list that is already full on a comma 3, so the menu is a
section at the top of the Toggles page. The single hook is in starpilot/ui/runtime_app.py (search "Bradley's menu").
Descriptions support only <b>, <ul>/<li>, <br> and headings (no tables), so comparisons are ON/OFF lists.
"""
from opendbc.car.mazda import bradley
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.widgets.list_view import multiple_button_item, text_item, toggle_item
from openpilot.system.ui.lib.multilang import tr

RESTART_NOTE = "<br><br>Applies on the next drive; changing it restarts openpilot if the car is on."

TOGGLES = (
  (bradley.TIRE_CORRECTION,
   "27jwong Tire Speed Correction",
   "Speed correction for 27jwong's oversized tires (2285 mm vs the stock 2179 mm circumference)." +
   "<ul><li><b>ON (27jwong):</b> wheel speed × 1.049</li>" +
   "<li><b>OFF (stock tire size):</b> wheel speed × 1.000</li></ul>" +
   "Leave OFF unless your tires are 27jwong's size, or openpilot will think you are going ~5% faster than you are."),
  (bradley.GEN2_LONG_TUNE,
   "Longitudinal Tune: 27jwong / MoreTore",
   "Gas/brake tune used whenever openpilot controls speed. <b>ON</b> = 27jwong (gen2_longitudinal.py) · " +
   "<b>OFF</b> = MoreTore (identical in StarPilot-dev and mazda-frogpilot)." +
   "<ul><li><b>Proportional gain (kp):</b> ON 0.2–0.5 by speed · OFF 0</li>" +
   "<li><b>Integral gain (ki):</b> ON 1.0 · OFF 0.1</li>" +
   "<li><b>Feedforward:</b> both pass the planner's request straight through</li>" +
   "<li><b>Speed-error filter:</b> ON 0.10 s low-pass (bypassed above 1.5 m/s²) · OFF none</li>" +
   "<li><b>Brake overshoot cap:</b> ON feedback may brake at most 0.1 m/s² past the plan · OFF none</li>" +
   "<li><b>Go-delay at a stop:</b> ON 0.2 s of steady 'go' before pulling away · OFF none</li>" +
   "<li><b>Actuator delay, stop accel, start speed:</b> same either way (0.35 s, −0.5 m/s², 0.2 m/s)</li></ul>" +
   "No effect in MRCC mode. In MRCC S&G mode only the go-delay matters (it times when the comma releases a stop)."),
)

LATERAL_PROFILES = ((bradley.JWONG, "27jwong"), (bradley.MORETORE, "MoreTore"), (bradley.FROGPILOT, "FrogPilot"))
LATERAL_DESCRIPTION = (
  "Steering tune. <b>27jwong</b> = fitted to his CX-30 · <b>MoreTore</b> = StarPilot-dev · " +
  "<b>FrogPilot</b> = mazda-frogpilot (your previous branch)." +
  "<ul><li><b>Steer delay:</b> 27jwong 0.25 s · MoreTore 0.5 s · FrogPilot 0.335 s (openpilot adds 0.2 s to each)</li>" +
  "<li><b>Torque curve a, b, c, offset:</b> 27jwong 6.694, 0.712, 0.215, +0.023 · MoreTore and FrogPilot " +
  "4.687, 0.800, 0.182, none</li>" +
  "<li><b>Lat-accel factor:</b> 27jwong 1.1 · MoreTore 1.45 · FrogPilot 1.45</li>" +
  "<li><b>Friction:</b> 27jwong 0.367 · MoreTore 0.238 · FrogPilot 0.33</li>" +
  "<li><b>Center of mass from front:</b> 27jwong 41% · MoreTore 38% · FrogPilot 41% of wheelbase</li>" +
  "<li><b>Steer while stopped:</b> 27jwong yes · MoreTore yes · FrogPilot no</li></ul>" +
  "Steering limits are the same in all three. FrogPilot copies that branch's tune values; StarPilot's newer " +
  "steering controller code is still used, so it is a close replica, not an identical one.")

LONG_MODES = ("Blended", "openpilot", "MRCC", "MRCC S&G")
LONG_MODE_DESCRIPTION = (
  "Who controls gas and brake. openpilot always steers." +
  "<ul><li><b>Blended:</b> MRCC while cruising; crossfades to openpilot below 6.5 mph, at the 1-bar distance setting, " +
  "in experimental mode, and when a lead car is closer than 0.9 s or under 12 s to impact.</li>" +
  "<li><b>openpilot:</b> openpilot controls speed at all times (camera-based; MRCC's request is ignored).</li>" +
  "<li><b>MRCC:</b> stock Mazda radar cruise controls speed at all times; openpilot passes its commands through " +
  "unchanged, including stops: after ~3 s stopped, press Resume or tap the gas. Experimental mode and the " +
  "longitudinal tune do nothing. StarPilot's always-on lateral is unavailable.</li>" +
  "<li><b>MRCC S&G:</b> MRCC controls gas and brake, but the comma handles stop-and-go: it holds the car at a " +
  "stop (up to 6 s) and releases it when openpilot's planner (camera) says the lead has moved, you press the gas, " +
  "or MRCC asks to resume. Like MoreTore's mazda-frogpilot with openpilot long off. Whether MRCC then pulls away " +
  "on its own after a long stop is untested on GEN2.</li></ul>" +
  "In every mode the stock ACC command is relayed through the comma, so a comma fault still interrupts MRCC.")


def _request_restart() -> None:
  Params().put_bool("OnroadCycleRequested", True, block=True)


def _toggle_callback(item, key: str, state: bool) -> bool:
  try:
    bradley.save(key, state)
  except OSError:
    cloudlog.exception("bradley menu: failed to save %s", key)
    item.action_item.set_state(bradley.load()[key])  # show what is actually stored
    return False
  item.action_item.set_state(state)
  _request_restart()
  return True


def _current_long_mode() -> int:
  settings = bradley.load()
  if settings[bradley.MRCC_ONLY]:
    return 2
  if settings[bradley.MRCC_SNG]:
    return 3
  return 0 if Params().get_bool("BlendedACC") else 1


def _long_mode_callback(item, index: int) -> None:
  try:
    bradley.save(bradley.MRCC_ONLY, index == 2)
    bradley.save(bradley.MRCC_SNG, index == 3)
    if index in (0, 1):
      Params().put_bool("BlendedACC", index == 0, block=True)
  except OSError:
    cloudlog.exception("bradley menu: failed to save long mode")
  item.action_item.set_selected_button(_current_long_mode())
  _request_restart()


def _lateral_callback(item, index: int) -> None:
  try:
    bradley.save(bradley.LATERAL_PROFILE, LATERAL_PROFILES[index][0])
  except (OSError, ValueError):
    cloudlog.exception("bradley menu: failed to save lateral profile")
  item.action_item.set_selected_button(_current_lateral_profile())
  _request_restart()


def _current_lateral_profile() -> int:
  current = bradley.load()[bradley.LATERAL_PROFILE]
  return next(i for i, (key, _) in enumerate(LATERAL_PROFILES) if key == current)


def bradley_menu_items() -> list:
  settings = bradley.load()
  items = [text_item(lambda: tr("Bradley's Menu"), lambda: tr("CX-30 tuning"))]

  mode_holder = {}
  mode = multiple_button_item(lambda: tr("Longitudinal Control"), lambda: tr(LONG_MODE_DESCRIPTION),
                              buttons=[lambda m=m: tr(m) for m in LONG_MODES], selected_index=_current_long_mode(),
                              button_width=230, callback=lambda index, h=mode_holder: _long_mode_callback(h["item"], index),
                              icon="speed_limit.png")
  mode_holder["item"] = mode
  items.append(mode)

  lat_holder = {}
  lateral = multiple_button_item(lambda: tr("Lateral Tune"), lambda: tr(LATERAL_DESCRIPTION + RESTART_NOTE),
                                 buttons=[lambda n=n: tr(n) for _, n in LATERAL_PROFILES],
                                 selected_index=_current_lateral_profile(), button_width=230,
                                 callback=lambda index, h=lat_holder: _lateral_callback(h["item"], index),
                                 icon="chffr_wheel.png")
  lat_holder["item"] = lateral
  items.append(lateral)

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
