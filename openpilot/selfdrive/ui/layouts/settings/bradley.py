"""Bradley's Menu: CX-30 settings over 27jwong's branch. Logic lives in opendbc/car/mazda/bradley.py.

StarPilot's settings rail is a fixed, pixel-positioned list that is already full on a comma 3, so the menu is a
section at the top of the Toggles page. The single hook is in starpilot/ui/runtime_app.py (search "Bradley's menu").
The pedal-owner bar at the bottom of the onroad status edge is drawn from starpilot/ui/onroad.py (same tag).
Descriptions support only <b>, <ul>/<li>, <br> and headings (no tables), so comparisons are ON/OFF lists.
"""
import time

from dataclasses import replace

from opendbc.car.mazda import bradley
from openpilot.starpilot.bradley import applied
from openpilot.starpilot.lateral import bradley_learned
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.ui.raylib import rl
from openpilot.system.ui.lib.application import gui_app, FontWeight, MousePos
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
from openpilot.system.ui.widgets.list_view import (ITEM_TEXT_VALUE_COLOR, DualButtonAction, ListItem, TextAction,
                                                   button_item, multiple_button_item, toggle_item)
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
  (bradley.CLOSE_FOLLOW,
   "Low-Speed Close Follow",
   "How openpilot follows in slow traffic, in every personality and in experimental mode. <b>OFF</b> = StarPilot's " +
   "following, unchanged." +
   "<ul><li><b>Gap in slow traffic:</b> about a car length at a crawl instead of two-plus. Matching the car ahead: " +
   "~7 m at 5 mph, 8 m at 8 mph (was 11), 16 m at 20 mph, normal from about 28 mph.</li>" +
   "<li><b>Safety margin:</b> the full gap comes back at once whenever the car ahead brakes or you are closing on it; " +
   "the short gap returns gradually.</li>" +
   "<li><b>Stops:</b> land at the planned gap (~6 m from the camera, about a car length) instead of rolling 2 m or " +
   "more closer behind a braking car.</li>" +
   "<li><b>Experimental mode:</b> behind a moving car under 28 mph, the model's slower pace no longer holds a big gap " +
   "open. The model still handles stops, lights and any braking it asks for.</li></ul>" +
   "Applies whenever openpilot controls speed (Blended or openpilot mode). No effect in MRCC or MRCC S&G mode."),
  (bradley.BLENDED_FROGPILOT_STOP,
   "Blended Stop & Go: mazda-frogpilot",
   "How Blended mode handles a stop and the pull-away. <b>ON</b> = as mazda-frogpilot's Blended does it:" +
   "<ul><li><b>At the stop:</b> MRCC's own brake request (openpilot's if it is braking harder, e.g. a red light)</li>" +
   "<li><b>Brake hold:</b> the first 6 s, then the car's own hold</li>" +
   "<li><b>Going:</b> Resume held for as long as openpilot says go, and MRCC's own pull-away whenever MRCC " +
   "wants to go</li></ul>" +
   "<b>OFF</b> = openpilot's command at the stop, the brake hold for the whole stop and repeated Resume presses " +
   "(what openpilot mode always uses)."),
  (bradley.STALK_EXPERIMENTAL,
   "4 Bars = Experimental",
   "27jwong's stalk shortcut. <b>ON:</b> setting the distance to 4 bars turns on experimental mode and, in Blended " +
   "mode, hands gas and brake straight to openpilot. <b>OFF:</b> 4 bars is just the longest following distance."),
  (bradley.STOCK_CRUISE_GESTURE,
   "Stock MRCC Gesture",
   "Plain Mazda radar cruise for one stretch of driving, with no openpilot gas, brake or steering." +
   "<ul><li><b>Start:</b> press the MRCC button to turn cruise on, then tap <b>Cancel twice</b> within 4 seconds, " +
   "before setting a speed. <b>STOCK MRCC</b> shows at the bottom of the screen.</li>" +
   "<li><b>While on:</b> the comma passes the radar's own cruise message to the car unchanged: MRCC's gas, brake, " +
   "following distance, stops and its own 3-second auto-resume. openpilot doesn't engage and doesn't steer " +
   "(always-on lateral included): you steer.</li>" +
   "<li><b>End:</b> press the MRCC button to turn cruise off. The next time cruise comes on is openpilot's again.</li>" +
   "</ul>Only in Blended or openpilot mode (MRCC and MRCC S&G modes are stock already), and <b>only with Always On " +
   "Lateral off</b>: with it on, the panda drops the cruise message whenever openpilot is out, so the gesture does nothing."),
)

DISPLAY_TOGGLE = (
  bradley.BRADLEY_DISPLAY,
  "Bradley's Display",
  "Onroad additions on top of StarPilot's screen. <b>OFF</b> = StarPilot's display, unchanged." +
  "<ul><li><b>Pedal-owner bar:</b> the bottom of the status border shows who has gas and brake: " +
  "<b>white</b> = openpilot, <b>blue</b> = stock MRCC, in between while Blended mode crossfades. " +
  "In MRCC S&G it turns white only while the comma holds the car at a stop. Hidden while cruise is off.</li></ul>")

# read live by the UI: no restart
LIVE_DISPLAY_TOGGLES = (
  (bradley.FOLLOW_FROM_CAR,
   "Follow Distance from the Car",
   "openpilot's driving personality follows the distance bars you set with the steering-wheel button, " +
   "the same setting the car shows on the dash." +
   "<ul><li><b>1 bar:</b> Aggressive</li><li><b>2 bars:</b> Standard</li><li><b>3 bars:</b> Relaxed</li>" +
   "<li><b>4 bars:</b> Relaxed (plus experimental mode when 4 Bars = Experimental is on)</li></ul>" +
   "A personality picked in Settings holds until you next change the bars. Takes effect immediately."),
  (bradley.STEER_COLUMN,
   "Onroad Steering Column",
   "A column beside the developer sidebar, while driving:" +
   "<ul><li><b>Learned values:</b> steer delay, friction and lat-accel factor next to the tune's baseline " +
   "(green within 10%, yellow 10-25%, red over 25%)</li>" +
   "<li><b>Corrections this drive:</b> how often the car had to fix its own steering: <b>late</b> (behind a curve), " +
   "<b>overshoot</b> (past it, then back), <b>sharp</b> (a sudden catch-up), and <b>overrides</b> (you took over). " +
   "Lower is better.</li>" +
   "<li><b>Clean curves:</b> share of curves taken with none of those</li>" +
   "<li><b>Torque limit:</b> how often the Mazda's torque rate limit held the steering back</li></ul>" +
   "Each drive's counts are also saved with the drive for Bradley Connect."),
  (bradley.CAR_BARS,
   "Car Distance Bars",
   "Beside openpilot's following-distance bars (bottom left), a second set showing the car's own distance " +
   "setting: 1 to 4 bars, as on the dash, with a small MRCC label. Hidden while MRCC is off."),
  (bradley.INFO_LINE,
   "Onroad Info Line",
   "One small line at the top of the driving screen: lateral tune · gas/brake mode and tune · following " +
   "(personality, and close follow when it's on). <b>STOCK MRCC</b> and <b>4 BARS = EXP</b> appear when active."),
  (bradley.LOOKAHEAD_BAR,
   "Lookahead Bar",
   "A white bar across the driving path at the point the steering controller acts on: the model's action time " +
   "(learned steer delay plus StarPilot's small fixed lead), drawn at that time ahead along the path. " +
   "It moves out with speed and with a longer delay."),
)

OP10_LEARNING_DESCRIPTION = (
  "Off by default. With the openpilot 1.0 Profile on, its steering controller uses what the car has learned:" +
  "<ul><li><b>Friction:</b> torqued's learned value instead of the tune's (upstream openpilot 1.0 locks it on a " +
  "Mazda; it learns it only for Toyota, Hyundai, Rivian, Honda and VW). Learning stays within ±50% of the tune's " +
  "value and takes effect once torqued has enough data.</li>" +
  "<li><b>Lat-accel factor:</b> stays the tune's either way. The CX-30's torque curve is not a straight line, so " +
  "torqued does not learn it on a Mazda; here it only scales friction.</li>" +
  "<li><b>Steer delay, steer ratio, alignment:</b> learned either way, as upstream does (the delay learns above " +
  "50 mph and is used once it is confident).</li></ul>" +
  "The drive's steering summary records whether learned friction steered it, so drives with it on and off can be " +
  "compared in Bradley Connect. No effect with the profile off.")

OP10_ROW_NAMES = {bradley.LATERAL_PROFILE: "Lateral Tune", bradley.DRIVER_MONITORING: "Driver Monitoring",
                  bradley.OP10_LEARNING: "openpilot 1.0 Learning Mode",
                  **{key: title for key, title, _ in TOGGLES + (DISPLAY_TOGGLE,) + LIVE_DISPLAY_TOGGLES}}

STATUS_DESCRIPTION = (
  "Whether openpilot is running with the settings shown. Bradley's settings are read when openpilot starts, " +
  "not live." +
  "<ul><li><b>Green:</b> everything is in effect, or, with the car off, your changes load by themselves when the car " +
  "starts</li>" +
  "<li><b>Yellow, restart needed:</b> the car is on and openpilot is still running older settings. RESTART restarts " +
  "openpilot (a few seconds, disengages); REBOOT restarts the whole device.</li>" +
  "<li><b>Red, reboot needed:</b> Ghost Mode changed. It is set when the device boots.</li></ul>" +
  "The onroad steering column and lookahead bar change right away.")

# openpilot 1.0 has its own switch; the Lateral Tune selector shows none of its buttons while that is on
LATERAL_PROFILES = tuple((key, bradley.PROFILE_LABELS[key]) for key in bradley.LATERAL_PROFILES)
PROFILE_NAMES = {key: bradley.PROFILE_LABELS[key] for key in bradley.LATERAL_PROFILES}
OP10_CALM_TUNE_DESCRIPTION = (
  "Calms OP 1.0 steering torque ripple on the CX-30 without changing friction (0.33), gains, or safety limits: "
  "friction threshold 0.25 (from 0.2), JERK_GAIN 0.2 (from 0.3), and jerk LPF cutoff 0.6 Hz (from 1.2 Hz). "
  "The <b>Scarab</b> lateral tune already includes this; the switch adds it to the other tunes. "
  "Off by default for identical upstream OP 1.0 behavior."
)
OP10_CURVE_SLOWDOWN_DESCRIPTION = (
  "Lowers OP 1.0's CurveSpeed threshold from 2.8 to 1.6 m/s^2 so the planner slows slightly for harder curves "
  "above 30 mph. Off by default; shared CurveSpeed constant is unchanged."
)
OPENPILOT_10_DESCRIPTION = (
  "Scarab drives, running openpilot 1.0's own code with no StarPilot rules added: its controls, planner, " +
  "lead-car detection and lane changes. openpilot has gas and brake at all times; MRCC never takes over." +
  "<ul><li><b>Gas and brake:</b> the most cautious of Scarab, the lead car ahead and your set speed. Experimental " +
  "mode makes no difference.</li>" +
  "<li><b>Lane changes:</b> blinker, then nudge the wheel. No automatic lane changes.</li>" +
  "<li><b>Lateral Tune and Driver Monitoring:</b> switching this on moves the tune to <b>Scarab</b> (the CX-30 values " +
  "openpilot 1.0 lacks, measured with this model: steer delay fixed at 0.36 s, friction 0.33, lat-accel factor 1.45 and " +
  "calmer steering constants) and monitoring to <b>OP 1.0</b>. " +
  "You can then pick others and this stays on. A tune brings its values; the steering code stays openpilot 1.0's. " +
  "Switching this off puts back what you had, unless you changed it.</li>" +
  "<li><b>Always On Lateral</b> works as in StarPilot, with driver monitoring counting it as engaged.</li>" +
  "<li><b>Not active while on:</b> StarPilot's and Bradley's extras for speed limits, curves, forced stops, close " +
  "follow, steering assists, the model picker and Jetlink.</li></ul>" +
  "Turning it off brings back StarPilot and all your choices. Takes effect on the next drive. " +
  "After installing or updating, Scarab is compiled for your comma once, in the background with the car off; " +
  "until then the bundled Cheddar model drives."
)
_openpilot10_switch: ListItem | None = None
LATERAL_DESCRIPTION = (
  "Steering tune. <b>27jwong</b> = fitted to his CX-30 · <b>MoreTore</b> = StarPilot-dev · " +
  "<b>FrogPilot</b> = mazda-frogpilot's values (your previous branch) · <b>Adv. FP</b> = Advanced FrogPilot: " +
  "mazda-frogpilot's values <i>and</i> its steering code · <b>Claude</b> = Adv. FP starting from your car's learned steer ratio · " +
  "<b>OP 1.0</b> = FrogPilot's values with a steer delay measured on the profile, and their own learned values; " +
  "upstream's own controller constants · <b>Scarab</b> = OP 1.0's values with everything measured with the Scarab model: a " +
  "fixed 0.36 s steer delay and calmer steering constants (friction threshold 0.25, jerk gain 0.2, jerk filter 0.6 Hz); " +
  "picked by the openpilot 1.0 Profile switch, the only place it has been measured. " +
  "With that profile on, every tune brings its values to openpilot 1.0's steering code (Adv. FP and Claude without " +
  "their FrogPilot code)." +
  "<ul><li><b>Steer delay:</b> 27jwong 0.25 s · MoreTore 0.5 s · FrogPilot, Adv. FP and Claude 0.335 s · OP 1.0 0.37 s " +
  "(openpilot adds 0.2 s to each, then learns) · Scarab 0.36 s in total, not learned</li>" +
  "<li><b>Torque curve a, b, c, offset:</b> 27jwong 6.694, 0.712, 0.215, +0.023 · the others " +
  "4.687, 0.800, 0.182, none</li>" +
  "<li><b>Lat-accel factor:</b> 1.45 in all</li>" +
  "<li><b>Friction:</b> MoreTore 0.238 · the others 0.33</li>" +
  "<li><b>Center of mass from front:</b> MoreTore 38% · the others 41% of wheelbase</li>" +
  "<li><b>Starting steer ratio:</b> Claude 18.5 (what your car learned) · the others 15.5</li>" +
  "<li><b>Steer while stopped:</b> 27jwong yes · MoreTore yes · the others no</li></ul>" +
  "Steering limits are the same in all of them. 27jwong, MoreTore, FrogPilot, OP 1.0 and Scarab use StarPilot's steering controller. " +
  "<b>Adv. FP</b> and <b>Claude</b> run mazda-frogpilot's: its torque controller (kp 1.0, ki 0.3), its model curvature timing and " +
  "0.1 s smoothing, one learned delay for all speeds (no speed bins), and the model's curve with no StarPilot " +
  "lane-change smoothing, turn assist or lane centering. It steers toward where the car should be one delay ahead, " +
  "so it starts turning into a curve sooner." +
  "<br><br>Each tune keeps its own learned delay, torque and steer ratio: switching back restores them. " +
  "StarPilot's gas and brake modes are unchanged.")

LEARNED_DESCRIPTION = (
  "What the selected tune has learned while you drive, next to the values it starts from. Tap VIEW for bars " +
  "(baseline in the middle, ±50% at the ends) and the delay learned at each speed; tap again for the other tunes." +
  "<ul><li><b>Steer delay:</b> how long the car takes to answer a steering request (lagd)</li>" +
  "<li><b>Friction, lat-accel factor:</b> the torque model (torqued)</li>" +
  "<li><b>Steer ratio:</b> steering wheel to road wheel (paramsd)</li></ul>" +
  "Each tune keeps its own copy. Switching tunes files the current values under the tune you drove and loads the " +
  "other tune's copy when the car next starts, so coming back to a tune picks up where it left off.")
RESET_DESCRIPTION = (
  "Forget what the <b>selected</b> tune has learned about steer delay and torque, so it starts again from its " +
  "baseline. Steer ratio and alignment are kept (they describe the car). Other tunes keep theirs. " +
  "If the car is on, openpilot restarts to apply it.")

LONG_MODES = ("Blended", "openpilot", "MRCC", "MRCC S&G")
LONG_MODE_DESCRIPTION = (
  "Who controls gas and brake. openpilot always steers." +
  "<ul><li><b>Blended:</b> MRCC while cruising; crossfades to openpilot below 6.5 mph, at 4 distance bars (with 4 Bars = Experimental on), " +
  "in experimental mode, and when a lead car is closer than 0.9 s or under 12 s to impact.</li>" +
  "<li><b>openpilot:</b> openpilot controls speed at all times (camera-based; MRCC's request is ignored).</li>" +
  "<li><b>MRCC:</b> stock Mazda radar cruise controls speed at all times; openpilot passes its commands through " +
  "unchanged, including stops: after ~3 s stopped, press Resume or tap the gas. Experimental mode and the " +
  "longitudinal tune do nothing.</li>" +
  "<li><b>MRCC S&G:</b> MRCC controls gas and brake, but the comma handles stop-and-go: it holds the car at a " +
  "stop (up to 6 s) and releases it when openpilot's planner (camera) says the lead has moved, you press the gas, " +
  "or MRCC asks to resume. Like MoreTore's mazda-frogpilot with openpilot long off. Whether MRCC then pulls away " +
  "on its own after a long stop is untested on GEN2.</li></ul>" +
  "In every mode the stock ACC command is relayed through the comma, so a comma fault still interrupts MRCC.")


DM_POLICIES = tuple((key, bradley.DM_LABELS[key]) for key in bradley.DM_POLICIES)
DM_DESCRIPTION = (
  "How strictly openpilot checks that you are watching the road. Takes effect at the next drive (or restart)." +
  "<ul><li><b>StarPilot:</b> this branch's policy. Alerts after 5, 8 and 13 s looking away (5, 15 and 25 s without " +
  "touching the wheel when the camera can't see you). Two red alerts lock openpilot out for 1, then 5, 15 and 30 " +
  "minutes, and the count carries over to later drives.</li>" +
  "<li><b>FrogPilot:</b> mazda-frogpilot's policy. Alerts after 3, 5 and 11 s looking away (15, 24 and 30 s on the " +
  "wheel), no alerts while stopped. Three red alerts or 30 s of red lock you out until the car is turned off; " +
  "nothing carries over.</li>" +
  "<li><b>Relaxed:</b> alerts after 8, 13 and 20 s looking away (30, 45 and 60 s on the wheel); lockout as FrogPilot.</li>" +
  "<li><b>OP 1.0:</b> openpilot 1.0's own monitoring, including sleep detection; 15 sleep warnings in a drive lock " +
  "openpilot out until the comma restarts. The openpilot 1.0 Profile switch selects it.</li></ul>" +
  "All keep the camera, the red \"disengage\" alert, and the slowdown when a red alert goes unanswered.")


_op10_cache = {"t": -10.0, "notes": {}}


def _op10_notes() -> dict:
  """With the openpilot 1.0 profile on: {setting: (differs from openpilot 1.0, what it does there)}."""
  now = time.monotonic()
  if now - _op10_cache["t"] >= 0.5:
    try:
      _op10_cache["notes"] = bradley.openpilot10_notes(bradley.load())
    except Exception:
      _op10_cache["notes"] = {}
    _op10_cache["t"] = now
  return _op10_cache["notes"]


def _op10_title(key: str, title: str) -> str:
  """The row's title, with an asterisk while it makes openpilot 1.0 drive differently from upstream."""
  differs = _op10_notes().get(key, (False, ""))[0]
  return tr(title) + (" *" if differs else "")


def _op10_description(key: str, description: str) -> str:
  note = _op10_notes().get(key)
  if note is None:
    return description
  differs, text = note
  head = "* Differs from openpilot 1.0:" if differs else "With openpilot 1.0:"
  return f"<b>{head}</b> {text}<br><br>" + description


def _op10_summary() -> str:
  differs = [OP10_ROW_NAMES.get(k, k) for k, (d, _) in _op10_notes().items() if d]
  if not differs:
    return ""
  return ("<br><br><b>* Now differs from openpilot 1.0:</b> " + ", ".join(differs) +
          ". Each is marked with an asterisk; its description says why.")


def _dm_callback(item, index: int) -> None:
  try:
    bradley.save(bradley.DRIVER_MONITORING, DM_POLICIES[index][0])
  except (OSError, ValueError):
    cloudlog.exception("bradley menu: failed to save driver monitoring policy")
  item.action_item.set_selected_button(_current_dm_policy())
  _op10_cache["t"] = -10.0
  _request_restart()


def _current_dm_policy() -> int:
  current = bradley.load()[bradley.DRIVER_MONITORING]
  return next((i for i, (key, _) in enumerate(DM_POLICIES) if key == current), 0)


def _request_restart() -> None:
  Params().put_bool("OnroadCycleRequested", True, block=True)
  _status_cache["t"] = -10.0


# ---- settings status: green / yellow / red, with RESTART and REBOOT ---------------------------------------------------
_status_cache = {"t": -10.0, "onroad": None, "status": None}


def current_status() -> applied.Status:
  from openpilot.selfdrive.ui.ui_state import ui_state
  onroad = bool(ui_state.started)
  now = time.monotonic()
  if now - _status_cache["t"] > 1.0 or _status_cache["onroad"] != onroad:  # snapshots run every frame
    try:
      _status_cache["status"] = applied.status(onroad)
    except Exception:
      cloudlog.exception("bradley menu: settings status failed")
      _status_cache["status"] = applied.Status(applied.CURRENT, "Status unavailable")
    _status_cache["t"], _status_cache["onroad"] = now, onroad
  return _status_cache["status"]


def _confirm(text: str, button: str, action) -> None:
  def done(result) -> None:
    from openpilot.system.ui.widgets import DialogResult
    if result == DialogResult.CONFIRM:
      action()
  gui_app.push_widget(ConfirmDialog(tr(text), tr(button), callback=done))


def _confirm_restart() -> None:
  _confirm("Restart openpilot now?\n\nIt disengages and comes back in a few seconds with the new settings.",
           "RESTART", _request_restart)


def _reboot() -> None:
  Params().put_bool("DoReboot", True, block=True)


def _confirm_reboot() -> None:
  from openpilot.selfdrive.ui.ui_state import ui_state
  if ui_state.started:
    _confirm("Reboot the device now?\n\nThe car is on: openpilot is off for about a minute while it reboots.",
             "REBOOT", _reboot)
  else:
    _confirm("Reboot the device now?", "REBOOT", _reboot)


def _status_row(row):
  """Large settings adapter: the status detail as the row's second line, tinted by level."""
  s = current_status()
  return replace(row, value=s.detail, accent=s.color)


def status_item() -> ListItem:
  action = DualButtonAction(lambda: tr("RESTART"), lambda: tr("REBOOT"), left_callback=_confirm_restart,
                            right_callback=_confirm_reboot)
  action.left_button.set_visible(lambda: current_status().level == applied.RESTART)
  item = ListItem(title=lambda: tr("Settings: ") + tr(current_status().title), description=lambda: tr(STATUS_DESCRIPTION),
                  action_item=action)
  item.bradley_row = _status_row
  return item


# ---- Scarab compile: status, progress and START NOW (starpilot/models/scarab_build.py) -----------------------------
SCARAB_DESCRIPTION = (
  "Scarab, openpilot 1.0's driving model, has to be compiled for your comma's GPU once after each install or update. " +
  "That happens in the background with the car off, about 3 minutes after the comma starts; START NOW skips the wait. " +
  "It stops if the car starts and carries on the next time the car is off. Until it is ready, Cheddar drives." +
  "<ul><li><b>Yellow:</b> waiting or compiling, with its progress</li>" +
  "<li><b>Green:</b> ready; it becomes the driving model unless you picked another one</li>" +
  "<li><b>Red:</b> it failed. It tries at most twice by itself, so a bad compile can never keep restarting the " +
  "comma; RETRY tries once more.</li></ul>")
SCARAB_COLORS = {"green": applied.COLORS[applied.CURRENT], "yellow": applied.COLORS[applied.RESTART],
                 "red": applied.COLORS[applied.REBOOT]}
_scarab_cache = {"t": -10.0, "onroad": None, "status": None}


def scarab_status():
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.starpilot.models import scarab_build
  onroad = bool(ui_state.started)
  now = time.monotonic()
  if now - _scarab_cache["t"] > 1.0 or _scarab_cache["onroad"] != onroad:  # rows are read every frame
    try:
      from openpilot.starpilot.models.manager import compiled_scarab
      _scarab_cache["status"] = scarab_build.ui_status(onroad=onroad, compiled=compiled_scarab() is not None)
    except Exception:
      cloudlog.exception("bradley menu: Scarab status failed")
      _scarab_cache["status"] = scarab_build.UiStatus("red", "Status unavailable", "", False, "START NOW")
    _scarab_cache["t"], _scarab_cache["onroad"] = now, onroad
  return _scarab_cache["status"]


def _start_scarab() -> None:
  if not scarab_status().can_start:
    return
  from openpilot.starpilot.models import scarab_build
  try:
    scarab_build.request_start()
  except OSError:
    cloudlog.exception("bradley menu: Scarab START NOW failed")
  _scarab_cache["t"] = -10.0


def _scarab_row(row):
  """Large settings adapter: progress as the row's second line, tinted by state."""
  s = scarab_status()
  return replace(row, value=s.detail, accent=SCARAB_COLORS[s.level])


def scarab_item() -> ListItem:
  item = button_item(lambda: tr("Scarab Model: ") + tr(scarab_status().title), lambda: tr(scarab_status().button),
                     lambda: tr(SCARAB_DESCRIPTION), callback=_start_scarab, enabled=lambda: scarab_status().can_start)
  item.action_item.set_value(lambda: scarab_status().detail)
  item.bradley_row = _scarab_row
  return item


def _toggle_callback(item, key: str, state: bool, restart: bool = True) -> bool:
  try:
    bradley.save(key, state)
  except OSError:
    cloudlog.exception("bradley menu: failed to save %s", key)
    item.action_item.set_state(bradley.load()[key])  # show what is actually stored
    return False
  item.action_item.set_state(state)
  if restart:
    _request_restart()
  _status_cache["t"] = -10.0
  _op10_cache["t"] = -10.0
  return True


def _sync_openpilot10_switch() -> None:
  """Picking an MRCC or Blended gas/brake mode switches the openpilot 1.0 profile off."""
  if _openpilot10_switch is not None:
    _openpilot10_switch.action_item.set_state(bradley.load()[bradley.OPENPILOT_10])


def _current_long_mode() -> int:
  settings = bradley.load()
  if settings[bradley.MRCC_ONLY]:
    return 2
  if settings[bradley.MRCC_SNG]:
    return 3
  return 0 if Params().get_bool("BlendedACC") and not settings[bradley.OPENPILOT_10] else 1


def _long_mode_callback(item, index: int) -> None:
  try:
    bradley.save(bradley.MRCC_ONLY, index == 2)
    bradley.save(bradley.MRCC_SNG, index == 3)
    if index in (0, 1):
      Params().put_bool("BlendedACC", index == 0, block=True)
    if index == 0:
      bradley.save(bradley.OPENPILOT_10, False)  # Blended hands the pedals to MRCC
  except OSError:
    cloudlog.exception("bradley menu: failed to save long mode")
  item.action_item.set_selected_button(_current_long_mode())
  _sync_openpilot10_switch()
  _op10_cache["t"] = -10.0
  _request_restart()


def _lateral_callback(item, index: int) -> None:
  try:
    bradley.save(bradley.LATERAL_PROFILE, LATERAL_PROFILES[index][0])
  except (OSError, ValueError):
    cloudlog.exception("bradley menu: failed to save lateral profile")
  item.action_item.set_selected_button(_current_lateral_profile())
  _sync_openpilot10_switch()
  _op10_cache["t"] = -10.0
  _request_restart()


def _current_lateral_profile() -> int:
  current = bradley.load()[bradley.LATERAL_PROFILE]
  return next((i for i, (key, _) in enumerate(LATERAL_PROFILES) if key == current), -1)


# ---- comparison table, opened by tapping the menu header -----------------------------------------------------------
# Each page: title, column headers, column width fractions, rows, footer. A one-cell row is a section header.
GUIDE_PAGES = (
  ("Tunes: what each choice sets",
   ("Setting", "27jwong", "MoreTore", "FrogPilot", "Adv. FP", "Claude", "OP 1.0", "Scarab"),
   (0.20, 0.13, 0.11, 0.11, 0.11, 0.11, 0.11, 0.12),
   (("Steering (Lateral Tune selector)",),
    ("Steer delay (+0.2 s added)", "0.25 s", "0.5 s", "0.335 s", "0.335 s", "0.335 s", "0.37 s", "0.36 s total"),
    ("Torque curve a, b, c", "6.694, 0.712, 0.215", "4.687, 0.800, 0.182", "4.687, 0.800, 0.182", "4.687, 0.800, 0.182",
     "4.687, 0.800, 0.182", "4.687, 0.800, 0.182", "4.687, 0.800, 0.182"),
    ("Torque offset", "+0.023", "none", "none", "none", "none", "none", "none"),
    ("Lat-accel factor", "1.45", "1.45", "1.45", "1.45", "1.45", "1.45", "1.45"),
    ("Friction", "0.33", "0.238", "0.33", "0.33", "0.33", "0.33", "0.33"),
    ("Friction threshold", "0.2", "0.2", "0.2", "0.3", "0.3", "0.2", "0.25"),
    ("Center of mass from front", "41%", "38%", "41%", "41%", "41%", "41%", "41%"),
    ("Starting steer ratio", "15.5", "15.5", "15.5", "15.5", "18.5", "15.5", "15.5"),
    ("Steer while stopped", "yes", "yes", "no", "no", "no", "no", "no"),
    ("Steering controller", "StarPilot", "StarPilot", "StarPilot", "FrogPilot", "FrogPilot", "openpilot 1.0", "openpilot 1.0"),
    ("Learned delay", "by speed", "by speed", "by speed", "one value", "one value", "one value", "fixed"),
    ("Gas & brake (Longitudinal Tune: ON = 27jwong, OFF = MoreTore & FrogPilot)",),
    ("Proportional gain kp", "0.2 - 0.5 by speed", "0", "0", "0", "0", "0", "0"),
    ("Integral gain ki", "1.0", "0.1", "0.1", "0.1", "0.1", "0.1", "0.1"),
    ("Speed-error filter", "0.10 s", "none", "none", "none", "none", "none", "none"),
    ("Brake overshoot cap", "0.1 m/s² past plan", "none", "none", "none", "none", "none", "none"),
    ("Go-delay at a stop", "0.2 s", "none", "none", "none", "none", "none", "none"),
    ("Actuator delay / stop accel", "0.35 s / -0.5", "0.35 s / -0.5", "0.35 s / -0.5", "0.35 s / -0.5", "0.35 s / -0.5",
     "0.35 s / -0.5", "0.35 s / -0.5"),
    ("Tires (Tire Speed Correction)",),
    ("Wheel speed scale", "x1.049 (his tires)", "x1.000", "x1.000", "x1.000", "x1.000", "x1.000", "x1.000")),
   "Tap for longitudinal control modes (1/2)"),
  ("Longitudinal Control: who drives the pedals",
   ("Mode", "While moving", "Stops & pulling away", "Experimental mode"), (0.16, 0.36, 0.28, 0.20),
   (("Blended", "MRCC cruising; crossfades to comma below 6.5 mph, at 1 bar, in experimental, or with a close " +
                "(under 0.9 s) or closing (under 12 s) lead", "comma", "hands control to comma"),
    ("openpilot", "comma (camera) always", "comma", "yes"),
    ("MRCC", "MRCC (radar) always", "MRCC: after ~3 s press Resume or tap gas", "no effect"),
    ("MRCC S&G", "MRCC (radar) always", "comma holds up to 6 s, releases when the lead moves", "only stops and launches"),
    ("FrogPilot replica: Lateral Adv. FP + MRCC S&G + Longitudinal Tune OFF + Tire OFF",),
    ("Every mode", "MRCC's command is relayed by the comma, so a comma fault still interrupts MRCC", "", "")),
   "Tap to close (2/2)"),
)

GUIDE_BG = rl.Color(0, 0, 0, 245)
GUIDE_GRID = rl.Color(70, 70, 70, 255)
GUIDE_HEADER_BG = rl.Color(45, 45, 45, 255)
GUIDE_SECTION_BG = rl.Color(30, 40, 60, 255)
GUIDE_DIM = rl.Color(150, 150, 150, 255)


def _wrap(font, text: str, size: int, width: float) -> list[str]:
  lines, line = [], ""
  for word in text.split():
    candidate = f"{line} {word}" if line else word
    if line and measure_text_cached(font, candidate, size).x > width:
      lines.append(line)
      line = word
    else:
      line = candidate
  return lines + [line] if line else (lines or [""])


class BradleyGuide(Widget):
  """Full-screen comparison tables. Tap to page through; tapping the last page closes it."""
  TITLE_SIZE = 52
  TEXT_SIZES = (34, 32, 30, 28, 26, 24, 22)  # largest that fits the screen is used

  def __init__(self):
    super().__init__()
    self._page = 0
    self._regular = gui_app.font(FontWeight.NORMAL)
    self._bold = gui_app.font(FontWeight.BOLD)
    self._layout_cache: dict = {}

  def show_event(self):
    super().show_event()
    self._page = 0

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    self._page += 1
    if self._page >= len(GUIDE_PAGES):
      gui_app.pop_widget()

  def _text(self, text: str, x: float, y: float, size: int, bold: bool = False, color=rl.WHITE) -> None:
    rl.draw_text_ex(self._bold if bold else self._regular, text, rl.Vector2(x, y), size, 0, color)

  def _table_layout(self, page: int, width: float, height: float):
    """Wrap every cell at the largest text size whose table fits between the title and the footer."""
    key = (page, width, height)
    if key not in self._layout_cache:
      _, headers, fractions, rows, _ = GUIDE_PAGES[page]
      widths = [width * f for f in fractions]
      table = [("header", headers)] + [("section" if len(r) == 1 else "row", r) for r in rows]
      for size in self.TEXT_SIZES:
        pad, line_h = max(6, size // 3), size + 6
        laid_out = []
        for kind, cells in table:
          if kind == "section":
            laid_out.append((kind, [[tr(cells[0])]], [True], line_h + 2 * pad))
            continue
          bold = [kind == "header" or i == 0 for i in range(len(cells))]
          wrapped = [_wrap(self._bold if bold[i] else self._regular, tr(c), size, w - 2 * pad)
                     for i, (c, w) in enumerate(zip(cells, widths, strict=True))]
          laid_out.append((kind, wrapped, bold, max(len(lines) for lines in wrapped) * line_h + 2 * pad))
        if sum(row[3] for row in laid_out) <= height or size == self.TEXT_SIZES[-1]:
          break
      self._layout_cache[key] = (size, pad, line_h, widths, laid_out)
    return self._layout_cache[key]

  def _render(self, rect: rl.Rectangle) -> None:
    page = min(self._page, len(GUIDE_PAGES) - 1)
    title, _, _, _, footer = GUIDE_PAGES[page]
    rl.draw_rectangle_rec(rect, GUIDE_BG)
    margin, top = 50, 24
    self._text(tr(title), rect.x + margin, rect.y + top, self.TITLE_SIZE, bold=True)
    table_top = rect.y + top + self.TITLE_SIZE + 20
    footer_size = measure_text_cached(self._regular, tr(footer), 30)
    footer_y = rect.y + rect.height - 20 - footer_size.y
    table_w = rect.width - 2 * margin
    size, pad, line_h, widths, laid_out = self._table_layout(page, table_w, footer_y - 10 - table_top)
    xs = [rect.x + margin + sum(widths[:i]) for i in range(len(widths))]

    y = table_top
    for kind, wrapped, bold, h in laid_out:
      if kind != "row":
        rl.draw_rectangle_rec(rl.Rectangle(xs[0], y, table_w, h), GUIDE_SECTION_BG if kind == "section" else GUIDE_HEADER_BG)
      for i, lines in enumerate(wrapped):
        for j, line in enumerate(lines):
          self._text(line, xs[i] + pad, y + pad + j * line_h, size, bold=bold[i])
        if i > 0:
          rl.draw_line_ex(rl.Vector2(xs[i], y), rl.Vector2(xs[i], y + h), 2, GUIDE_GRID)
      rl.draw_line_ex(rl.Vector2(xs[0], y + h), rl.Vector2(xs[0] + table_w, y + h), 2, GUIDE_GRID)
      y += h

    self._text(tr(footer), rect.x + rect.width - margin - footer_size.x, footer_y, 30, color=GUIDE_DIM)


# ---- learned values vs the profile's baseline, opened from the "Learned Tune" row ---------------------------------
LEARNED_GOOD = rl.Color(70, 190, 110, 255)  # within 10% of baseline
LEARNED_WARN = rl.Color(235, 190, 60, 255)  # 10-25%
LEARNED_FAR = rl.Color(235, 90, 70, 255)  # more than 25%
LEARNED_NONE = rl.Color(110, 110, 110, 255)
LEARNED_TRACK = rl.Color(55, 55, 55, 255)
LEARNED_SPAN = 0.5  # the bars span baseline -50% .. +50%
_summary_cache = {"t": -10.0, "profile": None, "text": ""}


def _summary(profile: str) -> dict:
  return bradley_learned.summarize(bradley_learned.profile_values(Params(), profile), profile)


def learned_row_value() -> str:
  """Short text for the Learned Tune row, refreshed every 5 s (it parses three Params caches)."""
  profile = bradley.load()[bradley.LATERAL_PROFILE]
  now = time.monotonic()
  if profile != _summary_cache["profile"] or now - _summary_cache["t"] > 5.0:
    try:
      text = bradley_learned.short_summary(_summary(profile))
    except Exception:
      cloudlog.exception("bradley menu: learned summary failed")
      text = "unavailable"
    _summary_cache.update(t=now, profile=profile, text=text)
  return _summary_cache["text"]


def deviation_color(fraction: float | None) -> rl.Color:
  if fraction is None:
    return LEARNED_NONE
  return LEARNED_GOOD if abs(fraction) < 0.10 else LEARNED_WARN if abs(fraction) < 0.25 else LEARNED_FAR


def learned_rows(s: dict) -> list:
  """(label, learned text, baseline text, deviation fraction or None, note) for each learned value."""
  def frac(value, base):
    return None if value is None or not base else value / base - 1

  delay_note = ("learned" if s["delay_estimated"] else "not learned yet (needs steady highway above 50 mph)") \
    if s["delay"] is not None else "nothing stored yet"
  torque_note = ("learned" if s["torque_valid"] else "still collecting") if s["friction"] is not None else "nothing stored yet"
  delay = s["delay"] if s["delay_estimated"] else None
  return [
    ("Steer delay", f"{s['delay']:.2f} s" if s["delay"] is not None else "-", f"{s['delay_base']:.2f} s",
     frac(delay, s["delay_base"]),
     delay_note if s.get("delay_fixed") is None else f"for reference: this tune steers with a fixed {s['delay_fixed']:.2f} s"),
    ("Friction", f"{s['friction']:.3f}" if s["friction"] is not None else "-", f"{s['friction_base']:.3f}",
     frac(s["friction"] if s["torque_valid"] else None, s["friction_base"]), torque_note),
    ("Lat-accel factor", f"{s['laf']:.2f}" if s["laf"] is not None else "-", f"{s['laf_base']:.2f}",
     frac(s["laf"] if s["torque_valid"] else None, s["laf_base"]), torque_note),
    ("Steer ratio", f"{s['steer_ratio']:.1f}" if s["steer_ratio"] is not None else "-", f"{s['steer_ratio_base']:.1f}",
     frac(s["steer_ratio"], s["steer_ratio_base"]), "car geometry; also kept for a new profile"),
  ]


class LearnedTuneView(Widget):
  """Full screen: each learned value as a marker on a bar centred on the profile's baseline, plus the delay learned
  in each speed bin. Tap to page through the profiles (selected first); tapping the last one closes it."""

  def __init__(self):
    super().__init__()
    self._regular = gui_app.font(FontWeight.NORMAL)
    self._bold = gui_app.font(FontWeight.BOLD)
    self._pages: list[dict] = []
    self._page = 0

  def show_event(self):
    super().show_event()
    current = bradley.load()[bradley.LATERAL_PROFILE]
    order = [current] + [p for p, _ in LATERAL_PROFILES if p != current]
    self._pages = []
    for profile in order:
      try:
        self._pages.append(_summary(profile))
      except Exception:
        cloudlog.exception("bradley menu: learned summary failed for %s", profile)
    self._page = 0

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    self._page += 1
    if self._page >= len(self._pages):
      gui_app.pop_widget()

  def _text(self, text, x, y, size, bold=False, color=rl.WHITE):
    rl.draw_text_ex(self._bold if bold else self._regular, text, rl.Vector2(x, y), size, 0, color)

  def _bar(self, x, y, w, h, fraction):
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, w, h), 0.5, 8, LEARNED_TRACK)
    cx = x + w / 2
    for f in (-0.25, -0.10, 0.10, 0.25):
      tx = cx + f / LEARNED_SPAN * w / 2
      rl.draw_line_ex(rl.Vector2(tx, y + 4), rl.Vector2(tx, y + h - 4), 2, GUIDE_GRID)
    rl.draw_line_ex(rl.Vector2(cx, y - 8), rl.Vector2(cx, y + h + 8), 4, rl.WHITE)  # baseline
    if fraction is None:
      return
    clipped = max(-LEARNED_SPAN, min(LEARNED_SPAN, fraction))
    mx = cx + clipped / LEARNED_SPAN * w / 2
    color = deviation_color(fraction)
    rl.draw_rectangle_rec(rl.Rectangle(min(cx, mx), y + h * 0.3, abs(mx - cx), h * 0.4), color)
    rl.draw_circle(int(mx), int(y + h / 2), h * 0.55, color)

  def _render(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle_rec(rect, GUIDE_BG)
    if not self._pages:
      self._text(tr("No learned values to show"), rect.x + 50, rect.y + 50, 50, bold=True)
      return
    s = self._pages[min(self._page, len(self._pages) - 1)]
    margin = 50
    name = PROFILE_NAMES.get(s["profile"], s["profile"])
    selected = self._page == 0
    title = f"Learned vs baseline: {name}" + (" (selected)" if selected else "")
    self._text(tr(title), rect.x + margin, rect.y + 24, 52, bold=True)
    status = "Reset requested: clears when the car next starts" if s["reset_pending"] else \
      ("" if s["stored"] or selected else "Not driven with this tune yet: it starts from its baseline")
    if status:
      self._text(tr(status), rect.x + margin, rect.y + 86, 30, color=LEARNED_WARN)

    label_w, value_w = 330, 360
    bar_x = rect.x + margin + label_w + value_w
    bar_w = rect.width - 2 * margin - label_w - value_w
    y = rect.y + 140
    self._text(tr("baseline"), bar_x + bar_w / 2 - 50, y - 6, 26, color=GUIDE_DIM)
    self._text("-50%", bar_x, y - 6, 26, color=GUIDE_DIM)
    self._text("+50%", bar_x + bar_w - 60, y - 6, 26, color=GUIDE_DIM)
    y += 36
    for label, learned, base, fraction, note in learned_rows(s):
      self._text(tr(label), rect.x + margin, y, 38, bold=True)
      self._text(f"{learned}  /  {base}", rect.x + margin + label_w, y, 36)
      self._bar(bar_x, y + 6, bar_w, 28, fraction)
      pct = "" if fraction is None else f"{fraction * 100:+.0f}%"
      self._text(f"{pct}  {tr(note)}".strip(), rect.x + margin + label_w, y + 44, 26, color=GUIDE_DIM)
      y += 100

    # delay by speed bin: one column each, baseline as a line
    bins = s["bins"]
    chart_top, chart_h = y + 20, rect.y + rect.height - 70 - (y + 20)
    self._text(tr("Delay by speed (StarPilot learns one per speed band; Adv. FP uses one for all speeds)"),
               rect.x + margin, chart_top - 10, 28, color=GUIDE_DIM)
    chart_top += 30
    chart_h -= 30
    if bins and chart_h > 60:
      max_delay = max(1.0, s["delay_base"] * 1.5, *(b[1] for b in bins))
      col_w = (rect.width - 2 * margin) / len(bins)
      base_y = chart_top + chart_h - s["delay_base"] / max_delay * (chart_h - 40)
      for i, (speed, delay, estimated) in enumerate(bins):
        h = delay / max_delay * (chart_h - 40)
        x = rect.x + margin + i * col_w
        color = deviation_color(delay / s["delay_base"] - 1) if estimated else LEARNED_NONE
        rl.draw_rectangle_rec(rl.Rectangle(x + col_w * 0.2, chart_top + chart_h - h, col_w * 0.6, h), color)
        self._text(f"{delay:.2f}s", x + col_w * 0.2, chart_top + chart_h - h - 30, 26)
        self._text(f"{speed * 2.237:.0f} mph", x + col_w * 0.25, chart_top + chart_h + 4, 26, color=GUIDE_DIM)
      rl.draw_line_ex(rl.Vector2(rect.x + margin, base_y), rl.Vector2(rect.x + rect.width - margin, base_y), 3, rl.WHITE)
    elif chart_h > 60:
      self._text(tr("No speed-band delays stored for this tune yet"), rect.x + margin, chart_top + 20, 30, color=GUIDE_DIM)

    footer = "grey = not learned yet · green within 10% · yellow 10-25% · red over 25%   ·   " + \
      (f"Tap for next tune ({self._page + 1}/{len(self._pages)})" if self._page < len(self._pages) - 1 else "Tap to close")
    self._text(tr(footer), rect.x + margin, rect.y + rect.height - 50, 28, color=GUIDE_DIM)


def _reset_learned() -> None:
  profile = bradley.load()[bradley.LATERAL_PROFILE]
  name = PROFILE_NAMES.get(profile, profile)

  def confirmed(result) -> None:
    from openpilot.system.ui.widgets import DialogResult
    if result != DialogResult.CONFIRM:
      return
    try:
      if bradley_learned.request_reset(profile) == "next_drive":
        _request_restart()  # onroad: restart now so it applies right away; offroad: applies when the car starts
    except (OSError, ValueError):
      cloudlog.exception("bradley menu: learned reset failed")
    _summary_cache["t"] = -10.0

  gui_app.push_widget(ConfirmDialog(
    tr(f"Reset what {name} has learned?\n\nIts steer delay and torque (friction, lat-accel factor) go back to the " +
       "profile's baseline and relearn while you drive. Steer ratio and alignment are kept. Other tunes are untouched."),
    tr("RESET"), callback=confirmed))


class _GuideHeader(ListItem):
  """Menu header row: tapping it opens the comparison tables instead of toggling a description."""

  def __init__(self):
    super().__init__(title=lambda: tr("Bradley's Menu"),
                     action_item=TextAction(lambda: tr("Tap for comparison table"), color=ITEM_TEXT_VALUE_COLOR))
    self._guide = BradleyGuide()

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    if self.is_visible:
      gui_app.push_widget(self._guide)


def bradley_menu_items() -> list:
  settings = bradley.load()
  items = [_GuideHeader(), status_item()]

  global _openpilot10_switch
  rows = {}

  def openpilot10_callback(state: bool) -> None:
    _toggle_callback(_openpilot10_switch, bradley.OPENPILOT_10, state)
    rows["mode"].action_item.selected_button = _current_long_mode()
    rows["lateral"].action_item.selected_button = _current_lateral_profile()
    rows["dm"].action_item.selected_button = _current_dm_policy()
    _op10_cache["t"] = -10.0

  _openpilot10_switch = toggle_item(lambda: tr("openpilot 1.0 Profile"),
                                    lambda: tr(OPENPILOT_10_DESCRIPTION + RESTART_NOTE) + _op10_summary(),
                                    settings[bradley.OPENPILOT_10],
                                    callback=openpilot10_callback, icon="chffr_wheel.png")
  items.append(_openpilot10_switch)
  learning_holder = {}
  learning = toggle_item(lambda: _op10_title(bradley.OP10_LEARNING, "openpilot 1.0 Learning Mode"),
                         lambda: _op10_description(bradley.OP10_LEARNING, tr(OP10_LEARNING_DESCRIPTION + RESTART_NOTE)),
                         settings[bradley.OP10_LEARNING], icon="chffr_wheel.png",
                         callback=lambda state, h=learning_holder: _toggle_callback(h["item"], bradley.OP10_LEARNING, state))
  learning_holder["item"] = learning
  items.append(learning)
  calm_holder = {}
  calm = toggle_item(lambda: _op10_title(bradley.OP10_CALM_TUNE, "OP 1.0 Calm Steering Tune"),
                     lambda: _op10_description(bradley.OP10_CALM_TUNE, tr(OP10_CALM_TUNE_DESCRIPTION + RESTART_NOTE)),
                     settings[bradley.OP10_CALM_TUNE], icon="chffr_wheel.png",
                     callback=lambda state, h=calm_holder: _toggle_callback(h["item"], bradley.OP10_CALM_TUNE, state))
  calm_holder["item"] = calm
  items.append(calm)
  curve_holder = {}
  curve = toggle_item(lambda: _op10_title(bradley.OP10_CURVE_SLOWDOWN, "OP 1.0 Curve Slowdown"),
                      lambda: _op10_description(bradley.OP10_CURVE_SLOWDOWN, tr(OP10_CURVE_SLOWDOWN_DESCRIPTION + RESTART_NOTE)),
                      settings[bradley.OP10_CURVE_SLOWDOWN], icon="speed_limit.png",
                      callback=lambda state, h=curve_holder: _toggle_callback(h["item"], bradley.OP10_CURVE_SLOWDOWN, state))
  curve_holder["item"] = curve
  items.append(curve)
  items.append(scarab_item())

  mode_holder = {}
  mode = multiple_button_item(lambda: tr("Longitudinal Control"), lambda: tr(LONG_MODE_DESCRIPTION),
                              buttons=[lambda m=m: tr(m) for m in LONG_MODES], selected_index=_current_long_mode(),
                              button_width=230, callback=lambda index, h=mode_holder: _long_mode_callback(h["item"], index),
                              icon="speed_limit.png")
  mode_holder["item"] = rows["mode"] = mode
  mode.show_all_choices = True  # the large settings editor otherwise shows only 3 of the choices
  items.append(mode)

  lat_holder = {}
  lateral = multiple_button_item(lambda: _op10_title(bradley.LATERAL_PROFILE, "Lateral Tune"),
                                 lambda: _op10_description(bradley.LATERAL_PROFILE, tr(LATERAL_DESCRIPTION + RESTART_NOTE)),
                                 buttons=[lambda n=n: tr(n) for _, n in LATERAL_PROFILES],
                                 selected_index=_current_lateral_profile(), button_width=170,
                                 callback=lambda index, h=lat_holder: _lateral_callback(h["item"], index),
                                 icon="chffr_wheel.png")
  lat_holder["item"] = rows["lateral"] = lateral
  lateral.show_all_choices = True  # the large settings editor otherwise shows only 3 of the choices
  items.append(lateral)

  dm_holder = {}
  dm = multiple_button_item(lambda: _op10_title(bradley.DRIVER_MONITORING, "Driver Monitoring"),
                            lambda: _op10_description(bradley.DRIVER_MONITORING, tr(DM_DESCRIPTION)),
                            buttons=[lambda n=n: tr(n) for _, n in DM_POLICIES], selected_index=_current_dm_policy(),
                            button_width=230, callback=lambda index, h=dm_holder: _dm_callback(h["item"], index),
                            icon="monitoring.png")
  dm_holder["item"] = rows["dm"] = dm
  items.append(dm)

  learned_view = LearnedTuneView()
  learned = button_item(lambda: tr("Learned Tune: ") + PROFILE_NAMES.get(bradley.load()[bradley.LATERAL_PROFILE], ""),
                        lambda: tr("VIEW"), lambda: tr(LEARNED_DESCRIPTION), callback=lambda: gui_app.push_widget(learned_view))
  learned.action_item.set_value(learned_row_value)
  items.append(learned)
  items.append(button_item(lambda: tr("Reset Learned Tune: ") + PROFILE_NAMES.get(bradley.load()[bradley.LATERAL_PROFILE], ""),
                           lambda: tr("RESET"), lambda: tr(RESET_DESCRIPTION), callback=_reset_learned))

  for key, title, desc in TOGGLES + (DISPLAY_TOGGLE,):
    holder = {}  # the callback needs the item it belongs to, which exists only after toggle_item returns
    item = toggle_item(lambda t=title, k=key: _op10_title(k, t),
                       lambda d=desc, k=key: _op10_description(k, tr(d) + tr(RESTART_NOTE)), settings[key],
                       callback=lambda state, h=holder, k=key: _toggle_callback(h["item"], k, state), icon="chffr_wheel.png")
    holder["item"] = item
    items.append(item)
  for key, title, desc in LIVE_DISPLAY_TOGGLES:
    holder = {}
    item = toggle_item(lambda t=title, k=key: _op10_title(k, t), lambda d=desc, k=key: _op10_description(k, tr(d)),
                       settings[key],
                       callback=lambda state, h=holder, k=key: _toggle_callback(h["item"], k, state, restart=False),
                       icon="chffr_wheel.png")
    holder["item"] = item
    items.append(item)
  return items


def add_bradley_menu(items: list) -> None:
  """Insert the menu at the top of a settings scroller's item list."""
  items[0:0] = bradley_menu_items()


# ---- pedal-owner bar along the bottom of the onroad status edge ----------------------------------------------------
# Who has gas and brake: openpilot vs stock MRCC. Blends between the two colours during Blended mode's crossfade.
# Chosen to stay clear of StarPilot's own edge colours (green engaged, teal AOL, orange experimental, red traffic,
# pink long-only, yellow manual chill, purple switchback) and the amber/red blinker and blindspot halves.
OWNER_OPENPILOT_COLOR = rl.Color(255, 255, 255, 255)  # white: openpilot (camera) has the pedals
OWNER_MRCC_COLOR = rl.Color(40, 110, 255, 255)  # blue: stock Mazda radar cruise has the pedals
OWNER_BAR_HEIGHT = 30  # the status edge is 30 px wide; the band also covers its inner side
_owner_cache = {"t": -1.0, "share": None, "settings_t": -1.0, "enabled": False}


def _owner_share():
  now = time.monotonic()
  if now - _owner_cache["settings_t"] >= 1.0:  # the toggle, re-read once a second so OFF clears without a restart
    _owner_cache["enabled"], _owner_cache["settings_t"] = bradley.load()[bradley.BRADLEY_DISPLAY], now
  if not _owner_cache["enabled"]:
    return None
  if now - _owner_cache["t"] >= 0.1:  # the UI draws at 20-60 fps; read the file at most 10x a second
    _owner_cache["share"], _owner_cache["t"] = bradley.read_long_owner(), now
  return _owner_cache["share"]


def owner_color(share: float) -> rl.Color:
  def mix(a: int, b: int) -> int:
    return int(round(a + (b - a) * share))
  m, o = OWNER_MRCC_COLOR, OWNER_OPENPILOT_COLOR
  return rl.Color(mix(m.r, o.r), mix(m.g, o.g), mix(m.b, o.b), 255)


def render_long_owner_bar(state, content: rl.Rectangle, frame_width: int, frame_height: int) -> None:
  """Recolour the bottom of the large status edge by pedal owner. Nothing is drawn with Bradley's Display off
  or while cruise is off."""
  from openpilot.starpilot.ui import clip
  from openpilot.starpilot.ui.onroad_state import AlertSize
  if state.alert.size == AlertSize.FULL or state.alert.critical:
    return
  _render_stock_cruise_label(content)
  _render_info_line(content)
  share = _owner_share()
  if share is None:
    return
  top = int(content.y + content.height - OWNER_BAR_HEIGHT)
  clip.begin_scissor_mode(0, top, frame_width, frame_height - top)
  try:
    rl.draw_rectangle_rounded_lines_ex(content, 0.12, 10, 30, owner_color(share))
  finally:
    clip.end_scissor_mode()


# ---- STOCK MRCC label: the gesture took (MRCC button, then Cancel twice) -------------------------------------------
# Shown whatever Bradley's Display is set to: it tells the driver the comma won't brake for anything itself.
_stock_cache = {"t": -1.0, "on": False}


def _render_stock_cruise_label(content: rl.Rectangle) -> None:
  try:
    now = time.monotonic()
    if now - _stock_cache["t"] >= 0.1:
      _stock_cache["on"], _stock_cache["t"] = bradley.stock_cruise_shown(), now
    if not _stock_cache["on"]:
      return
    font = gui_app.font(FontWeight.BOLD)
    text, size = "STOCK MRCC", 44
    w = measure_text_cached(font, text, size).x
    x = content.x + (content.width - w) / 2
    y = content.y + content.height - OWNER_BAR_HEIGHT - size - 34
    rl.draw_rectangle_rounded(rl.Rectangle(x - 24, y - 10, w + 48, size + 20), 0.4, 10, rl.Color(0, 0, 0, 170))
    rl.draw_text_ex(font, text, rl.Vector2(x, y), size, 0, OWNER_MRCC_COLOR)
  except Exception:  # display only
    pass


# ---- the onroad info line: what this drive is running with ---------------------------------------------------------
_info_cache = {"t": -10.0, "text": None}


def _info_text():
  now = time.monotonic()
  if now - _info_cache["t"] < 2.0:
    return _info_cache["text"]
  _info_cache["t"] = now
  try:
    settings = bradley.load()
    if not settings[bradley.INFO_LINE]:
      _info_cache["text"] = None
    else:
      params = Params()
      status = applied.running_drive()
      if status is None or status.get("car") != str(bradley.CAR.MAZDA_CX_30):
        _info_cache["text"] = None  # no drive, or not a CX-30: nothing to describe
        return None
      used = {k: v for k, v in status.items() if k in settings}
      _info_cache["text"] = applied.info_line_text(settings, used, params.get_bool("BlendedACC"),
                                           params.get("LongitudinalPersonality", return_default=True),
                                           bradley.stock_cruise_shown())
  except Exception:
    _info_cache["text"] = None
  return _info_cache["text"]


def _render_info_line(content: rl.Rectangle) -> None:
  """Centered just inside the top status edge, small and dim so it never competes with the speed."""
  try:
    text = _info_text()
    if not text:
      return
    font = gui_app.font(FontWeight.MEDIUM)
    size = 26
    w = measure_text_cached(font, text, size).x
    x = content.x + (content.width - w) / 2
    y = content.y + 4
    rl.draw_rectangle_rounded(rl.Rectangle(x - 16, y - 2, w + 32, size + 8), 0.5, 8, rl.Color(0, 0, 0, 120))
    rl.draw_text_ex(font, text, rl.Vector2(x, y), size, 0, rl.Color(255, 255, 255, 200))
  except Exception:  # display only
    pass


# ---- the car's distance bars beside openpilot's following-distance widget (bottom left) ---------------------------
CAR_BAR_GAP = 16
_bars_cache = {"t": -10.0, "bars": None, "settings_t": -10.0, "enabled": False}


def _car_bars():
  now = time.monotonic()
  if now - _bars_cache["settings_t"] >= 1.0:
    try:
      _bars_cache["enabled"] = bool(bradley.load()[bradley.CAR_BARS])
    except Exception:
      _bars_cache["enabled"] = False
    _bars_cache["settings_t"] = now
  if not _bars_cache["enabled"]:
    return None
  if now - _bars_cache["t"] >= 0.1:
    from openpilot.starpilot.bradley.follow_distance import read_bars
    _bars_cache["bars"], _bars_cache["t"] = read_bars(), now
  return _bars_cache["bars"]


def _car_bars_rect(state, rect: rl.Rectangle) -> rl.Rectangle:
  """Right of openpilot's widget, or right of the driver-monitor icon when that sits on the same row."""
  from openpilot.starpilot.ui.onroad_customization import placement, widget_size
  x = rect.x + rect.width + CAR_BAR_GAP
  try:
    monitor = placement(state.customization, "large", "driver_monitor")
    if monitor["enabled"]:
      w, h = widget_size(state.customization, "large", "driver_monitor")
      if monitor["x"] + w > rect.x and monitor["x"] < x + rect.width and monitor["y"] < rect.y + rect.height and \
         monitor["y"] + h > rect.y:
        x = monitor["x"] + w + CAR_BAR_GAP
  except Exception:
    pass
  return rl.Rectangle(x, rect.y, rect.width, rect.height)


def render_car_bars(widget, state, rect: rl.Rectangle, alpha: float) -> None:
  """Same car icon and scale as openpilot's bars; four bars, lit up to the car's setting, and an MRCC label."""
  try:
    bars = _car_bars()
    if not bars or alpha <= 0.01:
      return
    box = _car_bars_rect(state, rect)
    widget._draw_centered(widget._lead_car[0], box, 100, 0.9 * alpha)
    padding = box.width / 15
    scale = min((box.width - padding) / 76, (box.height - padding) / 94)
    cx, cy0 = box.x + box.width / 2, box.y + box.height / 2
    for i, (y, w, h) in enumerate(((118, 26, 6), (129, 34, 7), (140, 42, 8), (152, 50, 9))):
      on = i < bars
      color = rl.Color(255, 255, 255, round(255 * alpha * (0.9 if on else 0.3)))
      bw, bh = w * scale, h * scale
      rl.draw_rectangle_rounded(rl.Rectangle(cx - bw / 2, cy0 + (y - 126) * scale - bh / 2, bw, bh), 1.0, 6, color)
    font = gui_app.font(FontWeight.SEMI_BOLD)
    size = max(14, int(15 * scale))
    tw = measure_text_cached(font, "MRCC", size).x
    rl.draw_text_ex(font, "MRCC", rl.Vector2(cx - tw / 2, cy0 + (166 - 126) * scale), size, 0,
                    rl.Color(OWNER_MRCC_COLOR.r, OWNER_MRCC_COLOR.g, OWNER_MRCC_COLOR.b, round(230 * alpha)))
  except Exception:  # display only
    pass
