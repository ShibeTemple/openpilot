"""Bradley's Menu: CX-30 settings over 27jwong's branch. Logic lives in opendbc/car/mazda/bradley.py.

StarPilot's settings rail is a fixed, pixel-positioned list that is already full on a comma 3, so the menu is a
section at the top of the Toggles page. The single hook is in starpilot/ui/runtime_app.py (search "Bradley's menu").
The pedal-owner bar at the bottom of the onroad status edge is drawn from starpilot/ui/onroad.py (same tag).
Descriptions support only <b>, <ul>/<li>, <br> and headings (no tables), so comparisons are ON/OFF lists.
"""
import time

from opendbc.car.mazda import bradley
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.ui.raylib import rl
from openpilot.system.ui.lib.application import gui_app, FontWeight, MousePos
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import (ITEM_TEXT_VALUE_COLOR, ListItem, TextAction, multiple_button_item,
                                                   toggle_item)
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

DISPLAY_TOGGLE = (
  bradley.BRADLEY_DISPLAY,
  "Bradley's Display",
  "Onroad additions on top of StarPilot's screen. <b>OFF</b> = StarPilot's display, unchanged." +
  "<ul><li><b>Pedal-owner bar:</b> the bottom of the status border shows who has gas and brake: " +
  "<b>white</b> = openpilot, <b>blue</b> = stock MRCC, in between while Blended mode crossfades. " +
  "In MRCC S&G it turns white only while the comma holds the car at a stop. Hidden while cruise is off.</li></ul>")

LATERAL_PROFILES = ((bradley.JWONG, "27jwong"), (bradley.MORETORE, "MoreTore"), (bradley.FROGPILOT, "FrogPilot"),
                    (bradley.ADVANCED_FROGPILOT, "Adv. FP"))
LATERAL_DESCRIPTION = (
  "Steering tune. <b>27jwong</b> = fitted to his CX-30 · <b>MoreTore</b> = StarPilot-dev · " +
  "<b>FrogPilot</b> = mazda-frogpilot's values (your previous branch) · <b>Adv. FP</b> = Advanced FrogPilot: " +
  "mazda-frogpilot's values <i>and</i> its steering code." +
  "<ul><li><b>Steer delay:</b> 27jwong 0.25 s · MoreTore 0.5 s · FrogPilot and Adv. FP 0.335 s (openpilot adds 0.2 s to each)</li>" +
  "<li><b>Torque curve a, b, c, offset:</b> 27jwong 6.694, 0.712, 0.215, +0.023 · the others " +
  "4.687, 0.800, 0.182, none</li>" +
  "<li><b>Lat-accel factor:</b> 27jwong 1.1 · the others 1.45</li>" +
  "<li><b>Friction:</b> 27jwong 0.367 · MoreTore 0.238 · FrogPilot and Adv. FP 0.33</li>" +
  "<li><b>Center of mass from front:</b> 27jwong 41% · MoreTore 38% · FrogPilot and Adv. FP 41% of wheelbase</li>" +
  "<li><b>Steer while stopped:</b> 27jwong yes · MoreTore yes · FrogPilot and Adv. FP no</li></ul>" +
  "Steering limits are the same in all four. The first three use StarPilot's steering controller. " +
  "<b>Adv. FP</b> runs mazda-frogpilot's: its torque controller (kp 1.0, ki 0.3), its model curvature timing and " +
  "0.1 s smoothing, one learned delay for all speeds (no speed bins), and the model's curve with no StarPilot " +
  "lane-change smoothing, turn assist or lane centering. StarPilot's gas and brake modes are unchanged.")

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


# ---- comparison table, opened by tapping the menu header -----------------------------------------------------------
# Each page: title, column headers, column width fractions, rows, footer. A one-cell row is a section header.
GUIDE_PAGES = (
  ("Tunes: what each choice sets",
   ("Setting", "27jwong", "MoreTore", "FrogPilot", "Adv. FP"), (0.28, 0.18, 0.18, 0.18, 0.18),
   (("Steering (Lateral Tune selector)",),
    ("Steer delay (+0.2 s added)", "0.25 s", "0.5 s", "0.335 s", "0.335 s"),
    ("Torque curve a, b, c", "6.694, 0.712, 0.215", "4.687, 0.800, 0.182", "4.687, 0.800, 0.182", "4.687, 0.800, 0.182"),
    ("Torque offset", "+0.023 (leans left)", "none", "none", "none"),
    ("Lat-accel factor", "1.1", "1.45", "1.45", "1.45"),
    ("Friction", "0.367", "0.238", "0.33", "0.33"),
    ("Center of mass from front", "41%", "38%", "41%", "41%"),
    ("Steer while stopped", "yes", "yes", "no", "no"),
    ("Steering controller", "StarPilot", "StarPilot", "StarPilot", "FrogPilot"),
    ("Learned delay", "by speed", "by speed", "by speed", "one value"),
    ("Gas & brake (Longitudinal Tune: ON = 27jwong, OFF = MoreTore & FrogPilot)",),
    ("Proportional gain kp", "0.2 - 0.5 by speed", "0", "0", "0"),
    ("Integral gain ki", "1.0", "0.1", "0.1", "0.1"),
    ("Speed-error filter", "0.10 s", "none", "none", "none"),
    ("Brake overshoot cap", "0.1 m/s² past plan", "none", "none", "none"),
    ("Go-delay at a stop", "0.2 s", "none", "none", "none"),
    ("Actuator delay / stop accel", "0.35 s / -0.5", "0.35 s / -0.5", "0.35 s / -0.5", "0.35 s / -0.5"),
    ("Tires (Tire Speed Correction)",),
    ("Wheel speed scale", "x1.049 (his tires)", "x1.000", "x1.000", "x1.000")),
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
  items = [_GuideHeader()]

  mode_holder = {}
  mode = multiple_button_item(lambda: tr("Longitudinal Control"), lambda: tr(LONG_MODE_DESCRIPTION),
                              buttons=[lambda m=m: tr(m) for m in LONG_MODES], selected_index=_current_long_mode(),
                              button_width=230, callback=lambda index, h=mode_holder: _long_mode_callback(h["item"], index),
                              icon="speed_limit.png")
  mode_holder["item"] = mode
  mode.show_all_choices = True  # the large settings editor otherwise shows only 3 of the 4 choices
  items.append(mode)

  lat_holder = {}
  lateral = multiple_button_item(lambda: tr("Lateral Tune"), lambda: tr(LATERAL_DESCRIPTION + RESTART_NOTE),
                                 buttons=[lambda n=n: tr(n) for _, n in LATERAL_PROFILES],
                                 selected_index=_current_lateral_profile(), button_width=230,
                                 callback=lambda index, h=lat_holder: _lateral_callback(h["item"], index),
                                 icon="chffr_wheel.png")
  lat_holder["item"] = lateral
  lateral.show_all_choices = True  # the large settings editor otherwise shows only 3 of the 4 choices
  items.append(lateral)

  for key, title, desc in TOGGLES + (DISPLAY_TOGGLE,):
    holder = {}  # the callback needs the item it belongs to, which exists only after toggle_item returns
    item = toggle_item(lambda t=title: tr(t), lambda d=desc: tr(d) + tr(RESTART_NOTE), settings[key],
                       callback=lambda state, h=holder, k=key: _toggle_callback(h["item"], k, state), icon="chffr_wheel.png")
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
  share = _owner_share()
  if share is None:
    return
  top = int(content.y + content.height - OWNER_BAR_HEIGHT)
  clip.begin_scissor_mode(0, top, frame_width, frame_height - top)
  try:
    rl.draw_rectangle_rounded_lines_ex(content, 0.12, 10, 30, owner_color(share))
  finally:
    clip.end_scissor_mode()
