"""Bradley's menu: the onroad steering column, beside StarPilot's developer sidebar.

Seven bubbles in the developer sidebar's style:
  DELAY, FRICTION, LAT ACCEL  the learned value, its tune's baseline, and a bar for how far it moved (±50% at the ends;
                              green within 10%, yellow 10-25%, red beyond). Friction and lat accel show as fixed where
                              the controller never applies the learned ones: Adv. FP and Claude (as on FrogPilot) and
                              the openpilot 1.0 profile (upstream applies them to other brands only)
  LATE / OVERSHOOT            this drive's under- and over-steer corrections (starpilot/bradley/steerwatch.py)
  SHARP / TAKEOVER            sudden catch-ups, and times you took the wheel
  CLEAN CURVES                curves with none of the above
  TORQUE LIMIT                share of steering time the Mazda torque rate limit held openpilot's command back
All text is ASCII: the column's bitmap fonts carry no other glyphs (a middle dot drew as '?').
A bubble's border flashes for two seconds when it counts something. Toggle: Bradley's menu > Onroad Steering Column.

Hooks (tag "Bradley's menu"): starpilot/ui/runtime_app.py narrows the road by reserved_width(); starpilot/ui/onroad.py
calls render() and moves the developer sidebar right by what it returns.
"""
import math
import time

from opendbc.car.mazda import bradley
from openpilot.starpilot.ui.raylib import rl
from openpilot.starpilot.ui.layout_preview_sidebar import SIDEBAR_WIDTH, metric_rects
from openpilot.starpilot.ui.presentation import FontRole

COLUMN_WIDTH = SIDEBAR_WIDTH
FLASH_S = 2.0
GREEN, YELLOW, RED = rl.Color(51, 171, 76, 255), rl.Color(218, 175, 40, 255), rl.Color(226, 64, 64, 255)
GREY, DIM, OUTLINE = rl.Color(120, 120, 120, 255), rl.Color(170, 170, 170, 255), rl.Color(255, 255, 255, 85)
_cache = {"enabled_t": -10.0, "enabled": False, "drive": None, "live_t": -10.0, "live": None}


def enabled() -> bool:
  now = time.monotonic()
  if now - _cache["enabled_t"] >= 1.0:  # the toggle is read live: no restart
    try:
      from openpilot.starpilot.bradley import applied
      _cache["drive"] = applied.running_drive()  # the settings this drive's processes started with
      _cache["enabled"] = bool(bradley.load()[bradley.STEER_COLUMN]) and applied.cx30_drive()  # the CX-30's tune only
    except Exception:
      _cache["enabled"], _cache["drive"] = False, None
    _cache["enabled_t"] = now
  return _cache["enabled"]


def reserved_width() -> int:
  return COLUMN_WIDTH if enabled() else 0


def _live():
  now = time.monotonic()
  if now - _cache["live_t"] >= 0.5:
    from openpilot.starpilot.bradley.steerwatchd import read_live
    _cache["live"], _cache["live_t"] = read_live(), now
  return _cache["live"]


def deviation_color(fraction):
  if fraction is None:
    return GREY
  magnitude = abs(fraction)
  return GREEN if magnitude < 0.10 else YELLOW if magnitude <= 0.25 else RED


def count_color(count, steer_s) -> rl.Color:
  """By rate, so a long drive isn't red just for being long: under 1 per 10 min green, under 3 yellow."""
  if count is None:
    return GREY
  if count == 0:
    return GREEN
  rate = count / max(steer_s / 600.0, 1.0)
  return YELLOW if rate < 3 else RED


def _finite(value):
  try:
    number = float(value)
    return number if math.isfinite(number) else None
  except (TypeError, ValueError):
    return None


def learned_values(sm) -> dict:
  """Live learned values from the UI's SubMaster (None when a learner has not published)."""
  out = {"delay": None, "delay_learned": False, "friction": None, "laf": None, "torque_learned": False}
  try:
    if sm.seen["lateralDelay"]:
      d = sm["lateralDelay"]
      out["delay"] = _finite(d.lateralDelay)
      out["delay_learned"] = str(d.status) == "estimated"
    if sm.seen["lateralTorqueParameters"]:
      p = sm["lateralTorqueParameters"]
      out["friction"], out["laf"] = _finite(p.frictionCoefficientFiltered), _finite(p.latAccelFactorFiltered)
      out["torque_learned"] = bool(p.useParams) and bool(p.valid)
  except Exception:
    pass
  return out


def bubbles(learned: dict, live: dict | None, profile: str, drive: dict | None = None) -> list[dict]:
  """What each bubble shows: label, value, detail, value colour, bar fraction (None = no bar), flash key. drive: the
  running drive's settings (applied.running_drive()), which decide whether learned friction is applied at all."""
  base = bradley.profile_baseline(profile)
  base_delay = base["steer_actuator_delay"] + 0.2

  def learned_bubble(label, value, baseline, fmt, learned):
    if value is None:
      return {"label": label, "value": "-", "detail": f"base {baseline:{fmt}}", "color": GREY, "bar": None}
    fraction = value / baseline - 1.0 if baseline else None
    detail = f"base {baseline:{fmt}}  {fraction * 100:+.0f}%" if fraction is not None else f"base {baseline:{fmt}}"
    if not learned:
      detail = f"base {baseline:{fmt}}, learning"
    return {"label": label, "value": f"{value:{fmt}}", "detail": detail, "color": rl.WHITE,
            "bar": fraction if learned else None}

  run = {**(drive or {}), bradley.LATERAL_PROFILE: profile}
  fixed_detail = "fixed in OP 1.0" if run.get(bradley.OPENPILOT_10) else "fixed, like FrogPilot"

  def fixed_bubble(label, baseline, fmt):
    return {"label": label, "value": f"{baseline:{fmt}}", "detail": fixed_detail, "color": rl.WHITE, "bar": None}

  if base.get("fixed_delay") is not None:  # show the delay in use: the Developer "Actuator delay" setting can replace it
    delay = learned.get("delay")
    out = [{"label": "DELAY", "value": f"{base['fixed_delay'] if delay is None else delay:.2f}",
            "detail": f"{bradley.PROFILE_LABELS[profile]} fixes {base['fixed_delay']:.2f}", "color": rl.WHITE, "bar": None}]
  else:
    out = [learned_bubble("DELAY", learned.get("delay"), base_delay, ".2f", learned.get("delay_learned"))]
  if not bradley.learned_torque_applied(run):  # the controller steers with the tune's values
    out += [fixed_bubble("FRICTION", base["friction"], ".3f"), fixed_bubble("LAT ACCEL", base["lat_accel_factor"], ".2f")]
  else:
    out += [
      learned_bubble("FRICTION", learned.get("friction"), base["friction"], ".3f", learned.get("torque_learned")),
      learned_bubble("LAT ACCEL", learned.get("laf"), base["lat_accel_factor"], ".2f", learned.get("torque_learned")),
    ]
  counts = (live or {}).get("counts") or {}
  steer_s = float((live or {}).get("steer_s") or 0.0)

  def pair(label, a, b, flash):
    ca, cb = counts.get(a), counts.get(b)
    if live is None:
      return {"label": label, "value": "-", "detail": "waiting for a drive", "color": GREY, "bar": None, "flash": flash}
    worst = max(ca or 0, cb or 0)
    return {"label": label, "value": f"{ca or 0} / {cb or 0}", "detail": f"this drive, {steer_s / 60:.0f} min",
            "color": count_color(worst, steer_s), "bar": None, "flash": flash}

  out.append(pair("LATE / OVERSHOOT", "late", "overshoot", ("late", "overshoot")))
  out.append(pair("SHARP / TAKEOVER", "sharp", "override", ("sharp", "override")))
  clean, curves = (live or {}).get("clean_curves"), (live or {}).get("curves")
  if live is None or not curves:
    out.append({"label": "CLEAN CURVES", "value": "-", "detail": "no curves yet" if live else "waiting for a drive",
                "color": GREY, "bar": None})
  else:
    pct = 100.0 * clean / curves
    out.append({"label": "CLEAN CURVES", "value": f"{pct:.0f}%", "detail": f"{clean} of {curves} curves",
                "color": GREEN if pct >= 80 else YELLOW if pct >= 60 else RED, "bar": None})
  limited = (live or {}).get("limited_pct")
  out.append({"label": "TORQUE LIMIT", "value": "-" if limited is None else f"{limited:.0f}%",
              "detail": "of steering held back", "color": GREY if limited is None else rl.WHITE, "bar": None})
  return out


def _fit(fonts, text, size, width, minimum=16):
  measured = fonts.measure(text, FontRole.SEMI_BOLD, size)
  while measured.width > width and size > minimum:
    size -= 1
    measured = fonts.measure(text, FontRole.SEMI_BOLD, size)
  return size, measured


def _draw_bubble(fonts, rect, bubble, flash_color):
  rl.draw_rectangle_rounded_lines_ex(rect, 0.3, 10, 2, OUTLINE)
  if flash_color is not None:
    rl.draw_rectangle_rounded_lines_ex(rect, 0.3, 10, 5, flash_color)
  inner = rect.width - 24
  for text, size, y, color in ((bubble["label"], 23, rect.y + 10, DIM), (bubble["value"], 40, rect.y + 38, bubble["color"]),
                               (bubble["detail"], 21, rect.y + 86, DIM)):
    fitted, measured = _fit(fonts, text, size, inner)
    fonts.draw(text, FontRole.SEMI_BOLD, fitted, rect.x + (rect.width - measured.width) / 2, y, color)
  fraction = bubble.get("bar")
  if fraction is not None:
    left, right, y = rect.x + 18, rect.x + rect.width - 18, rect.y + rect.height - 10
    middle = (left + right) / 2
    rl.draw_rectangle_rec(rl.Rectangle(left, y - 2, right - left, 4), rl.Color(255, 255, 255, 40))
    end = middle + max(-1.0, min(1.0, fraction / 0.5)) * (right - left) / 2
    rl.draw_rectangle_rec(rl.Rectangle(min(middle, end), y - 3, abs(end - middle), 6), deviation_color(fraction))
    rl.draw_rectangle_rec(rl.Rectangle(middle - 1.5, y - 8, 3, 16), rl.WHITE)


def render(fonts, x: float, height: float) -> int:
  """Draw the column with its left edge at x. Returns the width used (0 when the toggle is off)."""
  if not enabled():
    return 0
  live = None
  try:
    from openpilot.selfdrive.ui.ui_state import ui_state
    live = _live()
    drive = _cache["drive"]
    profile = (live or {}).get("profile") or (drive or {}).get(bradley.LATERAL_PROFILE) or bradley.load()[bradley.LATERAL_PROFILE]
    items = bubbles(learned_values(ui_state.sm), live, profile, drive)
  except Exception:
    items = []
  frame = rl.Rectangle(x, 0, COLUMN_WIDTH, height)
  rl.draw_rectangle_rec(frame, rl.BLACK)
  flash_kind = None
  if live is not None and live.get("last_event_mono") is not None and live.get("recent"):
    if time.monotonic() - float(live["last_event_mono"]) < FLASH_S:
      flash_kind = live["recent"][-1].get("kind")
  for rect, bubble in zip(metric_rects(frame, len(items)), items, strict=True):
    flash = flash_kind is not None and flash_kind in bubble.get("flash", ())
    _draw_bubble(fonts, rect, bubble, (RED if flash_kind in ("late", "overshoot", "sharp") else YELLOW) if flash else None)
  return COLUMN_WIDTH
