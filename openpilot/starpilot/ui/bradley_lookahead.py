"""Bradley's menu: a white bar across the driving path where the steering controller looks ahead to.

modeld turns the model's plan into a steering request by reading the plan at the action time: how far ahead the car
must aim so that, after the steering delay, it is where the plan wants it. StarPilot: learned steer delay + 0.075 s
(one model frame plus half a frame); Advanced FrogPilot: delay + 0.1 s smoothing + 0.05 s (selfdrive/modeld/modeld.py).
The openpilot 1.0 profile runs StarPilot's timing for every tune (its modeld never runs FrogPilot's pipeline), so the
choice follows the running drive's settings, as modeld's does.
The bar is drawn at the plan's position at that time, across the path's width, with the time beside it. A longer delay
or a higher speed moves it further out.

Hook (tag "Bradley's menu"): selfdrive/ui/onroad/model_renderer.py, after the path is drawn.
"""
import time

import numpy as np

from opendbc.car.mazda import bradley
from openpilot.starpilot.ui.raylib import rl

STARPILOT_LEAD = 0.05 + 0.025  # DT_MDL frame delay + half-frame action delay
FROGPILOT_LEAD = 0.1 + 0.05  # FrogPilot's 0.1 s smoothing + DT_MDL
HALF_WIDTH = 0.9  # m, the path's half width (model_renderer draws the path at ±0.9 m)
_cache = {"t": -10.0, "enabled": False, "frogpilot": False}


def _settings() -> tuple[bool, bool]:
  now = time.monotonic()
  if now - _cache["t"] >= 1.0:  # read live: no restart
    try:
      settings = bradley.load()
      _cache["enabled"] = bool(settings[bradley.LOOKAHEAD_BAR])
      from openpilot.starpilot.bradley import applied
      drive = applied.running_drive()  # what modeld started with; the menu's settings until a drive starts
      _cache["frogpilot"] = bradley.runs_frogpilot_pipeline({**settings, **(drive or {})})
    except Exception:
      _cache["enabled"] = False
    _cache["t"] = now
  return _cache["enabled"], _cache["frogpilot"]


def action_time(sm, frogpilot: bool) -> float | None:
  """The time modeld reads the plan at, from the delay it is using now."""
  delay = None
  if sm.seen["lateralDelay"]:
    delay = float(sm["lateralDelay"].lateralDelay)
  elif sm.seen["carParams"]:
    delay = float(sm["carParams"].steerActuatorDelay) + 0.2
  if delay is None or not np.isfinite(delay) or delay <= 0.0:
    return None
  return delay + (FROGPILOT_LEAD if frogpilot else STARPILOT_LEAD)


def point_at(model, t: float) -> tuple[float, float, float] | None:
  ts = np.asarray(model.position.t, dtype=np.float64)
  if ts.size < 2 or not ts[0] <= t <= ts[-1]:
    return None
  return (float(np.interp(t, ts, model.position.x)), float(np.interp(t, ts, model.position.y)),
          float(np.interp(t, ts, model.position.z)))


def draw(renderer, sm) -> None:
  enabled, frogpilot = _settings()
  if not enabled:
    return
  try:
    t = action_time(sm, frogpilot)
    point = point_at(sm["modelV2"], t) if t is not None else None
    if point is None or point[0] < 2.0:  # too close to the car to read (stopped or crawling)
      return
    x, y, z = point
    z += renderer._path_offset_z
    left = renderer._map_to_screen(x, y - HALF_WIDTH, z)
    right = renderer._map_to_screen(x, y + HALF_WIDTH, z)
    if left is None or right is None:
      return
    a, b = rl.Vector2(*left), rl.Vector2(*right)
    rl.draw_line_ex(a, b, 11, rl.Color(0, 0, 0, 120))
    rl.draw_line_ex(a, b, 6, rl.WHITE)
    from openpilot.system.ui.lib.application import FontWeight, gui_app
    label = f"{t:.2f} s"
    rl.draw_text_ex(gui_app.font(FontWeight.SEMI_BOLD), label, rl.Vector2(max(a.x, b.x) + 14, (a.y + b.y) / 2 - 18), 36,
                    0, rl.Color(255, 255, 255, 220))
  except Exception:
    pass  # display only
