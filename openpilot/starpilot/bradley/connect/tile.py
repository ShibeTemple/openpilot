"""Bradley's menu: the home screen's CONNECT tile shows Bradley Connect instead of comma's servers.

Two short lines in a 240 x 126 tile on the dash, plus a colour for the side strip:
  line 1  the link:  BC ONLINE · NO WI-FI · METERED · TS DOWN · NO SERVER · BC ERROR · NOT SET UP · BC STOPPED
  line 2  the sync:  SYNCED · SYNC 12 (files left) · CHECKING · LAST 2H (last good sync while offline)
Read from the sync daemon's RAM status file (connect/config.py STATUS_PATH), so the UI never touches the network.
Hook: starpilot/ui/runtime_snapshot.py (connection) and starpilot/ui/home.py (the tile).
"""
import time

from openpilot.starpilot.bradley.connect import config

OK, BUSY, WARN, BAD = "ok", "busy", "warn", "bad"
STALE_S = 30.0  # the daemon writes every ~2 s; a status this old means it isn't running


def _ago(last_ok, now_wall) -> str:
  if not last_ok:
    return "NEVER SYNCED"
  age = max(0.0, now_wall - float(last_ok))
  if age < 3600:
    return f"LAST {max(1, int(age // 60))}M"
  if age < 86400 * 2:
    return f"LAST {int(age // 3600)}H"
  return f"LAST {int(age // 86400)}D"


def tile(status: dict | None, now_mono: float | None = None, now_wall: float | None = None) -> tuple[str, str, str]:
  """(line 1, line 2, level) for the home tile."""
  now_mono = time.monotonic() if now_mono is None else now_mono
  now_wall = time.time() if now_wall is None else now_wall  # noqa: TID251 compared with the daemon's wall-clock last_ok
  if not status or now_mono - float(status.get("mono", -1e9)) > STALE_S:
    return "BC", "STOPPED", WARN
  state = status.get("state", "")
  message = str(status.get("message", ""))
  last = _ago(status.get("last_ok"), now_wall)
  if state == "unpaired":
    return "BRADLEY", "NOT SET UP", WARN
  if state == "waiting":
    if "metered" in message:
      return "METERED", last, WARN
    if "starting" in message:
      return "BC", "STARTING", BUSY
    return "NO WI-FI", last, WARN
  if state == "unreachable":
    ts = status.get("ts")
    return ("TS DOWN" if ts not in (None, "running", "not_installed", "off") else "NO SERVER"), last, WARN
  if state == "error":
    return "BC ERROR", last, BAD
  if state == "syncing":
    left = int(status.get("left") or 0)
    return "BC ONLINE", (f"SYNC {left}" if left else "CHECKING"), BUSY
  if state == "idle":
    return ("BC ONLINE", "SYNCED", OK) if status.get("last_ok") else ("BC", "CONNECTING", BUSY)
  return "BC", state.upper()[:10] or "?", WARN


def current() -> tuple[str, str, str]:
  try:
    return tile(config.read_status())
  except Exception:
    return "BC", "?", WARN
