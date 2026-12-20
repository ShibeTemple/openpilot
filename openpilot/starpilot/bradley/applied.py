"""Bradley's menu: which settings are in effect, for the green / yellow / red status row.

Bradley's settings are read when something starts, not live:
  - drive settings (lateral tune, gas/brake mode, tire correction, display) when the onroad processes start (card)
  - Ghost Mode when the manager starts (boot)
Each start writes what it used to RAM (/dev/shm, so a reboot clears it), and the status compares that with the menu:
  green   everything in effect, or (car off) the changes load by themselves when the car starts
  yellow  the car is on and openpilot is running with older settings: restart openpilot (or reboot)
  red     Ghost Mode changed: reboot
The display-only rows (onroad column, lookahead bar) are read live and never need a restart.
"""
import json
import os
import tempfile
import time
from dataclasses import dataclass, field

from opendbc.car.mazda import bradley

ROOT = "/dev/shm" if os.path.isdir("/dev/shm") else tempfile.gettempdir()
BOOT_PATH = os.path.join(ROOT, "bradley_applied_boot.json")
DRIVE_PATH = os.path.join(ROOT, "bradley_applied_drive.json")
SINK_PATH = os.path.join(ROOT, "bradley_sink_status.json")
BOOT_KEYS = (bradley.GHOST_MODE,)
DRIVE_KEYS = (bradley.LATERAL_PROFILE, bradley.GEN2_LONG_TUNE, bradley.MRCC_ONLY, bradley.MRCC_SNG,
              bradley.TIRE_CORRECTION, bradley.BRADLEY_DISPLAY, bradley.CLOSE_FOLLOW,
              bradley.STOCK_CRUISE_GESTURE, bradley.STALK_EXPERIMENTAL,
              bradley.BLENDED_FROGPILOT_STOP, bradley.DRIVER_MONITORING, bradley.OPENPILOT_10,
              bradley.OP10_LEARNING, bradley.OP10_CALM_TUNE, bradley.OP10_CURVE_SLOWDOWN)
CARD_MODULE = b"openpilot.selfdrive.car.card"

CURRENT, NEXT_DRIVE, PENDING, RESTART, REBOOT = "current", "next_drive", "pending", "restart", "reboot"
COLORS = {CURRENT: (51, 171, 76), NEXT_DRIVE: (51, 171, 76), PENDING: (218, 175, 40),
          RESTART: (218, 175, 40), REBOOT: (226, 64, 64)}

LONG_MODE_NAMES = {0: "Blended / openpilot", 2: "MRCC", 3: "MRCC S&G"}
NAMES = {
  bradley.GHOST_MODE: "Ghost Mode",
  bradley.LATERAL_PROFILE: "Lateral Tune",
  bradley.GEN2_LONG_TUNE: "Longitudinal Tune",
  bradley.TIRE_CORRECTION: "Tire Speed Correction",
  bradley.BRADLEY_DISPLAY: "Bradley's Display",
  bradley.CLOSE_FOLLOW: "Low-Speed Close Follow",
  bradley.STOCK_CRUISE_GESTURE: "Stock MRCC Gesture",
  bradley.STALK_EXPERIMENTAL: "4 Bars = Experimental",
  bradley.BLENDED_FROGPILOT_STOP: "Blended Stop & Go: mazda-frogpilot",
  bradley.DRIVER_MONITORING: "Driver Monitoring",
  bradley.OPENPILOT_10: "openpilot 1.0 Profile",
  bradley.OP10_LEARNING: "openpilot 1.0 Learning Mode",
  bradley.OP10_CALM_TUNE: "OP 1.0 Calm Steering Tune",
  bradley.OP10_CURVE_SLOWDOWN: "OP 1.0 Curve Slowdown",
  "long_mode": "Longitudinal Control",
}


def _write(path: str, value: dict) -> None:
  tmp = f"{path}.{os.getpid()}.tmp"
  with open(tmp, "w") as f:
    json.dump(value, f)
  os.replace(tmp, path)


def _read(path: str) -> dict | None:
  try:
    with open(path) as f:
      value = json.load(f)
    return value if isinstance(value, dict) else None
  except (OSError, ValueError):
    return None


def record_boot() -> None:
  """manager_init: the boot-level settings this boot runs with."""
  try:
    from openpilot.starpilot.bradley import ghost
    _write(BOOT_PATH, {bradley.GHOST_MODE: ghost.active(), "t": time.time()})  # noqa: TID251 shown as a wall-clock time
  except Exception:
    pass


def record_drive(fingerprint: str = "") -> None:
  """card, at drive start: the drive-level settings these onroad processes run with, and which car this is."""
  try:
    bradley.clear_live()
    clear_sink_state()
    settings = bradley.load()
    _write(DRIVE_PATH, {**{k: settings[k] for k in DRIVE_KEYS}, "car": str(fingerprint), "pid": os.getpid(),
                        "t": time.time()})  # noqa: TID251 wall-clock
  except Exception:
    pass


def load_drive() -> dict | None:
  """Return the currently recorded drive settings dict, or None if missing."""
  return _read(DRIVE_PATH)


def record_drive_partial(current: dict) -> None:
  """Update the drive mirror with live-applied settings while preserving card metadata (car, pid)."""
  try:
    existing = _read(DRIVE_PATH) or {}
    merged = {**existing, **current, "t": time.time()}  # noqa: TID251 wall-clock
    _write(DRIVE_PATH, merged)
    clear_sink_state()
  except Exception:
    pass


def record_partial_skip(why: str, keys: tuple[str, ...] = ()) -> None:
  """Record why bradleysinkd deferred live-safe changes (for yellow pending UI status)."""
  try:
    _write(SINK_PATH, {"reason": str(why), "keys": list(keys), "t": time.time()})  # noqa: TID251 wall-clock
  except Exception:
    pass


def read_sink_skip() -> dict | None:
  return _read(SINK_PATH)


def clear_sink_state() -> None:
  try:
    if os.path.exists(SINK_PATH):
      os.remove(SINK_PATH)
  except OSError:
    pass


def _alive(pid) -> bool:
  try:
    with open(f"/proc/{int(pid)}/cmdline", "rb") as f:
      return CARD_MODULE in f.read()
  except (OSError, TypeError, ValueError):
    return False


def running_drive() -> dict | None:
  """The settings record of the drive that is running now: written by the card process that is still alive.

  card writes it only after fingerprinting, a few seconds after the car turns on. Until then the file still holds the
  previous drive's record, so a reader that starts with the car (steerwatchd) must wait for this, not take the file.
  """
  drive = _read(DRIVE_PATH)
  return drive if drive is not None and _alive(drive.get("pid")) else None


def cx30_drive() -> bool:
  """Whether the drive running now is a CX-30's: Bradley's onroad overlays describe that car only."""
  drive = running_drive()
  return drive is not None and drive.get("car") == str(bradley.CAR.MAZDA_CX_30)


def openpilot10_applied_torque(cp, drive: dict | None = None, learned=None):
  """For the developer sidebar: the friction and lat-accel factor the openpilot 1.0 profile's controller steers with,
  shaped like starpilotLateralState.torqueTuning (which upstream's controls loop does not publish), or None when the
  running drive is not that profile on this car. Upstream applies learned values only to its own torqued brands, never
  a Mazda, so these are the tune's own values (locked), unless Learning Mode is on: then torqued's (learned: its
  lateralTorqueParameters), applied as upstream's controller applies them, once torqued says to use them."""
  from types import SimpleNamespace
  drive = running_drive() if drive is None else drive
  if (not drive or not drive.get(bradley.OPENPILOT_10) or drive.get("car") != str(bradley.CAR.MAZDA_CX_30) or
      cp is None or cp.carFingerprint != bradley.CAR.MAZDA_CX_30 or cp.lateralTuning.which() != "torque"):
    return None
  torque = cp.lateralTuning.torque
  if bradley.learned_torque_applied(drive):
    if learned is None or not learned.useParams:
      return SimpleNamespace(version=1, friction=float(torque.friction), factor=float(torque.latAccelFactor), learned=False,
                             manualFriction=False, manualFactor=False)
    return SimpleNamespace(version=1, friction=float(learned.frictionCoefficientFiltered),
                           factor=float(learned.latAccelFactorFiltered), learned=bool(learned.valid),
                           manualFriction=False, manualFactor=True)  # a Mazda's factor is the tune's (FRICTION_ONLY_CARS)
  return SimpleNamespace(version=1, friction=float(torque.friction), factor=float(torque.latAccelFactor), learned=False,
                         manualFriction=True, manualFactor=True)


def _long_mode(settings: dict) -> int:
  return 2 if settings.get(bradley.MRCC_ONLY) else 3 if settings.get(bradley.MRCC_SNG) else 0


def _describe(key: str, old, new) -> str:
  if key == bradley.LATERAL_PROFILE:
    return f"{NAMES[key]} {bradley.PROFILE_LABELS.get(old, old)} → {bradley.PROFILE_LABELS.get(new, new)}"
  if key == "long_mode":
    return f"{NAMES[key]} {LONG_MODE_NAMES.get(old, old)} → {LONG_MODE_NAMES.get(new, new)}"
  if key == bradley.DRIVER_MONITORING:
    return f"{NAMES[key]} {bradley.DM_LABELS.get(old, old)} → {bradley.DM_LABELS.get(new, new)}"
  return f"{NAMES.get(key, key)} {'on' if new else 'off'}"


def drive_changes(current: dict, used: dict) -> list[str]:
  changes = []
  for key in (bradley.LATERAL_PROFILE, bradley.GEN2_LONG_TUNE, bradley.TIRE_CORRECTION, bradley.BRADLEY_DISPLAY,
              bradley.CLOSE_FOLLOW, bradley.STOCK_CRUISE_GESTURE, bradley.STALK_EXPERIMENTAL,
              bradley.BLENDED_FROGPILOT_STOP, bradley.OPENPILOT_10, bradley.OP10_LEARNING, bradley.OP10_CALM_TUNE,
              bradley.OP10_CURVE_SLOWDOWN):
    if key in used and used[key] != current[key]:
      changes.append(_describe(key, used[key], current[key]))
  if bradley.MRCC_ONLY in used and _long_mode(used) != _long_mode(current):
    changes.append(_describe("long_mode", _long_mode(used), _long_mode(current)))
  return changes


@dataclass(frozen=True)
class Status:
  level: str
  title: str
  changes: tuple[str, ...] = ()
  notes: tuple[str, ...] = field(default=())

  @property
  def color(self) -> tuple[int, int, int]:
    return COLORS[self.level]

  @property
  def detail(self) -> str:
    return " · ".join(self.changes + self.notes)


def status(onroad: bool) -> Status:
  current = bradley.load()
  notes = []
  try:
    from openpilot.starpilot.lateral import bradley_learned
    if bradley_learned.reset_pending(current[bradley.LATERAL_PROFILE]):
      notes.append("learned tune reset")
  except Exception:
    pass

  boot = _read(BOOT_PATH)
  if boot is not None and bradley.GHOST_MODE in boot and bool(boot[bradley.GHOST_MODE]) != current[bradley.GHOST_MODE]:
    return Status(REBOOT, "Reboot needed", (f"Ghost Mode {'on' if current[bradley.GHOST_MODE] else 'off'}",) +
                  tuple(drive_changes(current, _read(DRIVE_PATH) or {})), tuple(notes))

  drive = _read(DRIVE_PATH)
  if onroad:
    if drive is None or not _alive(drive.get("pid")):
      return Status(CURRENT, "openpilot is starting", notes=tuple(notes))
    changes = drive_changes(current, drive)
    if changes or notes:
      changed_keys = [k for k in DRIVE_KEYS if k in drive and drive[k] != current[k]]
      all_hot = bool(changed_keys) and all(bradley.can_hot_apply(k, drive[k], current[k]) for k in changed_keys)
      skip = read_sink_skip()
      if all_hot and not notes and skip and skip.get("reason"):
        return Status(PENDING, f"Pending live sync ({skip['reason']})", tuple(changes), (f"pending: {skip['reason']}",))
      if all_hot and not notes:
        return Status(PENDING, "Pending live sync", tuple(changes), ("pending: waiting for safe state",))
      return Status(RESTART, "Restart needed", tuple(changes), tuple(notes))
    return Status(CURRENT, "Everything current")
  changes = drive_changes(current, drive or {})
  if changes or notes:
    return Status(NEXT_DRIVE, "Ready: loads when the car starts", tuple(changes), tuple(notes))
  return Status(CURRENT, "Everything current")


# ---- the onroad info line (drawn by selfdrive/ui/layouts/settings/bradley.py) ---------------------------------------
PERSONALITY_NAMES = {0: "Aggressive", 1: "Standard", 2: "Relaxed"}


def info_line_text(settings: dict, used: dict | None, blended: bool, personality, stock: bool) -> str:
  """The drive's settings (what card started with when known, else the menu), e.g.
  'Claude  |  Blended · 27jwong long  |  Relaxed'."""
  run = dict(settings, **(used or {}))
  lat = bradley.PROFILE_LABELS.get(run[bradley.LATERAL_PROFILE], run[bradley.LATERAL_PROFILE])
  blended_runs = blended and not run.get(bradley.OPENPILOT_10)  # openpilot 1.0 never hands the pedals to MRCC
  mode = "MRCC" if run[bradley.MRCC_ONLY] else "MRCC S&G" if run[bradley.MRCC_SNG] else ("Blended" if blended_runs else "openpilot")
  parts = [lat]
  if mode in ("Blended", "openpilot"):
    tune = "openpilot 1.0" if run.get(bradley.OPENPILOT_10) else "27jwong" if run[bradley.GEN2_LONG_TUNE] else "MoreTore"
    parts.append(f"{mode} · {tune} long")
    follow = [PERSONALITY_NAMES.get(personality, "")]
    if run[bradley.CLOSE_FOLLOW]:
      follow.append("close follow")
    if run.get(bradley.STALK_EXPERIMENTAL):
      follow.append("4 bars = exp")
    parts.append(" · ".join(f for f in follow if f))
  else:
    parts.append(mode)
  if stock:
    parts.append("STOCK MRCC")
  return "  |  ".join(p for p in parts if p)
