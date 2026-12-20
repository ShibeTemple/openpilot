#!/usr/bin/env python3
"""Bradley's menu: runs SteerWatch (steerwatch.py) on the live steering while the car is on.

Writes:
  - /dev/shm/bradley_steerwatch.json, twice a second: this drive's counts, for the onroad steering column
  - <log root>/../bradley/<route>.json, every 30 s and when the car turns off: counts, each event with its log time, the
    tune and the learned values at the start and the end of the drive. Bradley Connect uploads it with the drive.
Reads only: controlsState (torque controller), carState, carControl, carOutput, and the learners' outputs.
Started by the manager for every drive (system/manager/process_config.py, tag "Bradley's menu").
"""
import json
import os
import signal
import tempfile
import time

from openpilot.common.swaglog import cloudlog
from openpilot.common.hardware.hw import Paths
from openpilot.starpilot.bradley.steerwatch import KINDS, SteerWatch

SHM_PATH = os.path.join("/dev/shm" if os.path.isdir("/dev/shm") else tempfile.gettempdir(), "bradley_steerwatch.json")
LIVE_PERIOD = 0.5
SIDECAR_PERIOD = 30.0
SIDECAR_KEEP = 400  # newest per-drive files kept on the device
VERSION = 1


def sidecar_dir() -> str:
  return os.path.join(os.path.dirname(Paths.log_root().rstrip("/")), "bradley")


def _write_json(path: str, value) -> None:
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = f"{path}.{os.getpid()}.tmp"
  with open(tmp, "w") as f:
    json.dump(value, f, separators=(",", ":"))
  os.replace(tmp, path)


def read_live(max_age: float = 3.0) -> dict | None:
  """For the UI: the running drive's counts, or None when no drive is being watched."""
  try:
    with open(SHM_PATH) as f:
      value = json.load(f)
    if time.monotonic() - float(value.get("mono", 0)) > max_age:
      return None
    return value
  except (OSError, ValueError, TypeError, AttributeError):
    return None


def learned_snapshot(sm, torque_applied: bool = True) -> dict:
  """torque_applied: whether the drive's controller uses torqued's values at all (bradley.learned_torque_applied); the
  learner runs either way, so friction and laf are what it learned, and torque_applied says whether they steered."""
  out = {}
  try:
    if sm.seen["lateralDelay"]:
      d = sm["lateralDelay"]
      out.update(delay=round(float(d.lateralDelay), 4), delay_estimate=round(float(d.lateralDelayEstimate), 4),
                 delay_status=str(d.status))
    if sm.seen["lateralTorqueParameters"]:
      p = sm["lateralTorqueParameters"]
      out.update(friction=round(float(p.frictionCoefficientFiltered), 4), laf=round(float(p.latAccelFactorFiltered), 4),
                 torque_valid=bool(p.valid), torque_live=bool(p.useParams), torque_applied=bool(torque_applied))
    if sm.seen["vehicleParameters"]:
      p = sm["vehicleParameters"]
      out.update(steer_ratio=round(float(p.steerRatio), 3), angle_offset=round(float(p.angleOffsetAverageDeg), 3))
  except Exception:
    cloudlog.exception("bradley steerwatch: learned snapshot failed")
  return out


def _prune(directory: str) -> None:
  try:
    names = sorted((n for n in os.listdir(directory) if n.endswith(".json")),
                   key=lambda n: os.path.getmtime(os.path.join(directory, n)))
    for name in names[:-SIDECAR_KEEP]:
      os.unlink(os.path.join(directory, name))
  except OSError:
    pass


class Drive:
  def __init__(self, params):
    self.params = params
    self.watch = SteerWatch()
    self.started_wall = time.time()  # noqa: TID251 the server shows when the drive started
    self.started_mono = time.monotonic()
    # which tune this drive runs: known once card has fingerprinted and recorded it (refresh_settings)
    self.profile: str | None = None
    self.settings: dict = {}
    self.baseline: dict = {}
    self.settings_confirmed = False
    self.refresh_settings()
    self.learned_start: dict = {}
    self.learned_now: dict = {}
    self.first_mono_ns = None
    self.engaged_s = 0.0
    self.route = None
    self.written_route = None
    self.last_event_mono = None

  def refresh_settings(self, final: bool = False) -> None:
    """Take this drive's tune from the running card's record. The file on disk belongs to the previous drive until card
    rewrites it, so reading it at start-up labelled drives with the tune before a change. At the end of a drive that
    never confirmed one, fall back to the menu's current settings."""
    if self.settings_confirmed:
      return
    from opendbc.car.mazda import bradley
    from openpilot.starpilot.bradley import applied
    used = applied.running_drive()
    if used is None and not final:
      return
    settings = bradley.load()
    used = used or {}
    self.profile = used.get(bradley.LATERAL_PROFILE, settings[bradley.LATERAL_PROFILE])
    self.settings = {k: used.get(k, settings[k]) for k in applied.DRIVE_KEYS}
    self.baseline = bradley.profile_baseline(self.profile)
    self.settings_confirmed = bool(used)

  def current_route(self) -> str | None:
    try:
      value = self.params.get("CurrentRoute")
      if isinstance(value, bytes):
        value = value.decode()
      return value or None
    except Exception:
      return None

  def live(self) -> dict:
    s = self.watch.summary
    recent = [e.as_dict() for e in self.watch.events[-6:]]
    return {"mono": time.monotonic(), "profile": self.profile, "counts": dict(s.counts), "curves": s.curves,
            "clean_curves": s.clean_curves, "clean_pct": s.clean_pct, "limited_pct": s.limited_pct,
            "steer_s": round(s.steer_s, 1), "recent": recent, "last_event_mono": self.last_event_mono}

  def sidecar(self) -> dict:
    return {"version": VERSION, "route": self.route, "profile": self.profile, "settings": self.settings,
            "baseline": self.baseline, "started": self.started_wall, "updated": time.time(),  # noqa: TID251 wall-clock
            "first_log_mono_ns": self.first_mono_ns, "engaged_s": round(self.engaged_s, 1),
            "learned_start": self.learned_start, "learned_end": self.learned_now,
            "summary": self.watch.summary.as_dict(), "events": [e.as_dict() for e in self.watch.events]}

  def write_sidecar(self) -> None:
    route = self.current_route()
    if route is None:
      return
    directory = sidecar_dir()
    if self.written_route is not None and self.written_route != route:
      try:  # written under the previous drive's name before loggerd published this one
        os.unlink(os.path.join(directory, self.written_route + ".json"))
      except OSError:
        pass
    self.route = route
    _write_json(os.path.join(directory, route + ".json"), self.sidecar())
    if self.written_route != route:
      _prune(directory)
    self.written_route = route


def main() -> None:
  import openpilot.cereal.messaging as messaging
  from openpilot.common.params import Params
  try:
    os.nice(5)
  except OSError:
    pass
  params = Params()
  sm = messaging.SubMaster(["controlsState", "carState", "carControl", "carOutput", "lateralDelay",
                            "lateralTorqueParameters", "vehicleParameters"], poll="controlsState")
  drive = Drive(params)
  stop = {"now": False}

  def handle(*_):
    stop["now"] = True
  for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, handle)

  last_live = last_sidecar = 0.0
  while not stop["now"]:
    sm.update(100)
    if sm.updated["controlsState"]:
      ctl = sm["controlsState"]
      mono_ns = sm.logMonoTime["controlsState"]
      if drive.first_mono_ns is None:
        drive.first_mono_ns = mono_ns
      lat = ctl.lateralControlState
      active, request, actual = False, 0.0, 0.0
      if lat.which() == "torqueState":
        ts = lat.torqueState
        active, request, actual = bool(ts.active), float(ts.desiredLateralAccel), float(ts.actualLateralAccel)
      cs, cc, co = sm["carState"], sm["carControl"], sm["carOutput"]
      if active:
        drive.engaged_s += 0.01
      events = drive.watch.update(active, float(cs.vEgo), request, actual, bool(cs.steeringPressed),
                                  float(cc.actuators.torque), float(co.actuatorsOutput.torque), mono_ns)
      if events:
        drive.last_event_mono = time.monotonic()
        for event in events:
          cloudlog.info(f"bradley steerwatch: {event.kind} at {event.speed:.1f} m/s, peak {event.peak:.2f}")

    now = time.monotonic()
    if now - last_live >= LIVE_PERIOD:
      last_live = now
      drive.refresh_settings()
      from opendbc.car.mazda import bradley
      drive.learned_now = learned_snapshot(sm, torque_applied=bradley.learned_torque_applied(
        {bradley.LATERAL_PROFILE: drive.profile, **drive.settings}) if drive.settings else True)
      if not drive.learned_start and drive.learned_now:
        drive.learned_start = dict(drive.learned_now)
      try:
        _write_json(SHM_PATH, drive.live())
      except OSError:
        cloudlog.exception("bradley steerwatch: live write failed")
    if now - last_sidecar >= SIDECAR_PERIOD and drive.watch.summary.steer_s + drive.engaged_s > 0 and drive.profile:
      last_sidecar = now
      try:
        drive.write_sidecar()
      except OSError:
        cloudlog.exception("bradley steerwatch: sidecar write failed")

  try:
    drive.watch._flush_curves(force=True)
    drive.refresh_settings(final=True)
    drive.learned_now = learned_snapshot(sm) or drive.learned_now
    if drive.engaged_s > 0 or any(drive.watch.summary.counts[k] for k in KINDS):
      drive.write_sidecar()
  except Exception:
    cloudlog.exception("bradley steerwatch: final write failed")


if __name__ == "__main__":
  main()
