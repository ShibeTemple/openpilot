"""Reading qlogs and rlogs with the vendored cereal schema.

parse_segment() makes the drive page's data from one segment's log (the qlog: 10 Hz, small): stats, 2 Hz chart series,
engagement intervals, takeovers, alerts, bookmarks, the GPS track, the learners' last values and the software version.
analysis() makes the Claude bundle's arrays with tools/bradley/extract_lateral.py (vendored), from the rlog when there is
one. steer_events() runs the device's steering watch (vendored steerwatch.py) on those arrays, for drives recorded before
the device kept its own steering-watch file.
"""
import bz2
import contextlib
import math
import mmap
import os
import shutil
import tempfile
import threading

from bradley_connect.vendor import extract_lateral
from bradley_connect.vendor.steerwatch import SteerWatch

SCHEMA_DIR = os.path.join(os.path.dirname(__file__), "vendor", "schema")
SERIES_PERIOD = 0.5  # s between chart samples
MOVING = 1.0  # m/s
_schema = {"log": None}
TMP_DIR = {"path": None}  # the worker points this at <data>/tmp, on the data volume
_lock = threading.Lock()


def schema():
  with _lock:
    if _schema["log"] is None:
      import capnp
      # a parser of its own: another copy of the cereal schema in the same process (tests) would clash in the shared one
      _schema["log"] = capnp.SchemaParser().load(os.path.join(SCHEMA_DIR, "log.capnp"), imports=[SCHEMA_DIR])
    return _schema["log"]


def read_bytes(path: str) -> bytes:
  from pathlib import Path
  return extract_lateral.read_bytes(Path(path))


@contextlib.contextmanager
def opened(path: str):
  """A log's decompressed bytes, as a read-only memory map.

  A one-minute rlog is 100-150 MB decompressed. Holding that in the worker's own memory would put it near the
  container's 512 MB limit. Here the log is decompressed, a piece at a time, into an unlinked temporary file on the data
  volume and mapped. The mapped pages are clean page cache, which the kernel drops under memory pressure instead of
  killing the process. capnp reads the map in place.
  """
  with open(path, "rb") as src:
    head = src.read(4)
    src.seek(0)
    compressed = path.endswith((".zst", ".bz2")) or head == b"\x28\xb5\x2f\xfd" or head[:3] == b"BZh"
    if not compressed:
      with mmap.mmap(src.fileno(), 0, access=mmap.ACCESS_READ) as view:
        yield view
      return
    tmp_dir = TMP_DIR["path"]
    if tmp_dir:
      os.makedirs(tmp_dir, exist_ok=True)
    with tempfile.TemporaryFile(dir=tmp_dir) as out:
      if path.endswith(".bz2") or head[:3] == b"BZh":
        with bz2.open(src) as stream:
          shutil.copyfileobj(stream, out, 1 << 20)
      else:
        import zstandard
        zstandard.ZstdDecompressor().copy_stream(src, out, read_size=1 << 20, write_size=1 << 20)
      out.flush()
      if out.tell() == 0:
        yield b""
        return
      with mmap.mmap(out.fileno(), 0, access=mmap.ACCESS_READ) as view:
        yield view


def _events(raw: bytes):
  log = schema()
  for event in log.Event.read_multiple_bytes(raw, traversal_limit_in_words=2**63 - 1, nesting_limit=64):
    try:
      which = event.which()
    except Exception:
      continue  # a service this schema doesn't know
    yield which, event


def _f(value, digits=3):
  try:
    value = float(value)
  except (TypeError, ValueError):
    return None
  return round(value, digits) if math.isfinite(value) else None


class _Intervals:
  """[start, end] spans (s) while a flag is on."""

  def __init__(self):
    self.spans: list[list[float]] = []
    self.on = False

  def update(self, t: float, value: bool) -> None:
    if value and not self.on:
      self.spans.append([round(t, 2), round(t, 2)])
    if value:
      self.spans[-1][1] = round(t, 2)
    self.on = value


def parse_segment(path: str) -> dict:
  with opened(path) as raw:
    return _parse_segment(raw, path)


# 2: a segment's t0 is its own first message, not the drive's initData
# 3: its wall time comes from GPS when there is a fix, else the last clock sample, and says which (wall_source). A comma
#    starts with its clock restored from before it was off and corrects it later; a drive that started before then was
#    dated by the stale time (the same "12:36 am" on several drives).
PARSE_VERSION = 3
WALL_SOURCES = {"gps": 3, "clock": 2, "init": 1}  # most trustworthy first: satellites, a clock seen later, the start
MIN_WALL_S = 1_500_000_000  # a clock set at all (after 2017)


def _parse_segment(raw, path: str) -> dict:
  out: dict = {"v": PARSE_VERSION, "source": os.path.basename(path), "t0": None, "t1": None, "wall": None,
               "wall_source": None, "init": {},
               "fingerprint": "", "series": {k: [] for k in ("t", "v", "des", "act", "angle", "cmd", "out")},
               "engaged": [], "lat": [], "overrides": [], "bookmarks": [], "alerts": [], "gps": [], "learned": {}}
  stats = {"duration": 0.0, "distance": 0.0, "moving_s": 0.0, "engaged_s": 0.0, "engaged_moving_s": 0.0, "lat_s": 0.0,
           "lat_moving_s": 0.0, "speed_max": 0.0, "overrides": 0}
  engaged, lat = _Intervals(), _Intervals()
  t0 = None
  wall_init = wall_clock = wall_gps = None  # (unix seconds, logMonoTime) pairs
  last_cs_t = None
  enabled = lat_active = pressed = False
  speed = 0.0
  des = act = angle = cmd = sent = None
  next_sample = 0.0
  last_alert = ("", "")
  last_gps_t = -10.0
  mono = 0
  for which, event in _events(raw):
    mono = event.logMonoTime
    # loggerd writes the drive's one initData (stamped when the drive started) at the head of every segment: the
    # segment starts at its first other message
    if t0 is None and which != "initData":
      t0 = mono
    t = (mono - t0) * 1e-9 if t0 is not None else 0.0
    if which == "carState":
      cs = event.carState
      speed = float(cs.vEgo)
      angle = float(cs.steeringAngleDeg)
      if last_cs_t is not None:
        dt = min(max(t - last_cs_t, 0.0), 1.0)
        stats["distance"] += speed * dt
        moving = speed > MOVING
        stats["moving_s"] += dt if moving else 0.0
        stats["engaged_s"] += dt if enabled else 0.0
        stats["engaged_moving_s"] += dt if enabled and moving else 0.0
        stats["lat_s"] += dt if lat_active else 0.0
        stats["lat_moving_s"] += dt if lat_active and moving else 0.0
      last_cs_t = t
      stats["speed_max"] = max(stats["speed_max"], speed)
      now_pressed = bool(cs.steeringPressed)
      if now_pressed and not pressed and lat_active:
        out["overrides"].append(round(t, 2))
        stats["overrides"] += 1
      pressed = now_pressed
      if t >= next_sample:
        s = out["series"]
        s["t"].append(round(t, 2))
        s["v"].append(_f(speed, 2))
        s["des"].append(_f(des))
        s["act"].append(_f(act))
        s["angle"].append(_f(angle, 1))
        s["cmd"].append(_f(cmd))
        s["out"].append(_f(sent))
        next_sample = t + SERIES_PERIOD
    elif which == "selfdriveState":
      sd = event.selfdriveState
      enabled = bool(sd.enabled)
      engaged.update(t, enabled)
      alert = (str(sd.alertText1), str(sd.alertText2))
      if alert != last_alert and alert[0]:
        out["alerts"].append({"t": round(t, 2), "text": alert[0], "text2": alert[1], "status": str(sd.alertStatus)})
      last_alert = alert
    elif which == "carControl":
      cc = event.carControl
      lat_active = bool(cc.latActive)
      lat.update(t, lat_active)
      cmd = float(cc.actuators.torque)
    elif which == "carOutput":
      sent = float(event.carOutput.actuatorsOutput.torque)
    elif which == "controlsState":
      lat_state = event.controlsState.lateralControlState
      try:
        if lat_state.which() == "torqueState":
          des, act = float(lat_state.torqueState.desiredLateralAccel), float(lat_state.torqueState.actualLateralAccel)
      except Exception:
        pass
    elif which in ("userBookmark", "bookmarkButton"):
      out["bookmarks"].append(round(t, 2))
    elif which in ("gpsLocationExternal", "gpsLocation"):
      g = getattr(event, which)
      try:
        fix = bool(g.hasFix) if hasattr(g, "hasFix") else bool(g.flags & 1)
      except Exception:
        fix = False
      lat_deg, lon_deg = float(g.latitude), float(g.longitude)
      if fix and wall_gps is None and int(g.unixTimestampMillis) > MIN_WALL_S * 1000:
        wall_gps = (int(g.unixTimestampMillis) * 1e-3, mono)
      if fix and t - last_gps_t >= 1.0 and (lat_deg or lon_deg) and abs(lat_deg) <= 90 and abs(lon_deg) <= 180:
        out["gps"].append([round(t, 1), round(lat_deg, 6), round(lon_deg, 6)])
        last_gps_t = t
    elif which == "lateralDelay":
      d = event.lateralDelay
      out["learned"].update(delay=_f(d.lateralDelay, 4), delay_status=str(d.status))
    elif which == "lateralTorqueParameters":
      p = event.lateralTorqueParameters
      out["learned"].update(friction=_f(p.frictionCoefficientFiltered, 4), laf=_f(p.latAccelFactorFiltered, 4),
                            torque_live=bool(p.useParams), torque_valid=bool(p.valid))
    elif which == "vehicleParameters":
      out["learned"]["steer_ratio"] = _f(event.vehicleParameters.steerRatio, 3)
    elif which == "initData":
      i = event.initData
      out["init"] = {"version": str(i.version), "branch": str(i.gitBranch), "commit": str(i.gitCommit),
                     "dirty": bool(i.dirty)}
      if i.wallTimeNanos > MIN_WALL_S * 10**9:
        wall_init = (i.wallTimeNanos * 1e-9, mono)
    elif which == "clocks":
      wall = event.clocks.wallTimeNanos
      if wall > MIN_WALL_S * 10**9:
        wall_clock = (wall * 1e-9, mono)  # the last one wins: a corrected clock only gets more right
    elif which == "carParams" and not out["fingerprint"]:
      out["fingerprint"] = str(event.carParams.carFingerprint)
  if t0 is None:
    raise ValueError("empty log")
  out["t0"], out["t1"] = t0, mono
  stats["duration"] = round((mono - t0) * 1e-9, 2)
  for source, anchor in (("gps", wall_gps), ("clock", wall_clock), ("init", wall_init)):
    if anchor is not None:
      out["wall"], out["wall_source"] = round(anchor[0] - (anchor[1] - t0) * 1e-9, 3), source
      break
  out["engaged"], out["lat"] = engaged.spans, lat.spans
  out["stats"] = {k: (round(v, 2) if isinstance(v, float) else v) for k, v in stats.items()}
  return out


def analysis(path: str) -> tuple[dict, dict, dict]:
  """extract_lateral's arrays and metadata for one segment log, and its one-line summary."""
  with opened(path) as raw:
    arrays, meta = extract_lateral.extract(schema(), raw)
  meta["source"] = os.path.basename(path)
  try:
    summary = extract_lateral.summarize(arrays, meta)
  except Exception as e:  # a summary is a convenience; the arrays are what matter
    summary = {"error": repr(e)}
  return arrays, meta, summary


def steer_events(arrays: dict, dt: float) -> dict:
  """Run the device's steering watch over a segment's arrays (dt 0.01 for an rlog, 0.1 for a qlog)."""
  import numpy as np
  ct = arrays.get("ctl.t")
  if ct is None or len(ct) < 10 or "ctl.desiredLatAccel" not in arrays:
    return {"summary": None, "events": []}

  def at(key):
    times, values = arrays.get(key.split(".")[0] + ".t"), arrays.get(key)
    if times is None or values is None or len(times) < 2:
      return np.zeros(len(ct))
    return np.interp(ct, times, values.astype(np.float64))

  speed, pressed, cmd, sent = at("cs.vEgo"), at("cs.pressed") > 0.5, at("cc.torque"), at("co.torque")
  active = arrays.get("ctl.active", np.zeros(len(ct))).astype(bool)
  des, act = arrays["ctl.desiredLatAccel"].astype(np.float64), arrays["ctl.actualLatAccel"].astype(np.float64)
  watch = SteerWatch(dt=dt)
  for k in range(len(ct)):
    watch.update(bool(active[k]), float(speed[k]), float(des[k]), float(act[k]), bool(pressed[k]), float(cmd[k]),
                 float(sent[k]), int(ct[k] * 1e9))
  watch._flush_curves(force=True)
  return {"summary": watch.summary.as_dict(), "events": [e.as_dict() for e in watch.events]}
