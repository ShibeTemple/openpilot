"""Zip downloads, streamed as they are made (nothing is built in memory or on disk first).

  claude  analysis-ready and small: per segment, extract_lateral's arrays (.npz) and metadata (.json) from the rlog (the
          qlog until the rlog arrives), summary.jsonl, each drive's totals, tune, learned values and steering-watch
          events, the learned-value history, and a README that explains it all. No GPS and no video.
          light=True keeps every 10th sample of the 100 Hz arrays (10x smaller), for chat uploads.
  logs    the raw qlogs and rlogs, plus the steering-watch files: what tools/bradley/extract_lateral.py reads
  full    logs plus the small road video (qcamera.ts) of each segment
"""
import io
import json
import os
import threading
import time
import zipfile

import numpy as np

from bradley_connect import db
from bradley_connect.store import QLOGS, RLOGS, Paths

KINDS = ("claude", "logs", "full")
CHUNK = 1 << 20
_heavy = threading.Semaphore(1)  # one bundle that parses logs at a time keeps memory flat
PROFILE_LABELS = {"27jwong": "27jwong", "moretore": "MoreTore", "frogpilot": "FrogPilot",
                  "advanced_frogpilot": "Adv. FP", "claude": "Claude", "openpilot10": "OP 1.0", "scarab": "Scarab"}


class _Sink(io.RawIOBase):
  """A write-only stream that hands each written piece to the response."""

  def __init__(self):
    self.parts: list[bytes] = []
    self.pos = 0

  def writable(self) -> bool:
    return True

  def write(self, b) -> int:
    self.parts.append(bytes(b))
    self.pos += len(b)
    return len(b)

  def tell(self) -> int:
    return self.pos

  def drain(self):
    parts, self.parts = self.parts, []
    yield from parts


def _info(name: str, compress: bool, size: int | None = None) -> zipfile.ZipInfo:
  info = zipfile.ZipInfo(name, date_time=time.localtime()[:6])
  info.compress_type = zipfile.ZIP_DEFLATED if compress else zipfile.ZIP_STORED
  info.external_attr = 0o644 << 16
  if size is not None:
    info.file_size = size
  return info


def stream_zip(entries):
  """entries yields (name, bytes) or (name, path). Yields the zip's bytes."""
  sink = _Sink()
  with zipfile.ZipFile(sink, "w", allowZip64=True) as zf:
    for name, source in entries:
      if isinstance(source, (bytes, bytearray)):
        zf.writestr(_info(name, True), bytes(source))
      else:
        size = os.path.getsize(source)
        compress = source.endswith((".json", ".jsonl", ".txt", ".md", ".csv")) or os.path.basename(source) in ("qlog", "rlog")
        with open(source, "rb") as src, zf.open(_info(name, compress, size), "w", force_zip64=size > 2**31) as dst:
          while chunk := src.read(CHUNK):
            dst.write(chunk)
            yield from sink.drain()
      yield from sink.drain()
  yield from sink.drain()


def _route_dict(r) -> dict:
  return {k: r[k] for k in r.keys()}


def _drive_record(r) -> dict:
  d = _route_dict(r)
  for key in ("settings", "steer", "learned"):
    d[key] = db.loads(d.get(key), None)
  moving = d.get("moving_s") or 0
  d["engaged_pct"] = round(100 * (d.get("engaged_s") or 0) / moving, 1) if moving else None
  d["steering_pct"] = round(100 * (d.get("lat_s") or 0) / moving, 1) if moving else None
  d["profile_label"] = PROFILE_LABELS.get(d.get("profile") or "", d.get("profile"))
  return d


def _segments(paths: Paths, route) -> list[int]:
  root = paths.raw(route["device_id"], route["name"])
  try:
    return sorted(int(e) for e in os.listdir(root) if e.isdigit())
  except OSError:
    return []


def _light(path: str) -> bytes:
  with np.load(path) as z:
    arrays = {k: z[k] for k in z.files}
  out = {}
  for key, values in arrays.items():
    prefix = key.split(".")[0]
    times = arrays.get(prefix + ".t")
    if times is not None and len(times) > 2 and np.median(np.diff(times)) < 0.02:  # 100 Hz services: every 10th sample
      out[key] = values[::10]
    else:
      out[key] = values
  buf = io.BytesIO()
  np.savez_compressed(buf, **out)
  return buf.getvalue()


def _analysis_files(paths: Paths, route, idx: int, light: bool):
  """The segment's cached analysis (rlog preferred), made now if the worker has not got to it yet."""
  seg_dir = paths.derived(route["device_id"], route["name"], "seg")
  for kind in ("rlog", "qlog"):
    npz, meta = os.path.join(seg_dir, f"{idx}.{kind}.npz"), os.path.join(seg_dir, f"{idx}.{kind}.json")
    if os.path.isfile(npz) and os.path.isfile(meta):
      with open(meta) as f:
        info = json.load(f)
      return (_light(npz) if light and kind == "rlog" else npz), info, kind
  raw_dir = paths.raw(route["device_id"], route["name"], idx)
  for names, kind in ((RLOGS, "rlog"), (QLOGS, "qlog")):
    for name in names:
      path = os.path.join(raw_dir, name)
      if os.path.isfile(path):
        from bradley_connect import logs
        with _heavy:
          arrays, meta, summary = logs.analysis(path)
        if light and kind == "rlog":
          arrays = {k: (v[::10] if len(v) > 1000 else v) for k, v in arrays.items()}
        buf = io.BytesIO()
        np.savez_compressed(buf, **arrays)
        return buf.getvalue(), {"meta": meta, "summary": summary}, kind
  return None, None, None


README = """# Bradley Connect: drive data for Claude

Made {made} by {server} from {count} drive(s), {segments} one-minute segment(s){light_note}.

## Files
- `drives.json`: one entry per drive. `name` is the route (`<counter>--<id>`); `start_wall` is unix time; `duration`,
  `moving_s`, `engaged_s` (engaged while moving), `lat_s` (openpilot steering while moving) are seconds; `distance` is
  metres; `speed_max` is m/s. `profile` is Bradley's Lateral Tune and `settings` the Bradley menu settings the drive used
  (from the device; empty for drives recorded before the device kept them). `learned.start` / `learned.end` are the
  learners' values at the start and end of the drive (lagd delay in s, torqued friction and lateral-accel factor, steer
  ratio) and `learned.baseline` the tune's offline values (delay before lagd's +0.2 s). `steer.summary` counts the
  steering corrections (see below) and `steer.source` says who counted them: `device` (100 Hz, on the comma), `rlog`
  (100 Hz, on the server) or `qlog` (10 Hz estimate).
- `segments/<route>--<n>.npz` + `.json`: per segment, the arrays and metadata from `tools/bradley/extract_lateral.py`
  (load with `numpy.load`). Keys are `<service>.<field>`, each service with its own `<service>.t` (seconds, log
  monotonic time): `cs` carState, `cc` carControl, `co` carOutput, `ctl` controlsState torque controller, `model`
  modelV2, `delay` lateralDelay, `params` vehicleParameters (liveParameters), `torqued` lateralTorqueParameters, `sd`
  selfdriveState, `motion` deviceMotion, `plan` longitudinalPlan (aTarget, shouldStop, hasLead, source, fcw,
  allowThrottle), `lead` radarState.leadOne (present, dRel, vLead, aLead, yRel, radar, prob). Speed control is in `cs`
  (vEgo, aEgo, cruiseSpeed, cruiseStandstill), `cc` (accel, longState, resume, cancel), `co.accel`, `ctl.forceDecel`
  and `model` (accel, shouldStop). `meta.version` is the extract_lateral version (2 has the speed-control fields; a
  segment still at 1 is waiting for the server's backfill). The `.json` has `meta` (car params, software version, onroad events, alerts)
  and `summary` (the one-line summary). `source` in drives.json says whether a segment came from the rlog (100 Hz) or
  the qlog (10 Hz).{light_detail}
- `summary.jsonl`: extract_lateral's summary of every segment, one JSON object per line.
- `steering/<route>.json`: the steering watch for each drive. Events: `late` (behind the request in a curve: turning in
  late), `overshoot` (turning more than asked), `sharp` (a sudden correction the plan didn't ask for), `override` (the
  driver took the wheel); `t` is seconds from the drive's start, `peak` the worst error (m/s²) or jerk gap (m/s³).
  Thresholds are in `openpilot/starpilot/bradley/steerwatch.py`.
- `learned_history.json`: every change of each tune's learned values the device reported, oldest first.

Nothing here has GPS positions or video.
"""


def claude_entries(paths: Paths, routes, light: bool = False, server: str = "Bradley Connect"):
  drives, total_segments = [], 0
  for r in routes:
    record = _drive_record(r)
    record["segment_files"] = []
    drives.append((r, record))
    total_segments += len(_segments(paths, r))
  summary_lines: list[str] = []
  for r, record in drives:
    for idx in _segments(paths, r):
      data, info, kind = _analysis_files(paths, r, idx, light)
      if data is None:
        continue
      name = f"{r['name']}--{idx}"
      record["segment_files"].append({"segment": name, "source": kind})
      yield f"segments/{name}.npz", data
      yield f"segments/{name}.json", json.dumps(info, indent=1, default=str).encode()
      summary = dict(info.get("summary") or {})
      summary.update(segment=name, source=kind)
      summary_lines.append(json.dumps(summary, default=str, separators=(",", ":")))
    timeline = paths.derived(r["device_id"], r["name"], "timeline.json")
    steer_events = []
    try:
      with open(timeline) as f:
        steer_events = json.load(f).get("steer", [])
    except (OSError, ValueError):
      pass
    yield f"steering/{r['name']}.json", json.dumps({"summary": record.get("steer"), "events": steer_events},
                                                   indent=1, default=str).encode()
  yield "drives.json", json.dumps([record for _, record in drives], indent=1, default=str).encode()
  yield "summary.jsonl", ("\n".join(summary_lines) + "\n").encode()
  device_ids = sorted({r["device_id"] for r in routes})
  history = []
  for device_id in device_ids:
    for row in db.q("SELECT t, profile, data FROM learned WHERE device_id=? ORDER BY t", device_id):
      history.append({"t": row["t"], "profile": row["profile"], **(db.loads(row["data"], {}) or {})})
  yield "learned_history.json", json.dumps(history, indent=1, default=str).encode()
  readme = README.format(
    made=time.strftime("%Y-%m-%d %H:%M %Z"), server=server, count=len(drives), segments=total_segments,
    light_note=" (light: 100 Hz arrays thinned to 10 Hz)" if light else "",
    light_detail=" In a light bundle the 100 Hz services keep every 10th sample." if light else "")
  yield "README.md", readme.encode()


def raw_entries(paths: Paths, routes, video: bool):
  for r in routes:
    for idx in _segments(paths, r):
      folder = paths.raw(r["device_id"], r["name"], idx)
      names = list(QLOGS) + list(RLOGS) + (["qcamera.ts"] if video else [])
      for name in names:
        path = os.path.join(folder, name)
        if os.path.isfile(path):
          yield f"{r['name']}--{idx}/{name}", path
    sidecar = paths.sidecar(r["device_id"], r["name"])
    if os.path.isfile(sidecar):
      yield f"steering/{r['name']}.json", sidecar


def estimate_size(paths: Paths, routes, kind: str) -> int:
  total = 0
  for r in routes:
    for idx in _segments(paths, r):
      folder = paths.raw(r["device_id"], r["name"], idx)
      if kind == "claude":
        seg_dir = paths.derived(r["device_id"], r["name"], "seg")
        for k in ("rlog", "qlog"):
          path = os.path.join(seg_dir, f"{idx}.{k}.npz")
          if os.path.isfile(path):
            total += os.path.getsize(path)
            break
      else:
        for name in list(QLOGS) + list(RLOGS) + (["qcamera.ts"] if kind == "full" else []):
          path = os.path.join(folder, name)
          if os.path.isfile(path):
            total += os.path.getsize(path)
  return total
