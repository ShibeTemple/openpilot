"""Background jobs, in their own process so a long log never slows the web app. One job at a time keeps memory flat.

  qlog   a segment's qlog arrived: stats, chart series and events (seg/<n>.json), analysis arrays until the rlog comes
  rlog   a segment's rlog arrived: full-rate analysis arrays for the Claude bundle (and the steering watch, if the device
         sent no steering-watch file for the drive)
  qcam   a small video arrived: the segment's thumbnail; the drive's video is rebuilt a minute after the last one
  video  join the small videos into video.mp4, and the hover-scrub sprite
  hd     join the full-resolution videos into hd.mp4
  route  add the segments up into the drive: totals, timeline.json, poster
  reanalyze  rebuild one segment's analysis arrays after extract_lateral gained fields (the backfill: see schedule_backfill)
  reparse    parse one segment's log again after the parser changed, then rebuild the drive (also a backfill)
The process restarts itself when its memory grows past BC_WORKER_RSS_MB (default 300), between jobs.
"""
# ruff: noqa: TID251  (the server stores wall-clock times)
import json
import os
import signal
import sys
import time
import traceback

import numpy as np

from bradley_connect import db, logs, media
from bradley_connect.store import QLOGS, RLOGS, Paths, first_present

GPS_POINTS = 800
SERIES_POINTS = 9000  # 75 min at 2 Hz before thinning
_paths: dict = {"value": None}


def paths() -> Paths:
  return _paths["value"]


def _route(route_id: int):
  row = db.one("SELECT * FROM routes WHERE id=?", route_id)
  if row is None:
    raise LookupError(f"no drive {route_id}")
  return row


def _write_json(path: str, value) -> None:
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    json.dump(value, f, separators=(",", ":"), default=str)
  os.replace(tmp, path)


def _read_json(path: str, default=None):
  try:
    with open(path) as f:
      return json.load(f)
  except (OSError, ValueError):
    return default


def _save_analysis(route, idx: int, kind: str, arrays: dict, meta: dict, summary: dict) -> None:
  base = paths().derived(route["device_id"], route["name"], "seg")
  os.makedirs(base, exist_ok=True)
  tmp = os.path.join(base, f"{idx}.{kind}.tmp.npz")
  np.savez_compressed(tmp, **arrays)
  os.replace(tmp, os.path.join(base, f"{idx}.{kind}.npz"))
  _write_json(os.path.join(base, f"{idx}.{kind}.json"), {"meta": meta, "summary": summary})


def _has_sidecar(route) -> bool:
  return os.path.isfile(paths().sidecar(route["device_id"], route["name"]))


# ---- jobs ----------------------------------------------------------------------------------------------------------------
def job_qlog(key: str) -> None:
  route_id, idx = (int(x) for x in key.split(":"))
  route = _route(route_id)
  log = first_present(paths().raw(route["device_id"], route["name"], idx), QLOGS)
  if log is None:
    return
  seg = logs.parse_segment(log)
  _write_json(paths().derived(route["device_id"], route["name"], "seg", f"{idx}.json"), seg)
  db.run("UPDATE segments SET parsed=?, wall=?, t0=?, duration=? WHERE route_id=? AND idx=?", time.time(), seg["wall"],
         seg["t0"], seg["stats"]["duration"], route_id, idx)
  seg_dir = paths().derived(route["device_id"], route["name"], "seg")
  if not os.path.isfile(os.path.join(seg_dir, f"{idx}.rlog.npz")):
    arrays, meta, summary = logs.analysis(log)
    _save_analysis(route, idx, "qlog", arrays, meta, summary)
    if not os.path.isfile(os.path.join(seg_dir, f"{idx}.steer.json")) or \
       (_read_json(os.path.join(seg_dir, f"{idx}.steer.json"), {}) or {}).get("source") == "qlog":
      steer = logs.steer_events(arrays, dt=0.1)
      _write_json(os.path.join(seg_dir, f"{idx}.steer.json"), {"source": "qlog", **steer})
  db.enqueue("route", str(route_id), delay=3.0, max_wait=60.0)


def job_rlog(key: str) -> None:
  route_id, idx = (int(x) for x in key.split(":"))
  route = _route(route_id)
  log = first_present(paths().raw(route["device_id"], route["name"], idx), RLOGS)
  if log is None:
    return
  arrays, meta, summary = logs.analysis(log)
  _save_analysis(route, idx, "rlog", arrays, meta, summary)
  seg_dir = paths().derived(route["device_id"], route["name"], "seg")
  for stale in (f"{idx}.qlog.npz", f"{idx}.qlog.json"):
    try:
      os.unlink(os.path.join(seg_dir, stale))
    except OSError:
      pass
  steer = logs.steer_events(arrays, dt=0.01)
  _write_json(os.path.join(seg_dir, f"{idx}.steer.json"), {"source": "rlog", **steer})
  del arrays
  if not os.path.isfile(os.path.join(seg_dir, f"{idx}.json")):  # no qlog: the drive page comes from the rlog
    seg = logs.parse_segment(log)
    _write_json(os.path.join(seg_dir, f"{idx}.json"), seg)
    db.run("UPDATE segments SET parsed=?, wall=?, t0=?, duration=? WHERE route_id=? AND idx=?", time.time(), seg["wall"],
           seg["t0"], seg["stats"]["duration"], route_id, idx)
  db.enqueue("route", str(route_id), delay=3.0, max_wait=60.0)


def job_qcam(key: str) -> None:
  route_id, idx = (int(x) for x in key.split(":"))
  route = _route(route_id)
  src = paths().raw(route["device_id"], route["name"], idx, "qcamera.ts")
  if not os.path.isfile(src):
    return
  media.thumbnail(src, paths().derived(route["device_id"], route["name"], "thumbs", f"{idx}.jpg"))
  db.enqueue("route", str(route_id), delay=3.0, max_wait=60.0)
  db.enqueue("video", str(route_id), delay=60.0, max_wait=600.0)


def _segments_with(route, name: str) -> list[tuple[int, str]]:
  root = paths().raw(route["device_id"], route["name"])
  out = []
  try:
    for entry in os.listdir(root):
      if entry.isdigit() and os.path.isfile(os.path.join(root, entry, name)):
        out.append((int(entry), os.path.join(root, entry, name)))
  except OSError:
    pass
  return sorted(out)


def _route_offsets(route) -> dict[int, float]:
  """Each segment's start (s) from the drive's start, from the logs; a minute per segment where a log is missing."""
  rows = db.q("SELECT idx, t0 FROM segments WHERE route_id=? AND t0 IS NOT NULL ORDER BY idx", route["id"])
  if not rows:
    return {}
  base_idx, base_t0 = rows[0]["idx"], rows[0]["t0"]
  start = base_t0 - base_idx * 60 * 10**9
  offsets = {r["idx"]: round((r["t0"] - start) * 1e-9, 3) for r in rows}
  if len(offsets) > 1 and len(set(offsets.values())) == 1:  # parsed before 1.2.2: every t0 was the drive's start
    return {}
  return offsets


def _refresh_video_maps(route) -> None:
  """Put the segments' current drive offsets into video.json / hd.json (the videos themselves don't change)."""
  for kind in ("video", "hd"):
    path = paths().derived(route["device_id"], route["name"], f"{kind}.json")
    info = _read_json(path)
    if not info or not info.get("map"):
      continue
    fresh = _video_map(route, [row[:3] for row in info["map"]])
    if fresh != info["map"]:
      _write_json(path, {**info, "map": fresh})


def _video_map(route, parts: list[list[float]]) -> list[list[float]]:
  offsets = _route_offsets(route)
  return [[idx, start, length, offsets.get(idx, idx * 60.0)] for idx, start, length in parts]


def job_video(key: str) -> None:
  route = _route(int(key))
  parts = _segments_with(route, "qcamera.ts")
  if not parts:
    return
  dst = paths().derived(route["device_id"], route["name"], "video.mp4")
  mapping = media.concat(parts, dst)
  _write_json(paths().derived(route["device_id"], route["name"], "video.json"), {"map": _video_map(route, mapping)})
  thumbs_dir = paths().derived(route["device_id"], route["name"], "thumbs")
  frames = [os.path.join(thumbs_dir, f"{idx}.jpg") for idx, _ in parts if os.path.isfile(os.path.join(thumbs_dir, f"{idx}.jpg"))]
  count = 0
  if frames:
    try:
      count = media.sprite(frames, paths().derived(route["device_id"], route["name"], "sprite.jpg"))
    except RuntimeError:
      traceback.print_exc()
  total = sum(m[2] for m in mapping)
  db.run("UPDATE routes SET video=?, sprite=? WHERE id=?", total, count, route["id"])


def job_hd(key: str) -> None:
  route = _route(int(key))
  parts = _segments_with(route, "fcamera.hevc")
  if not parts:
    return
  dst = paths().derived(route["device_id"], route["name"], "hd.mp4")
  mapping = media.concat(parts, dst, raw_hevc=True)
  _write_json(paths().derived(route["device_id"], route["name"], "hd.json"), {"map": _video_map(route, mapping)})
  db.run("UPDATE routes SET hd=? WHERE id=?", sum(m[2] for m in mapping), route["id"])


def _merge_spans(spans: list[list[float]], gap: float = 0.6) -> list[list[float]]:
  out: list[list[float]] = []
  for start, end in sorted(spans):
    if out and start - out[-1][1] <= gap:
      out[-1][1] = max(out[-1][1], end)
    else:
      out.append([start, end])
  return out


def _thin(points: list, limit: int) -> list:
  if len(points) <= limit:
    return points
  step = len(points) / limit
  return [points[int(i * step)] for i in range(limit)]


def build_route(route_id: int) -> dict:
  """Add the parsed segments up into the drive's totals and timeline."""
  route = _route(route_id)
  seg_dir = paths().derived(route["device_id"], route["name"], "seg")
  segs = {}
  try:
    for entry in os.listdir(seg_dir):
      name, _, ext = entry.partition(".")
      if ext == "json" and name.isdigit():
        value = _read_json(os.path.join(seg_dir, entry))
        if value and value.get("t0") is not None:
          segs[int(name)] = value
  except OSError:
    pass
  sidecar = _read_json(paths().sidecar(route["device_id"], route["name"]), None) if _has_sidecar(route) else None

  offsets = _route_offsets(route)
  base_ns = None
  if segs:
    first = min(segs)
    base_ns = segs[first]["t0"] - int(offsets.get(first, first * 60.0) * 1e9)
  timeline = {"v": 1, "duration": 0.0, "series": {k: [] for k in ("t", "v", "des", "act", "angle", "cmd", "out")},
              "engaged": [], "lat": [], "overrides": [], "bookmarks": [], "alerts": [], "gps": [], "steer": [],
              "segments": []}
  totals = {"distance": 0.0, "moving_s": 0.0, "engaged_moving_s": 0.0, "lat_moving_s": 0.0, "speed_max": 0.0, "overrides": 0}
  init, fingerprint, learned_first, learned_last, wall = {}, "", None, None, None
  for idx in sorted(segs):
    seg = segs[idx]
    offset = (seg["t0"] - base_ns) * 1e-9
    end = (seg["t1"] - base_ns) * 1e-9
    timeline["duration"] = max(timeline["duration"], round(end, 2))
    timeline["segments"].append([idx, round(offset, 2), round(end, 2)])
    for k, values in seg["series"].items():
      if k == "t":
        timeline["series"]["t"].extend(round(t + offset, 2) for t in values)
      elif k in timeline["series"]:
        timeline["series"][k].extend(values)
    timeline["engaged"].extend([s + offset, e + offset] for s, e in seg["engaged"])
    timeline["lat"].extend([s + offset, e + offset] for s, e in seg["lat"])
    timeline["overrides"].extend(round(t + offset, 2) for t in seg["overrides"])
    timeline["bookmarks"].extend(round(t + offset, 2) for t in seg["bookmarks"])
    timeline["alerts"].extend({**a, "t": round(a["t"] + offset, 2)} for a in seg["alerts"])
    timeline["gps"].extend([round(t + offset, 1), lat, lon] for t, lat, lon in seg["gps"])
    for k in totals:
      value = seg["stats"].get(k, 0)
      totals[k] = max(totals[k], value) if k == "speed_max" else totals[k] + value
    if not init and seg.get("init"):
      init = seg["init"]
    fingerprint = fingerprint or seg.get("fingerprint", "")
    if seg.get("learned"):
      learned_first = learned_first or seg["learned"]
      learned_last = seg["learned"]
    if wall is None and seg.get("wall"):
      wall = seg["wall"] - offset
  timeline["engaged"] = [[round(s, 2), round(e, 2)] for s, e in _merge_spans(timeline["engaged"])]
  timeline["lat"] = [[round(s, 2), round(e, 2)] for s, e in _merge_spans(timeline["lat"])]
  timeline["gps"] = _thin(timeline["gps"], GPS_POINTS)
  if len(timeline["series"]["t"]) > SERIES_POINTS:
    keep = sorted(set(_thin(list(range(len(timeline["series"]["t"]))), SERIES_POINTS)))
    timeline["series"] = {k: [v[i] for i in keep] for k, v in timeline["series"].items()}

  # steering watch: the device's own file when there is one, else what the worker counted from the logs
  steer_summary, steer_source = None, None
  if sidecar is not None and base_ns is not None:
    for e in sidecar.get("events") or []:
      if e.get("mono_ns"):
        timeline["steer"].append({**e, "t": round((int(e["mono_ns"]) - base_ns) * 1e-9, 2)})
    steer_summary, steer_source = sidecar.get("summary"), "device"
  elif sidecar is not None:
    steer_summary, steer_source = sidecar.get("summary"), "device"
  else:
    merged = {"counts": {}, "curves": 0, "clean_curves": 0, "steer_s": 0.0, "limited_s": 0.0}
    sources = set()
    for idx in sorted(segs):
      steer = _read_json(os.path.join(seg_dir, f"{idx}.steer.json"))
      if not steer or not steer.get("summary"):
        continue
      sources.add(steer.get("source"))
      s = steer["summary"]
      for kind, n in (s.get("counts") or {}).items():
        merged["counts"][kind] = merged["counts"].get(kind, 0) + n
      for k in ("curves", "clean_curves", "steer_s", "limited_s"):
        merged[k] += s.get(k) or 0
      if base_ns is not None:
        for e in steer.get("events") or []:
          if e.get("mono_ns"):
            timeline["steer"].append({**e, "t": round((int(e["mono_ns"]) - base_ns) * 1e-9, 2)})
    if sources:
      steer_summary = merged
      steer_source = "rlog" if sources == {"rlog"} else "qlog"
  timeline["steer"].sort(key=lambda e: e["t"])

  thumbs_dir = paths().derived(route["device_id"], route["name"], "thumbs")
  thumbs = sorted(int(f[:-4]) for f in os.listdir(thumbs_dir) if f.endswith(".jpg") and f[:-4].isdigit()) \
    if os.path.isdir(thumbs_dir) else []
  poster = None
  if thumbs:
    target = (max(thumbs) + 1) * 0.3
    poster = min(thumbs, key=lambda i: abs(i - target))
  timeline["thumbs"] = thumbs
  _write_json(paths().derived(route["device_id"], route["name"], "timeline.json"), timeline)

  size = 0
  for row in db.q("SELECT have FROM segments WHERE route_id=?", route_id):
    size += sum((db.loads(row["have"], {}) or {}).values())
  learned = {"start": (sidecar or {}).get("learned_start") or learned_first,
             "end": (sidecar or {}).get("learned_end") or learned_last,
             "baseline": (sidecar or {}).get("baseline")}
  steer = {"summary": steer_summary, "source": steer_source}
  profile = (sidecar or {}).get("profile")
  settings = (sidecar or {}).get("settings")
  segments_count = max([route["segments"] or 0] + [i + 1 for i in segs])
  db.run("UPDATE routes SET start_wall=?, duration=?, distance=?, moving_s=?, engaged_s=?, lat_s=?, speed_max=?, overrides=?, " +
         "segments=?, profile=COALESCE(?, profile), settings=COALESCE(?, settings), version=?, branch=?, git_commit=?, " +
         "fingerprint=?, steer=?, learned=?, poster=?, bytes=?, bookmarks=?, updated=? WHERE id=?",
         wall, timeline["duration"], round(totals["distance"], 1), round(totals["moving_s"], 1),
         round(totals["engaged_moving_s"], 1), round(totals["lat_moving_s"], 1), round(totals["speed_max"], 2),
         int(totals["overrides"]), segments_count, profile, db.dumps(settings) if settings else None,
         init.get("version"), init.get("branch"), init.get("commit"), fingerprint, db.dumps(steer), db.dumps(learned),
         poster, size, len(timeline["bookmarks"]), time.time(), route_id)
  return timeline


def job_route(key: str) -> None:
  build_route(int(key))
  _refresh_video_maps(_route(int(key)))


def job_reparse(key: str) -> None:
  """Parse one segment's log again for its timing and drive-page data (seg/<n>.json, segments.t0/duration), from the
  qlog, or the rlog when there is no qlog, then rebuild the drive. The analysis arrays are left alone."""
  route_id, idx = (int(x) for x in key.split(":"))
  route = _route(route_id)
  raw = paths().raw(route["device_id"], route["name"], idx)
  log = first_present(raw, QLOGS) or first_present(raw, RLOGS)
  if log is None:
    return
  seg = logs.parse_segment(log)
  _write_json(paths().derived(route["device_id"], route["name"], "seg", f"{idx}.json"), seg)
  db.run("UPDATE segments SET parsed=?, wall=?, t0=?, duration=? WHERE route_id=? AND idx=?", time.time(), seg["wall"],
         seg["t0"], seg["stats"]["duration"], route_id, idx)
  db.enqueue("route", str(route_id), delay=3.0, max_wait=60.0)


def job_reanalyze(key: str) -> None:
  """Rebuild one segment's analysis arrays (seg/<n>.rlog.npz, or .qlog.npz when there is no rlog) with the current
  extract_lateral. Writes only those files, each through a temporary file, so the old arrays stay until the new ones
  are complete. The steering watch, charts and drive totals are left alone: they don't use the new fields."""
  route_id, idx = (int(x) for x in key.split(":"))
  route = _route(route_id)
  raw = paths().raw(route["device_id"], route["name"], idx)
  seg_dir = paths().derived(route["device_id"], route["name"], "seg")
  rlog = first_present(raw, RLOGS)
  if rlog is not None:
    arrays, meta, summary = logs.analysis(rlog)
    _save_analysis(route, idx, "rlog", arrays, meta, summary)
    return
  qlog = first_present(raw, QLOGS)
  if qlog is not None and not os.path.isfile(os.path.join(seg_dir, f"{idx}.rlog.npz")):
    arrays, meta, summary = logs.analysis(qlog)
    _save_analysis(route, idx, "qlog", arrays, meta, summary)


HANDLERS = {"qlog": job_qlog, "rlog": job_rlog, "qcam": job_qcam, "video": job_video, "hd": job_hd, "route": job_route,
            "reanalyze": job_reanalyze, "reparse": job_reparse}
BACKFILL_KEY = "analysis_version"
PARSE_KEY = "parse_version"
HOLES_KEY = "holes_version"
BACKFILL_DELAY = 60.0  # let the server settle (and any upload's own jobs go first) before the backfill starts


def schedule_backfill() -> int:
  """Once per version: queue a job for every segment with a log on the server, then record the version in meta. A
  `reanalyze` per extract_lateral version (analysis_version), a `reparse` per segment-parser version (parse_version).
  Idempotent: a restart, or a rollback and redeploy of the same version, queues nothing; db.enqueue also never queues
  the same segment twice. Returns how many jobs were queued."""
  mark_holes()
  queued = 0
  for kind, key, version in (("reanalyze", BACKFILL_KEY, logs.extract_lateral.VERSION),
                             ("reparse", PARSE_KEY, logs.PARSE_VERSION)):
    queued += _backfill(kind, key, version)
  return queued


def mark_holes() -> int:
  """Once (meta holes_version): segments below a drive's highest known one that the server has no row for were deleted
  on the comma before it ever listed them (device_api.plan records these as they happen from 1.2.3 on). Returns how
  many were recorded."""
  if db.get_meta(HOLES_KEY) == 1:
    return 0
  now, added = time.time(), 0
  with db.transaction():
    for route in db.q("SELECT route_id, MAX(idx) AS top FROM segments GROUP BY route_id"):
      known = {r["idx"] for r in db.q("SELECT idx FROM segments WHERE route_id=?", route["route_id"])}
      for idx in range(route["top"]):
        if idx not in known:
          db.run("INSERT INTO segments(route_id, idx, have, gone) VALUES(?,?,?,?)", route["route_id"], idx, "{}", now)
          added += 1
    db.set_meta(HOLES_KEY, 1)
  if added:
    print(f"worker: recorded {added} segments deleted on the comma before they synced", flush=True)
  return added


def _backfill(kind: str, marker: str, version: int) -> int:
  if db.get_meta(marker) == version:
    return 0
  queued = 0
  sql = " ".join(("SELECT s.route_id, s.idx, r.device_id, r.name FROM segments s JOIN routes r ON r.id = s.route_id",
                  "ORDER BY s.route_id, s.idx"))
  for row in db.q(sql):
    raw = paths().raw(row["device_id"], row["name"], row["idx"])
    if first_present(raw, RLOGS) is None and first_present(raw, QLOGS) is None:
      continue
    db.enqueue(kind, f"{row['route_id']}:{row['idx']}", delay=BACKFILL_DELAY)
    queued += 1
  db.set_meta(marker, version)
  if queued:
    print(f"worker: {marker} {version}: queued {queued} segments to {kind}", flush=True)
  return queued


def _rss_mb() -> float:
  try:
    with open("/proc/self/statm") as f:
      return int(f.read().split()[1]) * os.sysconf("SC_PAGE_SIZE") / 2**20
  except (OSError, ValueError, IndexError):
    return 0.0


def run_one() -> bool:
  """Run the next due job. False when there is none."""
  job = db.claim()
  if job is None:
    return False
  try:
    HANDLERS[job["kind"]](job["key"])
    db.finish(job["id"])
  except Exception as e:
    traceback.print_exc()
    if job["tries"] < 3 and job["kind"] in HANDLERS:
      db.run("UPDATE jobs SET state='queued', run_after=? WHERE id=?", time.time() + 60 * (job["tries"] + 1), job["id"])
    else:
      db.finish(job["id"], f"{type(e).__name__}: {e}")
  return True


def main(data_dir: str) -> None:
  db.configure(os.path.join(data_dir, "bradley_connect.db"))
  _paths["value"] = Paths(data_dir)
  logs.TMP_DIR["path"] = _paths["value"].tmp()
  db.requeue_running()
  schedule_backfill()
  try:
    os.nice(5)
  except OSError:
    pass
  stop = {"now": False}
  signal.signal(signal.SIGTERM, lambda *_: stop.update(now=True))
  limit = float(os.environ.get("BC_WORKER_RSS_MB", "300"))
  while not stop["now"]:
    if not run_one():
      time.sleep(1.0)
      continue
    if _rss_mb() > limit:
      print(f"worker: {_rss_mb():.0f} MB after a job, restarting to give memory back", flush=True)
      sys.exit(0)


def configure_for_tests(data_dir: str) -> None:
  _paths["value"] = Paths(data_dir)
