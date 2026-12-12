"""The JSON API behind the web app. Agents use the same endpoints with a token (Settings > Agent access):

  GET    /api/v1/status                         server, devices, sync and job state, storage
  GET    /api/v1/drives?limit&before&profile&starred&device
  GET    /api/v1/drives/<id or route name>      one drive: totals, tune, learned values, steering watch, files
  GET    /api/v1/drives/<id>/timeline           chart series, engagement, takeovers, alerts, bookmarks, events
  PATCH  /api/v1/drives/<id>                    {starred, title, want_hd, want_rlog}
  DELETE /api/v1/drives/<id>[?only=hd]          delete the drive (never re-uploaded), or only its full-resolution video
  GET    /api/v1/drives/<id>/video.mp4|hd.mp4|poster.jpg|sprite.jpg|thumbs/<n>.jpg|raw/<n>/<file>
  GET    /api/v1/download?kind=claude|logs|full&routes=1,2|recent=7d|all=1[&light=1]   a zip, streamed
  GET    /api/v1/download/estimate?...          {drives, segments, bytes} for the same selection
  GET    /api/v1/learned[?profile=]             learned-value history per tune
  GET    /api/v1/trends                         per drive: tune, steering-watch rates, learned values
  GET/POST/PATCH/DELETE /api/v1/devices[/<id>], POST /api/v1/devices/pair, GET /api/v1/devices/pair/<code>
  GET/POST/DELETE /api/v1/tokens[/<id>]        agent tokens (shown once)
  GET/PATCH /api/v1/settings                    upload policy, server addresses, storage
"""
# ruff: noqa: TID251  (the server stores wall-clock times)
import os
import re
import secrets
import shutil
import time

from starlette.requests import Request
from starlette.responses import FileResponse, JSONResponse, RedirectResponse, Response, StreamingResponse

from bradley_connect import VERSION, bundles, db
from bradley_connect.device_api import create_pair_code, hash_token, rlog_policy
from bradley_connect.store import QLOGS, RLOGS, UPLOADABLE, Paths, dir_size

PROFILE_LABELS = bundles.PROFILE_LABELS
ONLINE_S = 180.0


def _settings():
  from bradley_connect.app import settings
  return settings()


def _paths() -> Paths:
  return Paths(_settings().data_dir)


def _error(message: str, status: int = 400) -> JSONResponse:
  return JSONResponse({"error": message}, status_code=status)


def _route_or_none(key: str):
  if key.isdigit():
    row = db.one("SELECT * FROM routes WHERE id=? AND hidden=0", int(key))
  else:
    row = db.one("SELECT * FROM routes WHERE name=? AND hidden=0 ORDER BY id DESC LIMIT 1", key)
  return row


def _busy_routes() -> set[int]:
  out = set()
  for row in db.q("SELECT key FROM jobs WHERE state IN ('queued', 'running')"):
    head = row["key"].split(":")[0]
    if head.isdigit():
      out.add(int(head))
  return out


NEVER_LISTED = ("qlog.zst", "qcamera.ts")  # what the comma always uploads (rlogs depend on the server's policy)


def _segment_missed(s) -> list[str]:
  """The files of a gone segment that never arrived."""
  if s["gone"] is None:
    return []
  dev, have = db.loads(s["on_device"], {}) or {}, db.loads(s["have"], {}) or {}
  if s["on_device"] is None and not have:
    return list(NEVER_LISTED)
  return sorted(n for n, size in dev.items() if n != "fcamera.hevc" and have.get(n) != size)


def _file_counts(route_ids: list[int]) -> dict[int, dict]:
  out = {rid: {"segments": 0, "qlog": 0, "rlog": 0, "qcamera": 0, "fcamera": 0, "on_device": 0, "rlog_on_device": 0,
               "fcamera_on_device": 0, "qcamera_on_device": 0, "qlog_on_device": 0,
               "missed": 0, "qlog_missed": 0, "rlog_missed": 0, "qcamera_missed": 0} for rid in route_ids}
  if not route_ids:
    return out
  marks = ",".join("?" * len(route_ids))
  for row in db.q(f"SELECT route_id, have, on_device, gone FROM segments WHERE route_id IN ({marks})", *route_ids):
    c = out[row["route_id"]]
    have, dev = db.loads(row["have"], {}) or {}, db.loads(row["on_device"], {}) or {}
    c["segments"] += 1
    if row["gone"] is not None:  # deleted on the comma: what it listed and never sent is a missed sync, not on its way
      lost = _segment_missed(row)  # HD only ever uploads on request; never listed at all: all of it
      c["missed"] += bool(lost)
      c["qlog_missed"] += any(n in lost for n in QLOGS)
      c["rlog_missed"] += any(n in lost for n in RLOGS)
      c["qcamera_missed"] += "qcamera.ts" in lost
      dev = {}
    c["qlog"] += any(n in have for n in QLOGS)
    c["rlog"] += any(n in have for n in RLOGS)
    c["qcamera"] += "qcamera.ts" in have
    c["fcamera"] += "fcamera.hevc" in have
    c["on_device"] += bool(dev)
    c["qlog_on_device"] += any(n in dev for n in QLOGS)
    c["rlog_on_device"] += any(n in dev for n in RLOGS)
    c["qcamera_on_device"] += "qcamera.ts" in dev
    c["fcamera_on_device"] += "fcamera.hevc" in dev
  return out


def card(r, counts: dict | None = None, busy: set | None = None) -> dict:
  steer = db.loads(r["steer"], {}) or {}
  moving = r["moving_s"] or 0
  base = f"/api/v1/drives/{r['id']}"
  summary = steer.get("summary") or None
  return {
    "id": r["id"], "name": r["name"], "device_id": r["device_id"], "title": r["title"] or "",
    "start": r["start_wall"], "created": r["created"], "duration": r["duration"] or 0, "distance": r["distance"] or 0,
    "moving_s": moving, "engaged_pct": round(100 * (r["engaged_s"] or 0) / moving, 1) if moving > 5 else None,
    "steering_pct": round(100 * (r["lat_s"] or 0) / moving, 1) if moving > 5 else None,
    "speed_max": r["speed_max"] or 0, "speed_avg": (r["distance"] or 0) / moving if moving > 5 else 0,
    "overrides": r["overrides"] or 0, "bookmarks": r["bookmarks"] or 0,
    "profile": r["profile"], "profile_label": PROFILE_LABELS.get(r["profile"] or "", r["profile"]),
    "segments": r["segments"] or 0, "files": (counts or {}).get(r["id"]),
    "poster": f"{base}/thumbs/{r['poster']}.jpg?v={int(r['updated'] or 0)}" if r["poster"] is not None else None,
    "sprite": {"url": f"{base}/sprite.jpg?v={int(r['updated'] or 0)}", "frames": r["sprite"]} if r["sprite"] else None,
    "video": bool(r["video"]), "hd": bool(r["hd"]), "want_hd": bool(r["want_hd"]), "want_rlog": bool(r["want_rlog"]),
    "starred": bool(r["starred"]), "steer": summary, "steer_source": steer.get("source"),
    "version": r["version"], "branch": r["branch"], "commit": r["git_commit"], "bytes": r["bytes"] or 0,
    "processing": r["id"] in (busy or set()),
  }


# ---- drives ------------------------------------------------------------------------------------------------------------
def list_drives(request: Request):
  p = request.query_params
  try:
    limit = max(1, min(int(p.get("limit", "60")), 500))
    before = float(p["before"]) if p.get("before") else None
  except ValueError:
    return _error("bad paging")
  where, args = ["hidden=0", "(segments>0)"], []
  if before is not None:
    where.append("COALESCE(start_wall, created) < ?")
    args.append(before)
  if p.get("profile"):
    where.append("profile=?")
    args.append(p["profile"])
  if p.get("starred") in ("1", "true"):
    where.append("starred=1")
  if p.get("device"):
    where.append("device_id=?")
    args.append(p["device"])
  rows = db.q(f"SELECT * FROM routes WHERE {' AND '.join(where)} ORDER BY COALESCE(start_wall, created) DESC, name DESC " +
              "LIMIT ?", *args, limit + 1)
  more = len(rows) > limit
  rows = rows[:limit]
  counts, busy = _file_counts([r["id"] for r in rows]), _busy_routes()
  drives = [card(r, counts, busy) for r in rows]
  next_before = (rows[-1]["start_wall"] or rows[-1]["created"]) if more and rows else None
  return JSONResponse({"drives": drives, "next_before": next_before})


def get_drive(request: Request):
  r = _route_or_none(request.path_params["key"])
  if r is None:
    return _error("no such drive", 404)
  paths = _paths()
  out = card(r, _file_counts([r["id"]]), _busy_routes())
  out["settings"] = db.loads(r["settings"], None)
  out["learned"] = db.loads(r["learned"], None)
  out["fingerprint"] = r["fingerprint"]
  seg_rows = db.q("SELECT idx, have, on_device, gone, parsed, duration FROM segments WHERE route_id=? ORDER BY idx", r["id"])
  out["segment_files"] = [{"idx": s["idx"], "have": db.loads(s["have"], {}) or {},
                           "on_device": None if s["gone"] is not None else db.loads(s["on_device"], None),
                           "missed": _segment_missed(s),
                           "parsed": bool(s["parsed"]), "duration": s["duration"]} for s in seg_rows]
  for kind in ("video", "hd"):
    info = _read_json(paths.derived(r["device_id"], r["name"], f"{kind}.json"))
    out[f"{kind}_map"] = info.get("map") if info else None
    out[f"{kind}_v"] = media_version(paths.derived(r["device_id"], r["name"], f"{kind}.mp4"))
  device = db.one("SELECT id, name, device_type FROM devices WHERE id=?", r["device_id"])
  out["device"] = dict(device) if device else None
  neighbours = db.q("SELECT id, COALESCE(start_wall, created) AS t FROM routes WHERE hidden=0 AND segments>0 AND id!=? " +
                    "ORDER BY ABS(COALESCE(start_wall, created) - ?) LIMIT 8", r["id"], r["start_wall"] or r["created"])
  here = r["start_wall"] or r["created"]
  older = [n for n in neighbours if n["t"] < here]
  newer = [n for n in neighbours if n["t"] >= here]
  out["older"] = max(older, key=lambda n: n["t"])["id"] if older else None
  out["newer"] = min(newer, key=lambda n: n["t"])["id"] if newer else None
  return JSONResponse(out)


def _read_json(path: str):
  import json
  try:
    with open(path) as f:
      return json.load(f)
  except (OSError, ValueError):
    return None


def get_timeline(request: Request):
  r = _route_or_none(request.path_params["key"])
  if r is None:
    return _error("no such drive", 404)
  path = _paths().derived(r["device_id"], r["name"], "timeline.json")
  if not os.path.isfile(path):
    return JSONResponse({"v": 1, "duration": r["duration"] or 0, "pending": True})
  return FileResponse(path, media_type="application/json", headers={"Cache-Control": "no-cache"})


async def patch_drive(request: Request):
  r = _route_or_none(request.path_params["key"])
  if r is None:
    return _error("no such drive", 404)
  try:
    body = await request.json()
  except ValueError:
    return _error("bad request")
  changes = {}
  for key in ("starred", "want_hd", "want_rlog"):
    if key in body:
      changes[key] = 1 if body[key] else 0
  if "title" in body:
    changes["title"] = str(body["title"] or "")[:120]
  if changes:
    db.run(f"UPDATE routes SET {', '.join(k + '=?' for k in changes)} WHERE id=?", *changes.values(), r["id"])
  return JSONResponse(card(db.one("SELECT * FROM routes WHERE id=?", r["id"]), _file_counts([r["id"]]), _busy_routes()))


def delete_drive(request: Request):
  r = _route_or_none(request.path_params["key"])
  if r is None:
    return _error("no such drive", 404)
  paths = _paths()
  if request.query_params.get("only") == "hd":
    for idx_dir in _segment_dirs(paths, r):
      try:
        os.unlink(os.path.join(idx_dir, "fcamera.hevc"))
      except OSError:
        pass
    try:
      os.unlink(paths.derived(r["device_id"], r["name"], "hd.mp4"))
      os.unlink(paths.derived(r["device_id"], r["name"], "hd.json"))
    except OSError:
      pass
    with db.transaction():
      for s in db.q("SELECT idx, have FROM segments WHERE route_id=?", r["id"]):
        have = db.loads(s["have"], {}) or {}
        if have.pop("fcamera.hevc", None) is not None:
          db.run("UPDATE segments SET have=? WHERE route_id=? AND idx=?", db.dumps(have), r["id"], s["idx"])
      db.run("UPDATE routes SET hd=NULL, want_hd=0 WHERE id=?", r["id"])
    return JSONResponse({"ok": True})
  shutil.rmtree(paths.raw(r["device_id"], r["name"]), ignore_errors=True)
  shutil.rmtree(paths.derived(r["device_id"], r["name"]), ignore_errors=True)
  try:
    os.unlink(paths.sidecar(r["device_id"], r["name"]))
  except OSError:
    pass
  with db.transaction():
    db.run("DELETE FROM segments WHERE route_id=?", r["id"])
    db.run("UPDATE routes SET hidden=1, bytes=0, video=NULL, hd=NULL, poster=NULL, sprite=0 WHERE id=?", r["id"])
    db.run("DELETE FROM jobs WHERE key=? OR key LIKE ?", str(r["id"]), f"{r['id']}:%")
  return JSONResponse({"ok": True})


def _segment_dirs(paths: Paths, r) -> list[str]:
  root = paths.raw(r["device_id"], r["name"])
  try:
    return [os.path.join(root, e) for e in os.listdir(root) if e.isdigit()]
  except OSError:
    return []


MEDIA = {"video.mp4": "video/mp4", "hd.mp4": "video/mp4", "poster.jpg": "image/jpeg", "sprite.jpg": "image/jpeg"}


def media_version(path: str) -> str | None:
  """A tag for one build of a drive's video: it changes whenever the file is rebuilt (a new file, put in place)."""
  try:
    st = os.stat(path)
  except OSError:
    return None
  return f"{st.st_mtime_ns:x}-{st.st_size:x}"


def drive_media(request: Request):
  """A drive's video is rebuilt as its segments arrive, under the same name. The page asks for ?v=<build>: one URL is
  only ever one build, so a browser can't splice byte ranges of an earlier build (a seek into a shorter video that
  lands somewhere else) into this one. An old build's URL is sent on to the current one."""
  r = _route_or_none(request.path_params["key"])
  name = request.path_params["name"]
  if r is None or name not in MEDIA:
    return _error("not found", 404)
  path = _paths().derived(r["device_id"], r["name"], name)
  if not os.path.isfile(path):
    return _error("not ready", 404)
  if name.endswith(".mp4"):
    want, have = request.query_params.get("v"), media_version(path)
    if want is not None and have is not None and want != have:
      return RedirectResponse(f"{request.url.path}?v={have}", status_code=302, headers={"Cache-Control": "no-store"})
    if want is not None:
      return FileResponse(path, media_type=MEDIA[name], headers={"Cache-Control": "private, max-age=3600"})
    return FileResponse(path, media_type=MEDIA[name], headers={"Cache-Control": "no-cache"})
  return FileResponse(path, media_type=MEDIA[name], headers={"Cache-Control": "private, max-age=60"})


def drive_thumb(request: Request):
  r = _route_or_none(request.path_params["key"])
  idx = request.path_params["idx"]
  if r is None:
    return _error("not found", 404)
  path = _paths().derived(r["device_id"], r["name"], "thumbs", f"{int(idx)}.jpg")
  if not os.path.isfile(path):
    return _error("not ready", 404)
  return FileResponse(path, media_type="image/jpeg", headers={"Cache-Control": "private, max-age=3600"})


def drive_raw(request: Request):
  r = _route_or_none(request.path_params["key"])
  idx, name = request.path_params["idx"], request.path_params["name"]
  if r is None or name not in UPLOADABLE:
    return _error("not found", 404)
  path = _paths().raw(r["device_id"], r["name"], int(idx), name)
  if not os.path.isfile(path):
    return _error("not on the server", 404)
  return FileResponse(path, media_type="application/octet-stream", filename=f"{r['name']}--{idx}--{name}")


# ---- downloads -----------------------------------------------------------------------------------------------------------
RECENT_RE = re.compile(r"^(\d{1,4})([hdw])$")


def _selection(request: Request):
  p = request.query_params
  if p.get("routes"):
    ids = [int(x) for x in p["routes"].split(",") if x.strip().isdigit()][:2000]
    if not ids:
      return None, "no drives selected"
    marks = ",".join("?" * len(ids))
    rows = db.q(f"SELECT * FROM routes WHERE hidden=0 AND id IN ({marks}) ORDER BY COALESCE(start_wall, created)", *ids)
    return rows, None
  if p.get("recent"):
    m = RECENT_RE.match(p["recent"])
    if m is None:
      return None, "recent must look like 24h, 7d or 2w"
    seconds = int(m.group(1)) * {"h": 3600, "d": 86400, "w": 604800}[m.group(2)]
    rows = db.q("SELECT * FROM routes WHERE hidden=0 AND segments>0 AND COALESCE(start_wall, created) >= ? " +
                "ORDER BY COALESCE(start_wall, created)", time.time() - seconds)
    return rows, None
  if p.get("all") in ("1", "true"):
    return db.q("SELECT * FROM routes WHERE hidden=0 AND segments>0 ORDER BY COALESCE(start_wall, created)"), None
  return None, "choose routes=, recent= or all=1"


def download_estimate(request: Request):
  rows, problem = _selection(request)
  if problem:
    return _error(problem)
  kind = request.query_params.get("kind", "claude")
  if kind not in bundles.KINDS:
    return _error("kind is claude, logs or full")
  paths = _paths()
  size = bundles.estimate_size(paths, rows, kind)
  if kind == "claude" and request.query_params.get("light") in ("1", "true"):
    size //= 6
  segments = sum(len(_segment_dirs(paths, r)) for r in rows)
  return JSONResponse({"drives": len(rows), "segments": segments, "bytes": size})


def download(request: Request):
  rows, problem = _selection(request)
  if problem:
    return _error(problem)
  if not rows:
    return _error("no drives in that selection", 404)
  kind = request.query_params.get("kind", "claude")
  if kind not in bundles.KINDS:
    return _error("kind is claude, logs or full")
  light = request.query_params.get("light") in ("1", "true")
  paths = _paths()
  if kind == "claude":
    entries = bundles.claude_entries(paths, rows, light=light, server=_settings().name)
  else:
    entries = bundles.raw_entries(paths, rows, video=kind == "full")
  stamp = time.strftime("%Y-%m-%d")
  label = rows[0]["name"] if len(rows) == 1 else f"{len(rows)}-drives"
  name = f"bradley-{kind}{'-light' if light else ''}-{stamp}-{label}.zip"
  return StreamingResponse(bundles.stream_zip(entries), media_type="application/zip",
                           headers={"Content-Disposition": f'attachment; filename="{name}"', "Cache-Control": "no-store"})


# ---- tune: learned values and steering trends -------------------------------------------------------------------------
def learned(request: Request):
  profile = request.query_params.get("profile")
  rows = db.q("SELECT device_id, t, profile, data FROM learned " + ("WHERE profile=? " if profile else "") + "ORDER BY t",
              *([profile] if profile else []))
  out: dict[str, list] = {}
  for row in rows:
    out.setdefault(row["profile"], []).append({"t": row["t"], "device_id": row["device_id"], **(db.loads(row["data"], {}) or {})})
  return JSONResponse({"profiles": out, "labels": PROFILE_LABELS})


def trends(request: Request):
  rows = db.q("SELECT * FROM routes WHERE hidden=0 AND segments>0 AND start_wall IS NOT NULL ORDER BY start_wall")
  out = []
  for r in rows:
    steer = db.loads(r["steer"], {}) or {}
    summary = steer.get("summary") or {}
    learned_values = db.loads(r["learned"], {}) or {}
    steer_s = float(summary.get("steer_s") or 0)
    counts = summary.get("counts") or {}
    per10 = {k: round(v * 600.0 / steer_s, 2) for k, v in counts.items()} if steer_s >= 60 else None
    moving = r["moving_s"] or 0
    out.append({"id": r["id"], "start": r["start_wall"], "duration": r["duration"], "distance": r["distance"],
                "profile": r["profile"], "profile_label": PROFILE_LABELS.get(r["profile"] or "", r["profile"]),
                "engaged_pct": round(100 * (r["engaged_s"] or 0) / moving, 1) if moving > 5 else None,
                "steer_s": steer_s, "counts": counts, "per10": per10, "curves": summary.get("curves"),
                "clean_curves": summary.get("clean_curves"),
                "limited_pct": round(100 * summary["limited_s"] / steer_s, 1) if steer_s > 1 and summary.get("limited_s") is not None else None,
                "source": steer.get("source"), "learned_end": learned_values.get("end"), "baseline": learned_values.get("baseline")})
  return JSONResponse({"drives": out, "labels": PROFILE_LABELS})


# ---- devices -----------------------------------------------------------------------------------------------------------
def _device_dict(row) -> dict:
  hello = db.loads(row["hello"], {}) or {}
  sync = db.loads(row["sync"], {}) or {}
  now = time.time()
  return {"id": row["id"], "name": row["name"], "serial": row["serial"], "dongle_id": row["dongle_id"],
          "device_type": row["device_type"], "created": row["created"], "last_seen": row["last_seen"],
          "online": bool(row["last_seen"] and now - row["last_seen"] < ONLINE_S), "version": row["version"],
          "branch": row["branch"], "commit": row["git_commit"], "ghost_mode": hello.get("ghost_mode"),
          "disk": hello.get("disk"), "settings": hello.get("settings"), "learned": hello.get("learned"),
          "hello_at": hello.get("received"), "sync": sync, "last_ip": row["last_ip"]}


def list_devices(request: Request):
  rows = db.q("SELECT * FROM devices WHERE removed=0 ORDER BY created")
  return JSONResponse({"devices": [_device_dict(r) for r in rows]})


def new_pair_code(request: Request):
  value = create_pair_code()
  value["addresses"] = _addresses(request)
  return JSONResponse(value)


def pair_status(request: Request):
  row = db.one("SELECT * FROM pair_codes WHERE code=?", request.path_params["code"].upper())
  if row is None:
    return _error("unknown code", 404)
  if row["device_id"]:
    device = db.one("SELECT * FROM devices WHERE id=?", row["device_id"])
    return JSONResponse({"state": "paired", "device": _device_dict(device) if device else None})
  return JSONResponse({"state": "expired" if row["expires"] < time.time() else "waiting", "expires": row["expires"]})


async def patch_device(request: Request):
  try:
    body = await request.json()
  except ValueError:
    return _error("bad request")
  name = str(body.get("name") or "").strip()[:60]
  if not name:
    return _error("name required")
  db.run("UPDATE devices SET name=? WHERE id=?", name, request.path_params["id"])
  return JSONResponse({"ok": True})


def delete_device(request: Request):
  db.run("UPDATE devices SET removed=1, token_hash=NULL WHERE id=?", request.path_params["id"])
  return JSONResponse({"ok": True})


# ---- agent tokens -------------------------------------------------------------------------------------------------------
def list_tokens(request: Request):
  rows = db.q("SELECT id, name, prefix, created, last_used FROM tokens ORDER BY created DESC")
  return JSONResponse({"tokens": [dict(r) for r in rows]})


async def create_token(request: Request):
  try:
    body = await request.json()
  except ValueError:
    body = {}
  name = str(body.get("name") or "agent").strip()[:60] or "agent"
  token = "bca_" + secrets.token_urlsafe(32)
  db.run("INSERT INTO tokens(name, prefix, token_hash, created) VALUES(?,?,?,?)", name, token[:10], hash_token(token), time.time())
  return JSONResponse({"token": token, "name": name})


def delete_token(request: Request):
  db.run("DELETE FROM tokens WHERE id=?", int(request.path_params["id"]))
  return JSONResponse({"ok": True})


# ---- settings and status ----------------------------------------------------------------------------------------------
def _addresses(request: Request) -> list[str]:
  configured = [a.strip() for a in os.environ.get("BC_ADDRESSES", "").split(",") if a.strip()]
  out = list(configured)
  hostname = _settings().hostname
  if hostname and not any(hostname in a for a in out):
    out.insert(0, hostname)  # a bare name: the comma tries https:// first
  ts = db.get_meta("tailscale_name")
  if ts and ts not in out:
    out.insert(0, ts)
  host = request.url.hostname or ""
  if host and host not in ("localhost", "127.0.0.1") and not any(host in a for a in out):
    out.append(host)
  return out


def _storage() -> dict:
  data = _settings().data_dir
  try:
    usage = shutil.disk_usage(data)
    disk = {"free": usage.free, "total": usage.total}
  except OSError:
    disk = None
  cached = db.get_meta("storage_cache")
  if cached and time.time() - cached.get("t", 0) < 300:
    return {**cached, "disk": disk}
  value = {"t": time.time(), "raw": dir_size(os.path.join(data, "store")), "derived": dir_size(os.path.join(data, "derived"))}
  db.set_meta("storage_cache", value)
  return {**value, "disk": disk}


def get_settings(request: Request):
  s = _settings()
  from bradley_connect import tls
  certs = tls.current()
  return JSONResponse({"name": s.name, "version": VERSION, "rlogs": rlog_policy(), "addresses": _addresses(request),
                       "device_port": s.device_port, "tailscale": db.get_meta("tailscale_status", None),
                       "storage": _storage(), "allowed_users": list(s.allowed_users),
                       "https": certs.public_status() if certs is not None else None,
                       "signed_in": bool(request.scope.get("bc_login"))})


async def patch_settings(request: Request):
  try:
    body = await request.json()
  except ValueError:
    return _error("bad request")
  if "rlogs" in body:
    if body["rlogs"] not in ("all", "requested", "none"):
      return _error("rlogs is all, requested or none")
    db.set_meta("rlogs", body["rlogs"])
  return get_settings(request)


def status(request: Request):
  devices = [_device_dict(r) for r in db.q("SELECT * FROM devices WHERE removed=0 ORDER BY created")]
  jobs = {row["state"]: row["n"] for row in db.q("SELECT state, COUNT(*) AS n FROM jobs GROUP BY state")}
  errors = [dict(r) for r in db.q("SELECT kind, key, error, tries FROM jobs WHERE state='error' ORDER BY id DESC LIMIT 5")]
  counts = db.one("SELECT COUNT(*) AS drives, COALESCE(SUM(distance), 0) AS distance, COALESCE(SUM(duration), 0) AS duration " +
                  "FROM routes WHERE hidden=0 AND segments>0")
  user = request.headers.get("tailscale-user-name") or request.headers.get("tailscale-user-login") or ""
  return JSONResponse({"name": _settings().name, "version": VERSION, "devices": devices, "jobs": jobs, "job_errors": errors,
                       "totals": dict(counts), "user": user,
                       "user_pic": request.headers.get("tailscale-user-profile-pic") or ""})


def not_found(request: Request):
  return Response(status_code=404)
