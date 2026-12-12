"""The device protocol (the device side is openpilot/starpilot/bradley/connect/daemon.py).

  POST /api/device/pair                 {code, serial, ...}           -> {device_id, token, server_name}
  POST /api/device/hello                device status, learned values -> {ok, server_time}
  POST /api/device/inventory            {segments, sidecars}          -> {upload: [[segment, file], ...], sidecars: [...],
                                                                         synced: [segment, ...]}
  PUT  /api/device/upload/<seg>/<file>  the file, streamed to disk
  PUT  /api/device/sidecar/<route>      the drive's steering-watch JSON
  POST /api/device/tls                  {device_id, nonce}            -> {fingerprint, proof}  (HTTPS listener only)
Every call but pair and tls carries the device's bearer token.

Certificates (HTTPS listener, tls.py): the comma may have no way to verify the server's certificate (a self-signed one,
or one from your own CA). It pins the certificate it paired over (pair returns its fingerprint). When the certificate
later changes, it calls tls without its token, over any certificate, and only goes on if the proof checks out: an HMAC,
keyed with the device token's hash (which only this server holds), over its nonce and the fingerprint of the
certificate this server serves. It then pins that fingerprint, so a stranger in the middle, who can neither make the
proof nor present this server's certificate, never sees the token. The server decides what to upload and in what order, so the
newest drive shows up first: every qlog (small), then the small videos, then rlogs, then full video for drives you
asked for. Nothing is marked on the device; a half-sent file is simply asked for again.
"""
# ruff: noqa: TID251  (the server stores wall-clock times)
import hashlib
import hmac
import os
import secrets
import time
from collections import defaultdict, deque

from starlette.concurrency import run_in_threadpool
from starlette.requests import Request
from starlette.responses import JSONResponse

from bradley_connect import db
from bradley_connect.store import QLOGS, RLOGS, UPLOADABLE, Paths, split_segment, valid_route

CODE_ALPHABET = "23456789ABCDEFGHJKMNPQRSTUVWXYZ"
CODE_LENGTH = 6
CODE_TTL = 600.0
PLAN_LIMIT = 400
SIDECAR_MAX = 8 << 20
WRITE_BLOCK = 1 << 20
LEARNED_KEYS = ("delay", "delay_estimated", "friction", "laf", "torque_valid", "offset", "steer_ratio", "angle_offset")
_failures: dict[str, deque] = defaultdict(deque)
_sidecar_mtimes: dict[tuple[str, str], float] = {}  # (device, route) -> the device's file time, set on the stored copy


def hash_token(token: str) -> str:
  return hashlib.sha256(token.encode()).hexdigest()


def new_code() -> str:
  return "".join(secrets.choice(CODE_ALPHABET) for _ in range(CODE_LENGTH))


def normalize_code(text: str) -> str:
  return "".join(c for c in str(text or "").upper() if c.isalnum())


def create_pair_code() -> dict:
  now = time.time()
  db.run("DELETE FROM pair_codes WHERE expires < ?", now - 3600)
  code = new_code()
  db.run("INSERT INTO pair_codes(code, created, expires) VALUES(?, ?, ?)", code, now, now + CODE_TTL)
  return {"code": code, "expires": now + CODE_TTL}


def _client_ip(request: Request) -> str:
  return request.client.host if request.client else "?"


def _limited(ip: str) -> bool:
  window = _failures[ip]
  now = time.monotonic()
  while window and now - window[0] > 600:
    window.popleft()
  return len(window) >= 10


def device_for(request: Request):
  header = request.headers.get("authorization", "")
  if not header.lower().startswith("bearer "):
    return None
  row = db.one("SELECT * FROM devices WHERE token_hash=? AND removed=0", hash_token(header[7:].strip()))
  if row is not None:
    db.run("UPDATE devices SET last_seen=?, last_ip=? WHERE id=?", time.time(), _client_ip(request), row["id"])
  return row


def _unauthorized() -> JSONResponse:
  return JSONResponse({"error": "unknown device: pair it again"}, status_code=401)


async def _json(request: Request, limit: int = 4 << 20):
  body = await request.body()
  if len(body) > limit:
    raise ValueError("too large")
  import json
  return json.loads(body or b"{}")


# ---- pairing ---------------------------------------------------------------------------------------------------------
async def pair(request: Request):
  ip = _client_ip(request)
  if _limited(ip):
    return JSONResponse({"error": "too many attempts, wait a few minutes"}, status_code=429)
  try:
    body = await _json(request, 64 << 10)
  except ValueError:
    return JSONResponse({"error": "bad request"}, status_code=400)
  code = normalize_code(body.get("code"))
  now = time.time()
  row = db.one("SELECT * FROM pair_codes WHERE code=? AND expires>? AND device_id IS NULL", code, now) if code else None
  if row is None:
    _failures[ip].append(time.monotonic())
    return JSONResponse({"error": "wrong or expired code"}, status_code=403)

  def text(key, limit=200):
    value = body.get(key)
    return str(value)[:limit] if value is not None else ""

  token = "bcd_" + secrets.token_urlsafe(32)
  serial = text("serial", 64)
  with db.transaction():
    existing = db.one("SELECT id FROM devices WHERE serial=? AND serial!='' ORDER BY created LIMIT 1", serial) if serial else None
    device_id = existing["id"] if existing else secrets.token_hex(8)
    if existing:
      db.run("UPDATE devices SET token_hash=?, removed=0, last_seen=?, last_ip=?, version=?, branch=?, git_commit=? " +
             "WHERE id=?", hash_token(token), now, ip, text("version"), text("branch"), text("commit"), device_id)
    else:
      name = text("name", 60) or "comma"
      db.run("INSERT INTO devices(id, name, serial, dongle_id, device_type, token_hash, created, last_seen, last_ip, version, " +
             "branch, git_commit) VALUES(?,?,?,?,?,?,?,?,?,?,?,?)", device_id, name, serial, text("dongle_id", 32),
             text("device_type", 32), hash_token(token), now, now, ip, text("version"), text("branch"), text("commit"))
    db.run("UPDATE pair_codes SET device_id=? WHERE code=?", device_id, code)
  from bradley_connect.app import settings
  reply = {"device_id": device_id, "token": token, "server_name": settings().name}
  certs = _served_certificates(request)
  if certs is not None:
    reply["tls_fingerprint"] = certs.fingerprint
  return JSONResponse(reply)


# ---- certificates -----------------------------------------------------------------------------------------------------
TLS_PROOF_CONTEXT = "bradley-connect-tls-v1"


def tls_proof_value(token_hash: str, nonce: str, fp: str) -> str:
  return hmac.new(token_hash.encode(), f"{TLS_PROOF_CONTEXT}\n{nonce}\n{fp}".encode(), hashlib.sha256).hexdigest()


def _served_certificates(request: Request):
  """The certificate this request came in over, when it came in over this server's own HTTPS listener."""
  from bradley_connect import tls
  certs = tls.current()
  return certs if certs is not None and request.scope.get("bc_login") and request.url.scheme == "https" else None


async def tls_proof(request: Request):
  certs = _served_certificates(request)
  if certs is None:
    return JSONResponse({"error": "not served over this server's certificate"}, status_code=404)
  ip = _client_ip(request)
  if _limited(ip):
    return JSONResponse({"error": "too many attempts, wait a few minutes"}, status_code=429)
  try:
    body = await _json(request, 4 << 10)
  except ValueError:
    return JSONResponse({"error": "bad request"}, status_code=400)
  device_id, nonce = str(body.get("device_id") or ""), str(body.get("nonce") or "")
  if not (16 <= len(nonce) <= 128 and nonce.isalnum()):
    return JSONResponse({"error": "bad nonce"}, status_code=400)
  row = db.one("SELECT token_hash FROM devices WHERE id=? AND removed=0 AND token_hash IS NOT NULL", device_id)
  if row is None:
    _failures[ip].append(time.monotonic())
    return JSONResponse({"error": "unknown device: pair it again"}, status_code=403)
  return JSONResponse({"fingerprint": certs.fingerprint, "proof": tls_proof_value(row["token_hash"], nonce, certs.fingerprint)})


# ---- hello: status and learned values ---------------------------------------------------------------------------------
def record_hello(device, body: dict) -> None:
  now = time.time()
  info = body.get("device") if isinstance(body.get("device"), dict) else {}
  hello = {k: body.get(k) for k in ("settings", "ghost_mode", "disk", "time") if k in body}
  hello["device"] = info
  hello["received"] = now
  hello["learned"] = body.get("learned") if isinstance(body.get("learned"), dict) else {}
  db.run("UPDATE devices SET hello=?, version=COALESCE(NULLIF(?, ''), version), branch=COALESCE(NULLIF(?, ''), branch), " +
         "git_commit=COALESCE(NULLIF(?, ''), git_commit) WHERE id=?", db.dumps(hello), str(info.get("version") or ""),
         str(info.get("branch") or ""), str(info.get("commit") or ""), device["id"])
  for profile, summary in hello["learned"].items():
    if not isinstance(summary, dict):
      continue
    values = {k: summary.get(k) for k in LEARNED_KEYS}
    values.update({k: summary.get(k) for k in ("delay_base", "friction_base", "laf_base", "steer_ratio_base")})
    values["bins"] = summary.get("bins") or []
    last = db.one("SELECT data FROM learned WHERE device_id=? AND profile=? ORDER BY t DESC LIMIT 1", device["id"], profile)
    previous = db.loads(last["data"], {}) if last else None
    if previous is None or any(previous.get(k) != values.get(k) for k in LEARNED_KEYS + ("bins",)):
      db.run("INSERT INTO learned(device_id, t, profile, data) VALUES(?,?,?,?)", device["id"], now, str(profile)[:40],
             db.dumps(values))


async def hello(request: Request):
  device = device_for(request)
  if device is None:
    return _unauthorized()
  try:
    body = await _json(request)
  except ValueError:
    return JSONResponse({"error": "bad request"}, status_code=400)
  await run_in_threadpool(record_hello, device, body if isinstance(body, dict) else {})
  return JSONResponse({"ok": True, "server_time": time.time()})


# ---- inventory: what the device has, and what to send --------------------------------------------------------------------
def _route_id(device_id: str, route: str, now: float) -> int:
  row = db.one("SELECT id FROM routes WHERE device_id=? AND name=?", device_id, route)
  if row is not None:
    return row["id"]
  return db.run("INSERT INTO routes(device_id, name, created, updated) VALUES(?,?,?,?)", device_id, route, now, now).lastrowid


def plan(device, body: dict, rlog_policy: str) -> dict:
  now = time.time()
  segments = body.get("segments") if isinstance(body.get("segments"), list) else []
  sidecars = body.get("sidecars") if isinstance(body.get("sidecars"), dict) else {}
  seen: dict[str, dict[int, dict]] = defaultdict(dict)
  for entry in segments:
    if not isinstance(entry, dict):
      continue
    parts = split_segment(str(entry.get("name", "")))
    files = entry.get("files")
    if parts is None or not isinstance(files, dict):
      continue
    seen[parts[0]][parts[1]] = {str(k): int(v) for k, v in files.items() if k in UPLOADABLE and isinstance(v, int) and v >= 0}

  routes: dict[str, dict] = {}
  hidden: set[str] = set()
  with db.transaction():
    for route, segs in seen.items():
      route_id = _route_id(device["id"], route, now)
      have = {r["idx"]: db.loads(r["have"], {}) for r in db.q("SELECT idx, have FROM segments WHERE route_id=?", route_id)}
      for idx, files in segs.items():
        db.run("INSERT INTO segments(route_id, idx, on_device, have) VALUES(?,?,?,?) " +
               "ON CONFLICT(route_id, idx) DO UPDATE SET on_device=excluded.on_device, gone=NULL", route_id, idx, db.dumps(files), "{}")
      # The comma numbers a drive's segments from 0 and deletes oldest first: an index below the highest it lists, that it
      # doesn't list and the server never heard of, was deleted before it ever synced. Recorded as gone with nothing
      # known about its files (on_device NULL), so the drive reads "Missed sync" instead of waiting for it forever.
      for idx in range(max(segs)):
        if idx not in segs and idx not in have:
          db.run("INSERT INTO segments(route_id, idx, have, gone) VALUES(?,?,?,?) ON CONFLICT(route_id, idx) DO NOTHING",
                 route_id, idx, "{}", now)
      count = max(max(segs) + 1, db.one("SELECT COALESCE(MAX(idx), -1) + 1 AS n FROM segments WHERE route_id=?", route_id)["n"])
      db.run("UPDATE routes SET segments=MAX(segments, ?) WHERE id=?", count, route_id)
      info = db.one("SELECT want_hd, want_rlog, hidden FROM routes WHERE id=?", route_id)
      if info["hidden"]:
        hidden.update(f"{route}--{idx}" for idx in segs)  # deleted in the web app: never asked for again
        continue
      routes[route] = {"id": route_id, "segs": segs, "have": have, "want_hd": info["want_hd"], "want_rlog": info["want_rlog"]}
    if seen:
      # Segments this device listed before and doesn't now were deleted on the comma. Whatever arrived stays; what
      # didn't is a missed sync. An empty inventory (an unreadable log folder) proves nothing, so it marks nothing.
      listed = {(route, idx) for route, segs in seen.items() for idx in segs}
      for row in db.q("SELECT r.name, s.route_id, s.idx FROM segments s JOIN routes r ON r.id = s.route_id " +
                      "WHERE r.device_id=? AND s.on_device IS NOT NULL AND s.gone IS NULL", device["id"]):
        if (row["name"], row["idx"]) not in listed:
          db.run("UPDATE segments SET gone=? WHERE route_id=? AND idx=?", now, row["route_id"], row["idx"])

  def missing(route: dict, idx: int, names) -> str | None:
    on_device, have = route["segs"][idx], route["have"].get(idx, {})
    for name in names:
      if name in on_device:
        return name if have.get(name) != on_device[name] else None
    return None

  order = sorted(routes, reverse=True)  # newest drive first (route names sort by time)
  tiers = [lambda r: QLOGS, lambda r: ("qcamera.ts",),
           lambda r: RLOGS if rlog_policy == "all" or (rlog_policy == "requested" and r["want_rlog"]) else (),
           lambda r: ("fcamera.hevc",) if r["want_hd"] else ()]
  # Segments the server has everything it would ask for (or never will ask for: drives deleted in the web app). The
  # device deletes these first when it runs low on space, so what hasn't synced yet lasts longest.
  synced = sorted(hidden) + [f"{route}--{idx}" for route in order for idx in sorted(routes[route]["segs"])
                             if all(missing(routes[route], idx, tier(routes[route])) is None for tier in tiers)]
  upload: list[list[str]] = []
  for tier in tiers:
    for route in order:
      names = tier(routes[route])
      if not names:
        continue
      for idx in sorted(routes[route]["segs"]):
        name = missing(routes[route], idx, names)
        if name is not None and len(upload) < PLAN_LIMIT:
          upload.append([f"{route}--{idx}", name])

  paths = _paths()
  wanted = []
  for route, (size, mtime) in ((r, v) for r, v in sidecars.items() if isinstance(v, list) and len(v) == 2):
    if not valid_route(route):
      continue
    path = paths.sidecar(device["id"], route)
    try:
      stored = os.stat(path)
      if stored.st_size == size and abs(stored.st_mtime - float(mtime)) < 1.0:
        continue
    except (OSError, TypeError, ValueError):
      pass
    _sidecar_mtimes[(device["id"], route)] = float(mtime)
    wanted.append(route)
  sync = {"t": now, "segments": len(segments), "queued": len(upload),
          "bytes_queued": sum(routes[s.rsplit("--", 1)[0]]["segs"][int(s.rsplit("--", 1)[1])].get(n, 0) for s, n in upload)}
  db.run("UPDATE devices SET sync=? WHERE id=?", db.dumps(sync), device["id"])
  return {"upload": upload, "sidecars": wanted, "synced": synced}


def _paths() -> Paths:
  from bradley_connect.app import settings
  return Paths(settings().data_dir)


def rlog_policy() -> str:
  from bradley_connect.app import settings
  value = db.get_meta("rlogs", settings().rlogs)
  return value if value in ("all", "requested", "none") else "all"


async def inventory(request: Request):
  device = device_for(request)
  if device is None:
    return _unauthorized()
  try:
    body = await _json(request, 16 << 20)
  except ValueError:
    return JSONResponse({"error": "bad request"}, status_code=400)
  result = await run_in_threadpool(plan, device, body if isinstance(body, dict) else {}, rlog_policy())
  return JSONResponse(result)


# ---- uploads -----------------------------------------------------------------------------------------------------------
def _received(device_id: str, route: str, idx: int, name: str, size: int) -> None:
  now = time.time()
  with db.transaction():
    route_id = _route_id(device_id, route, now)
    if db.one("SELECT hidden FROM routes WHERE id=?", route_id)["hidden"]:
      return
    row = db.one("SELECT have FROM segments WHERE route_id=? AND idx=?", route_id, idx)
    have = db.loads(row["have"], {}) if row else {}
    have[name] = size
    db.run("INSERT INTO segments(route_id, idx, have) VALUES(?,?,?) ON CONFLICT(route_id, idx) DO UPDATE SET have=excluded.have",
           route_id, idx, db.dumps(have))
    db.run("UPDATE routes SET updated=?, segments=MAX(segments, ?) WHERE id=?", now, idx + 1, route_id)
  key = f"{route_id}:{idx}"
  if name in QLOGS:
    db.enqueue("qlog", key)
  elif name in RLOGS:
    db.enqueue("rlog", key)
  elif name == "qcamera.ts":
    db.enqueue("qcam", key)
  elif name == "fcamera.hevc":
    db.enqueue("hd", str(route_id), delay=60.0, max_wait=900.0)


async def upload(request: Request):
  device = device_for(request)
  if device is None:
    return _unauthorized()
  segment, name = request.path_params["segment"], request.path_params["name"]
  parts = split_segment(segment)
  if parts is None or name not in UPLOADABLE:
    return JSONResponse({"error": "bad file name"}, status_code=400)
  from bradley_connect.app import settings
  limit = settings().max_upload_bytes
  try:
    declared = int(request.headers.get("content-length") or 0)
  except ValueError:
    declared = 0
  if declared > limit:
    return JSONResponse({"error": "file too large"}, status_code=413)
  route, idx = parts
  target = _paths().raw(device["id"], route, idx, name)
  os.makedirs(os.path.dirname(target), exist_ok=True)
  tmp = f"{target}.part{secrets.token_hex(4)}"
  size = 0
  f = await run_in_threadpool(open, tmp, "wb")
  try:
    try:
      buffer = bytearray()
      async for chunk in request.stream():
        size += len(chunk)
        if size > limit:
          raise ValueError("file too large")
        buffer += chunk
        if len(buffer) >= WRITE_BLOCK:  # disk writes off the event loop, a block at a time
          await run_in_threadpool(f.write, bytes(buffer))
          buffer.clear()
      if buffer:
        await run_in_threadpool(f.write, bytes(buffer))
    finally:
      await run_in_threadpool(f.close)
    if declared and size != declared:
      raise ValueError("incomplete upload")
    os.replace(tmp, target)
  except Exception as e:
    try:
      os.unlink(tmp)
    except OSError:
      pass
    status = 413 if "large" in str(e) else 400
    return JSONResponse({"error": str(e) or "upload failed"}, status_code=status)
  await run_in_threadpool(_received, device["id"], route, idx, name, size)
  return JSONResponse({"ok": True, "size": size})


async def sidecar(request: Request):
  device = device_for(request)
  if device is None:
    return _unauthorized()
  route = request.path_params["route"]
  if not valid_route(route):
    return JSONResponse({"error": "bad route"}, status_code=400)
  try:
    body = await _json(request, SIDECAR_MAX)
  except ValueError:
    return JSONResponse({"error": "bad request"}, status_code=400)
  if not isinstance(body, dict):
    return JSONResponse({"error": "bad request"}, status_code=400)
  mtime = _sidecar_mtimes.pop((device["id"], route), None)

  def store():
    path = _paths().sidecar(device["id"], route)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
      f.write(db.dumps(body))
    if mtime is not None:  # the device's time, so the next inventory sees the same file
      os.utime(tmp, (mtime, mtime))
    os.replace(tmp, path)
    route_id = _route_id(device["id"], route, time.time())
    db.enqueue("route", str(route_id), delay=2.0)
  await run_in_threadpool(store)
  return JSONResponse({"ok": True})
