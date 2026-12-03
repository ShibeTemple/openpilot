#!/usr/bin/env python3
"""Bradley Connect: bradley_connectd. With the car off, on unmetered Wi-Fi or Ethernet, syncs drives to your server.

Every minute (or right away after SYNC in Network > Advanced), and only while the car is off (the manager stops it
when the car starts):
  1. hello: version, settings, Ghost Mode, free space, and each tune's learned values
  2. inventory: every finished segment and its files, and each drive's steering-watch file
  3. uploads what the server asks for, in its order (qlogs, then qcamera, then rlogs, newest drives first; full video
     only for drives you asked for in the web app), re-checking the network between files
The server keeps track of what it has, so nothing is marked on the device and an interrupted file is simply resent.
"""
import os
import shutil
import time

import requests

from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.bradley.connect import config

UPLOADABLE = ("qlog", "qlog.zst", "qlog.bz2", "rlog", "rlog.zst", "rlog.bz2", "qcamera.ts", "fcamera.hevc", "ecamera.hevc",
              "dcamera.hevc")
IDLE_PERIOD = 60.0
MAX_BACKOFF = 600.0
USER_AGENT = "bradley-connect-device/1"


class Client:
  """HTTP to the server, directly or through Tailscale's proxy, whichever answers (remembered)."""

  def __init__(self, cfg: dict):
    self.base = cfg["server"]
    self.session = requests.Session()
    self.session.trust_env = False
    self.session.headers.update({"User-Agent": USER_AGENT})
    if cfg.get("token"):
      self.session.headers["Authorization"] = f"Bearer {cfg['token']}"
    from openpilot.starpilot.bradley.connect import tailscale
    via_proxy = {"http": tailscale.PROXY, "https": tailscale.PROXY}
    routes = [None, via_proxy]
    if config.on_tailnet(self.base):
      routes.reverse()
    if not cfg.get("tailscale"):
      routes = [None]
    self.routes = routes

  def request(self, method: str, path: str, timeout=(8, 60), **kwargs) -> requests.Response:
    error: Exception | None = None
    for proxies in list(self.routes):
      try:
        body = kwargs.get("data")
        if hasattr(body, "seek"):
          body.seek(0)
        response = self.session.request(method, self.base + path, proxies=proxies, timeout=timeout, **kwargs)
        if proxies is not self.routes[0]:  # use the route that worked first next time
          self.routes.remove(proxies)
          self.routes.insert(0, proxies)
        return response
      except (requests.ConnectionError, requests.Timeout) as e:
        error = e
    raise error if error is not None else requests.ConnectionError("no route to the server")

  def json(self, method: str, path: str, payload=None, **kwargs):
    response = self.request(method, path, json=payload, **kwargs)
    if response.status_code == 401:
      raise PermissionError("The server no longer knows this device: pair it again")
    response.raise_for_status()
    return response.json() if response.content else {}


def device_info() -> dict:
  info = {"device_type": "", "serial": "", "dongle_id": "", "version": "", "branch": "", "commit": ""}
  try:
    from openpilot.common.hardware import HARDWARE
    from openpilot.common.params import Params
    params = Params()
    info["device_type"] = str(HARDWARE.get_device_type())
    info["serial"] = HARDWARE.get_serial() or ""
    for key, name in (("dongle_id", "DongleId"), ("version", "Version"), ("branch", "GitBranch"), ("commit", "GitCommit")):
      value = params.get(name)
      info[key] = value.decode() if isinstance(value, bytes) else (value or "")
  except Exception:
    pass
  return info


def pair(server: str, code: str) -> dict:
  """Trade the server's pairing code for this device's token. Returns the saved config. Raises with a readable message."""
  server = config.normalize_server(server)
  cfg = {"server": server, "token": "", "tailscale": config.load()["tailscale"]}
  try:
    reply = Client(cfg).json("POST", "/api/device/pair", {"code": code.strip().upper().replace(" ", ""),
                                                           "name": "comma", **device_info()}, timeout=(8, 20))
  except requests.HTTPError as e:
    status = e.response.status_code if e.response is not None else 0
    raise RuntimeError("That pairing code is wrong or expired" if status in (400, 403, 404) else f"Server error {status}") from e
  except (requests.ConnectionError, requests.Timeout) as e:
    raise RuntimeError("Can't reach the server at " + server) from e
  except ValueError as e:
    raise RuntimeError("That address answered, but it isn't Bradley Connect") from e
  if not isinstance(reply, dict) or not reply.get("token") or not reply.get("device_id"):
    raise RuntimeError("That address answered, but it isn't Bradley Connect")
  return config.save(server=server, token=str(reply["token"]), device_id=str(reply["device_id"]),
                     server_name=str(reply.get("server_name") or ""), paired_at=int(time.time()))  # noqa: TID251 wall-clock


def log_root() -> str:
  from openpilot.common.hardware.hw import Paths
  return Paths.log_root()


def _sort_key(name: str):
  return [part.rjust(10, "0") for part in name.rsplit("--", 1)]


def inventory(root: str | None = None) -> dict:
  root = root or log_root()
  segments = []
  try:
    names = sorted((n for n in os.listdir(root) if "--" in n), key=_sort_key)
  except OSError:
    names = []
  for name in names:
    path = os.path.join(root, name)
    try:
      files = os.listdir(path)
    except OSError:
      continue
    if any(f.endswith(".lock") for f in files):
      continue  # still being recorded
    sizes = {}
    for f in files:
      if f in UPLOADABLE:
        try:
          sizes[f] = os.path.getsize(os.path.join(path, f))
        except OSError:
          pass
    if sizes:
      segments.append({"name": name, "files": sizes})
  sidecars = {}
  from openpilot.starpilot.bradley.steerwatchd import sidecar_dir
  try:
    for f in os.listdir(sidecar_dir()):
      if f.endswith(".json"):
        st = os.stat(os.path.join(sidecar_dir(), f))
        sidecars[f[:-5]] = [st.st_size, int(st.st_mtime)]
  except OSError:
    pass
  return {"segments": segments, "sidecars": sidecars}


def hello_payload() -> dict:
  from opendbc.car.mazda import bradley
  from openpilot.starpilot.bradley import ghost
  payload = {"device": device_info(), "settings": bradley.load(), "ghost_mode": ghost.active(), "learned": {},
             "time": time.time()}  # noqa: TID251 the server checks the device clock
  try:
    usage = shutil.disk_usage(log_root())
    payload["disk"] = {"free": usage.free, "total": usage.total}
  except OSError:
    pass
  try:
    from openpilot.common.params import Params
    from openpilot.starpilot.lateral import bradley_learned
    params = Params()
    for profile in bradley.LATERAL_PROFILES:
      summary = bradley_learned.summarize(bradley_learned.profile_values(params, profile), profile)
      payload["learned"][profile] = {k: v for k, v in summary.items() if k != "bins"} | {
        "bins": [list(b) for b in summary["bins"]]}
  except Exception:
    cloudlog.exception("bradley connect: learned summary failed")
  return payload


def network_ok(sm) -> tuple[bool, str]:
  from openpilot.cereal import log
  ds = sm["deviceState"]
  if ds.networkType not in (log.DeviceState.NetworkType.wifi, log.DeviceState.NetworkType.ethernet):
    return False, "waiting for Wi-Fi"
  if ds.networkMetered:
    return False, "Wi-Fi is metered"
  return True, ""


def sync(client: Client, sm, status: dict) -> int:
  """One pass. Returns the number of files sent."""
  client.json("POST", "/api/device/hello", hello_payload())
  have = inventory()
  plan = client.json("POST", "/api/device/inventory", have, timeout=(8, 120))
  from openpilot.starpilot.bradley.steerwatchd import sidecar_dir
  for route in plan.get("sidecars", []):
    path = os.path.join(sidecar_dir(), os.path.basename(str(route)) + ".json")
    try:
      with open(path, "rb") as f:
        client.request("PUT", f"/api/device/sidecar/{os.path.basename(str(route))}", data=f,
                       headers={"Content-Type": "application/json"}).raise_for_status()
    except FileNotFoundError:
      pass
  uploads = [(str(s), str(f)) for s, f in plan.get("upload", []) if f in UPLOADABLE and "/" not in s and ".." not in s]
  sizes = {(s["name"], f): n for s in have["segments"] for f, n in s["files"].items()}
  left = sum(sizes.get(item, 0) for item in uploads)
  sent = 0
  root = log_root()
  for index, (segment, name) in enumerate(uploads):
    sm.update(0)
    ok, why = network_ok(sm)
    if not ok:
      status.update(state="waiting", message=why)
      break
    config.write_status(**{**status, "state": "syncing", "message": f"uploading {index + 1} of {len(uploads)}",
                           "left": len(uploads) - index, "bytes_left": left})
    path = os.path.join(root, segment, name)
    try:
      with open(path, "rb") as f:
        response = client.request("PUT", f"/api/device/upload/{segment}/{name}", data=f, timeout=(8, 300),
                                  headers={"Content-Type": "application/octet-stream"})
      if response.status_code == 401:
        raise PermissionError("The server no longer knows this device: pair it again")
      response.raise_for_status()
      sent += 1
    except FileNotFoundError:
      pass  # deleted to make room since the inventory
    left -= sizes.get((segment, name), 0)
  return sent


def main() -> None:
  import openpilot.cereal.messaging as messaging
  try:
    os.nice(10)
  except OSError:
    pass
  sm = messaging.SubMaster(["deviceState"])
  status: dict = {"state": "idle", "message": "", "last_ok": 0.0, "sent": 0}
  next_try = 0.0
  backoff = IDLE_PERIOD
  while True:
    sm.update(2000)
    now = time.monotonic()
    cfg = config.load()
    if not config.paired(cfg):
      config.write_status(state="unpaired", message="not set up")
      time.sleep(5)
      continue
    if os.path.exists(config.SYNC_NOW_PATH):
      try:
        os.unlink(config.SYNC_NOW_PATH)
      except OSError:
        pass
      next_try = 0.0
    ok, why = network_ok(sm) if sm.seen["deviceState"] else (False, "starting")
    if not ok:
      config.write_status(**{**status, "state": "waiting", "message": why})
      continue
    if now < next_try:
      config.write_status(**status)
      continue
    try:
      config.write_status(**{**status, "state": "syncing", "message": "checking with the server"})
      sent = sync(Client(cfg), sm, status)
      status.update(state="idle", message="up to date" if sent == 0 else f"sent {sent} files", last_ok=time.time(),  # noqa: TID251 shown as "synced 5 min ago"
                    sent=status.get("sent", 0) + sent, left=0, bytes_left=0)
      backoff = IDLE_PERIOD
      next_try = time.monotonic() + (5.0 if sent else IDLE_PERIOD)  # keep going while there is more
    except PermissionError as e:
      status.update(state="error", message=str(e))
      next_try = time.monotonic() + MAX_BACKOFF
    except (requests.ConnectionError, requests.Timeout):
      status.update(state="unreachable", message="server not reachable")
      next_try = time.monotonic() + backoff
      backoff = min(backoff * 2, MAX_BACKOFF)
    except Exception as e:
      cloudlog.exception("bradley connect: sync failed")
      status.update(state="error", message=str(e)[:120])
      next_try = time.monotonic() + backoff
      backoff = min(backoff * 2, MAX_BACKOFF)
    config.write_status(**status)


if __name__ == "__main__":
  main()
