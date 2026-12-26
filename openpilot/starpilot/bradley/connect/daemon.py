#!/usr/bin/env python3
"""Bradley Connect: bradley_connectd. Syncs drives to your server over unmetered Wi-Fi or Ethernet, with the car off or openpilot
not engaged.

Every minute (or right away after SYNC in Network > Advanced), and only while the car is off, or on with openpilot neither
engaged nor steering (disengaged_ok). It runs all the time but does nothing else meanwhile: engaging stops an upload partway.
With the car on it also waits out startup, heat and low memory, and limits its speed (ONROAD_*). Finished segments of the
drive in progress are sent too: in accessory mode the device stays onroad, so the last drive still counts as in progress.
  1. hello: version, settings, Ghost Mode, free space, and each tune's learned values
  2. inventory: every finished segment and its files, and each drive's steering-watch file
  3. uploads what the server asks for, in its order (qlogs, then qcamera, then rlogs, newest drives first; full video
     only for drives you asked for in the web app), re-checking the car and the network as it goes
The server keeps track of what it has, so an interrupted file is simply resent. The one thing marked on the device is
which segments the server has in full (an xattr the deleter reads: those are deleted first when space runs low).
"""
import hashlib
import hmac
import ipaddress
import os
import secrets
import shutil
import socket
import ssl
import time
import warnings
from urllib.parse import urlsplit

import requests
from requests.adapters import HTTPAdapter
from urllib3.exceptions import InsecureRequestWarning

from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.bradley.connect import config

UPLOADABLE = ("qlog", "qlog.zst", "qlog.bz2", "rlog", "rlog.zst", "rlog.bz2", "qcamera.ts", "fcamera.hevc", "ecamera.hevc",
              "dcamera.hevc")
IDLE_PERIOD = 60.0
CHECK_PERIOD = 0.25  # how often a running upload checks that it may go on
# With the car on, syncing stays out of openpilot's way (see also main: low priority, off the driving cores)
ONROAD_START_DELAY = 30.0  # s for openpilot to start up
ONROAD_HOLD = 10.0  # s to wait after being stopped, so a brief disengagement doesn't start a file over
ONROAD_MAX_TEMP = 85.0  # C; hardwared calls the device overheated at 96
ONROAD_MAX_MEMORY = 85  # %; openpilot raises Low Memory at 90
ONROAD_MAX_RATE = 4 << 20  # bytes/s
STALE = 10.0  # s without a message: its process isn't running, so it isn't driving either
MAX_BACKOFF = 600.0
USER_AGENT = "bradley-connect-device/1"
TLS_PROOF_CONTEXT = "bradley-connect-tls-v1"  # tools/bradley_connect/bradley_connect/device_api.py


def _is_ip(host: str) -> bool:
  try:
    ipaddress.ip_address(host)
    return True
  except ValueError:
    return False


def _system_resolves(host: str) -> bool:
  if not host or _is_ip(host):
    return True
  try:
    return bool(socket.getaddrinfo(host, None))
  except (OSError, UnicodeError):
    return False


class ServerIdentityError(RuntimeError):
  """The server's certificate can't be verified, isn't the pinned one, and the server couldn't prove who it is."""


def cert_problem(error: BaseException) -> bool:
  """Whether a requests error is about the server's certificate (rather than the network or plain-HTTP-on-HTTPS)."""
  seen = set()
  while error is not None and id(error) not in seen:
    seen.add(id(error))
    if isinstance(error, ssl.SSLCertVerificationError):
      return True
    text = str(error)
    if "CERTIFICATE_VERIFY_FAILED" in text or "Fingerprints did not match" in text or "doesn't match" in text:
      return True
    error = error.__cause__ or error.__context__ or next((a for a in getattr(error, "args", ()) if isinstance(a, BaseException)), None)
  return False


class _PinnedAdapter(HTTPAdapter):
  """HTTPS that accepts exactly one certificate, by its SHA-256, whoever signed it and whatever name it carries (no pin:
  the usual checks). `server_name` is sent as the TLS server name (SNI) even when the comma connects by address: a
  reverse proxy on 443 (Nginx Proxy Manager) picks the site by that name and refuses a handshake without one."""

  def __init__(self, pin: str = "", server_name: str | None = None):
    self.pin = pin
    self.server_name = server_name
    super().__init__()

  def _tls_kwargs(self) -> dict:
    kwargs = {"assert_fingerprint": self.pin} if self.pin else {}
    if self.server_name:
      kwargs["server_hostname"] = self.server_name
    return kwargs

  def init_poolmanager(self, *args, **kwargs):
    super().init_poolmanager(*args, **kwargs, **self._tls_kwargs())

  def proxy_manager_for(self, proxy, **proxy_kwargs):
    return super().proxy_manager_for(proxy, **proxy_kwargs, **self._tls_kwargs())


class Client:
  """HTTP to the server, directly or through Tailscale's proxy, whichever answers (remembered).

  HTTPS certificates: a certificate the comma can verify is used as usual. Otherwise (self-signed, or signed by your
  own CA, as on bradley-connect.comma.internal) the comma accepts only the certificate it pinned: the one it paired
  over. When that one changes, the server proves it holds this device's token, over the certificate it now serves,
  before the token is sent, and the new certificate is pinned (server side: device_api.tls_proof).
  """

  def __init__(self, cfg: dict, insecure: bool = False):
    self.base = cfg["server"]
    self.cfg = cfg
    self.token = cfg.get("token") or ""
    self.insecure = insecure  # pairing over a certificate nothing vouches for yet (trust on first use)
    self.session = self._session(cfg.get("pin") or "", with_token=True)
    from openpilot.starpilot.bradley.connect import tailscale
    via_proxy = {"http": tailscale.PROXY, "https": tailscale.PROXY}
    self._tailnet_base: str | None = None
    if not cfg.get("tailscale"):
      self.routes = [None]
    elif config.on_tailnet(self.base) or not _system_resolves(urlsplit(self.base).hostname or ""):
      self.routes = [via_proxy, None]  # a tailnet name, or one only the tailnet's DNS knows (comma.internal)
    else:
      self.routes = [None, via_proxy]

  def _base_for(self, proxies) -> str:
    """Through Tailscale, a name only the tailnet's DNS knows is looked up with Tailscale's resolver (the proxy can't:
    tailscale.py) and the server is reached by its address. Certificates are pinned or proved, never checked by name,
    so that changes nothing about trust."""
    if proxies is None:
      return self.base
    if self._tailnet_base is None:
      parts = urlsplit(self.base)
      host = parts.hostname or ""
      if "." in host and not host.endswith(".ts.net") and not _is_ip(host):
        from openpilot.starpilot.bradley.connect import tailscale
        ip = tailscale.resolve(host)
        if ip:
          self._tailnet_base = parts._replace(netloc=ip + (f":{parts.port}" if parts.port else "")).geturl()
        else:
          cloudlog.warning("bradley connect: tailscale DNS failed to resolve %s", host)
          return self.base
      else:
        self._tailnet_base = self.base
    return self._tailnet_base

  def _session(self, pin: str, with_token: bool) -> requests.Session:
    session = requests.Session()
    session.trust_env = False
    session.headers.update({"User-Agent": USER_AGENT})
    if with_token and self.token:
      session.headers["Authorization"] = f"Bearer {self.token}"
    host = urlsplit(self.base).hostname or ""
    server_name = host if host and not _is_ip(host) else None
    if pin and not self.insecure:
      session.mount("https://", _PinnedAdapter(pin, server_name))
      session.verify = False  # the pin replaces the CA check (and the name check)
    else:
      if server_name:
        session.mount("https://", _PinnedAdapter("", server_name))
      if self.insecure:
        session.verify = False
    return session

  @property
  def pin(self) -> str:
    return self.cfg.get("pin") or ""

  def _send(self, session: requests.Session, method: str, path: str, timeout, **kwargs) -> requests.Response:
    error: Exception | None = None
    fallback: requests.Response | None = None
    caller_headers = dict(kwargs.pop("headers", None) or {})  # every route gets them, not just the first
    for proxies in list(self.routes):
      try:
        body = kwargs.get("data")
        if hasattr(body, "seek"):
          body.seek(0)
        base = self._base_for(proxies)
        headers = dict(caller_headers)
        if base != self.base:  # reached by address: still ask for the site by its name (virtual hosts)
          headers.setdefault("Host", urlsplit(self.base).netloc)
        with warnings.catch_warnings():
          warnings.simplefilter("ignore", InsecureRequestWarning)  # pinned or proved: not unchecked
          response = session.request(method, base + path, proxies=proxies, timeout=timeout, headers=headers or None,
                                     **kwargs)
        if proxies is not None and response.status_code == 502 and len(self.routes) > 1 and proxies is not self.routes[-1]:
          fallback = response  # Tailscale's proxy answers a failed dial with 502: try the other route, else report it
          continue
        if proxies is not self.routes[0]:  # use the route that worked first next time
          self.routes.remove(proxies)
          self.routes.insert(0, proxies)
        return response
      except requests.exceptions.SSLError as e:
        if cert_problem(e):
          raise  # the same certificate on every route: settle it once, in request()
        error = e
      except (requests.ConnectionError, requests.Timeout) as e:
        error = e
    if fallback is not None:
      return fallback
    raise error if error is not None else requests.ConnectionError("no route to the server")

  def request(self, method: str, path: str, timeout=(8, 60), **kwargs) -> requests.Response:
    try:
      return self._send(self.session, method, path, timeout, **kwargs)
    except requests.exceptions.SSLError as e:
      if not (self.base.startswith("https://") and cert_problem(e) and self.token and self.cfg.get("device_id")):
        raise
      self._prove()
    return self._send(self.session, method, path, timeout, **kwargs)

  def _prove(self) -> None:
    """The certificate is new to this device: pin it only if the server proves it holds this device's token."""
    nonce = secrets.token_hex(16)
    probe = self._session("", with_token=False)
    probe.verify = False  # whatever certificate it is; nothing secret is sent and the proof decides
    try:
      reply = self._send(probe, "POST", "/api/device/tls", (8, 20),
                         json={"device_id": self.cfg["device_id"], "nonce": nonce}).json()
      fp, proof = str(reply.get("fingerprint") or "").lower(), str(reply.get("proof") or "")
    except (requests.RequestException, ValueError, AttributeError):
      fp, proof = "", ""
    key = hashlib.sha256(self.token.encode()).hexdigest().encode()  # the server keeps only this hash
    expected = hmac.new(key, f"{TLS_PROOF_CONTEXT}\n{nonce}\n{fp}".encode(), hashlib.sha256).hexdigest()
    if len(fp) != 64 or not hmac.compare_digest(expected, proof):
      raise ServerIdentityError("The server's certificate changed and it could not prove it is your server. "
                                "If you replaced the server, pair again.")
    self.cfg = {**self.cfg, "pin": fp}
    saved = config.load()
    if saved["server"] == self.base and saved["token"] == self.token:
      config.save(pin=fp)
    self.session = self._session(fp, with_token=True)
    try:
      cloudlog.warning(f"bradley connect: server certificate changed; pinned {fp}")
    except Exception:
      pass  # logging must not undo a proved pin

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
  """Trade the server's pairing code for this device's token. Returns the saved config. Raises with a readable message.

  `server` is what was typed: a bare name tries https:// first, then http://<name>:8640. Over a certificate the comma
  can't verify, it pairs anyway and pins the certificate the server says it serves (trust on first use: the same
  trust as pairing over plain HTTP, and from then on only that certificate, or one the server proves, is accepted)."""
  try:
    candidates = config.server_candidates(server)
  except ValueError as e:
    raise RuntimeError(str(e)) from e
  body = {"code": code.strip().upper().replace(" ", ""), "name": "comma", **device_info()}
  tailscale = config.load()["tailscale"]
  unreachable: list[str] = []
  not_bc: list[str] = []
  for base in candidates:
    pin = ""
    try:
      try:
        reply = Client({"server": base, "token": "", "tailscale": tailscale}).json("POST", "/api/device/pair", body,
                                                                                    timeout=(8, 20))
      except requests.exceptions.SSLError as e:
        if not cert_problem(e):
          raise
        reply = Client({"server": base, "token": "", "tailscale": tailscale}, insecure=True).json(
          "POST", "/api/device/pair", body, timeout=(8, 20))
        pin = str(reply.get("tls_fingerprint") or "").lower() if isinstance(reply, dict) else ""
        if len(pin) != 64:
          raise RuntimeError("The server's certificate can't be checked, and the server didn't say which one it uses. "
                             "Is this Bradley Connect?") from e
    except requests.HTTPError as e:
      status = e.response.status_code if e.response is not None else 0
      if status in (502, 504):  # a proxy (Tailscale's, or the server's) couldn't reach it this way: try the next address
        unreachable.append(f"{base} answered {status}")
        continue
      raise RuntimeError("That pairing code is wrong or expired" if status in (400, 403, 404) else f"Server error {status}") from e
    except (requests.ConnectionError, requests.Timeout):
      continue  # try the next address
    except ValueError:
      not_bc.append(base)  # something else on that port (e.g. a reverse proxy's default page): try the next
      continue
    if not isinstance(reply, dict) or not reply.get("token") or not reply.get("device_id"):
      not_bc.append(base)
      continue
    return config.save(server=base, token=str(reply["token"]), device_id=str(reply["device_id"]), pin=pin,
                       server_name=str(reply.get("server_name") or ""), paired_at=int(time.time()))  # noqa: TID251 wall-clock
  if not_bc and len(not_bc) == len(candidates):
    raise RuntimeError("That address answered, but it isn't Bradley Connect")
  hint = "" if tailscale else " If it is only on your tailnet, turn on Tailscale on this screen first."
  if not_bc:
    hint += " (" + "; ".join(f"{b} answered, but isn't Bradley Connect" for b in not_bc) + ".)"
  host = urlsplit(candidates[0]).hostname or ""
  if tailscale and "." in host and not _is_ip(host) and not host.endswith(".ts.net") and not _system_resolves(host):
    from openpilot.starpilot.bradley.connect import tailscale as ts
    ip = ts.resolve(host)
    if ip is None:
      hint += (f" Neither this Wi-Fi's DNS nor Tailscale's knows {host}: use the server's Tailscale address instead "
               f"(e.g. {config.SUGGESTED_SERVER}), or have the tailnet's DNS answer for it.")
    elif ipaddress.ip_address(ip) not in ipaddress.ip_network("100.64.0.0/10"):
      hint += (f" Tailscale's DNS gives {host} = {ip}, an address on another network: the comma reaches it over "
               f"Tailscale only through a subnet router. Use the server's Tailscale address (e.g. {config.SUGGESTED_SERVER}).")
    else:
      hint += f" Tailscale's DNS gives {host} = {ip}, which didn't answer on that port."
  if unreachable:
    hint += " (" + "; ".join(unreachable) + ".) If the server is published on its own port, add it, e.g. comma.internal:8444."
  raise RuntimeError("Can't reach the server at " + " or ".join(candidates) + "." + hint)


def log_root() -> str:
  from openpilot.common.hardware.hw import Paths
  return Paths.log_root()


def _sort_key(name: str):
  return [part.rjust(10, "0") for part in name.rsplit("--", 1)]


def inventory(root: str | None = None, skip_route: str = "") -> dict:
  """Finished segments and steering-watch files. skip_route: the drive in progress, whose steering-watch file is still
  growing; its finished segments are included."""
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
      if f.endswith(".json") and f[:-5] != skip_route:
        st = os.stat(os.path.join(sidecar_dir(), f))
        sidecars[f[:-5]] = [st.st_size, int(st.st_mtime)]
  except OSError:
    pass
  return {"segments": segments, "sidecars": sidecars}


def mark_synced(names, root: str | None = None) -> int:
  """Tag the segments the server says it has everything for, so the deleter removes them before unsynced ones
  (system/loggerd/deleter.py). Only ever set, never cleared: the server's copy doesn't go away. Returns how many
  were newly tagged."""
  from openpilot.system.loggerd.synced_attr import SYNCED_ATTR_NAME, SYNCED_ATTR_VALUE
  root = root or log_root()
  tagged = 0
  for name in names if isinstance(names, list) else []:
    name = str(name)
    if "--" not in name or "/" in name or name.startswith("."):
      continue
    path = os.path.join(root, name)
    try:
      if os.getxattr(path, SYNCED_ATTR_NAME, follow_symlinks=False) == SYNCED_ATTR_VALUE:
        continue
    except OSError:
      pass  # not tagged yet (or no such segment: the set below fails too)
    try:
      if os.path.isdir(path) and not os.path.islink(path):
        os.setxattr(path, SYNCED_ATTR_NAME, SYNCED_ATTR_VALUE, follow_symlinks=False)
        tagged += 1
    except OSError:
      pass  # deleted meanwhile, or a filesystem without user xattrs: the deleter keeps its usual order
  return tagged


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


def disengaged_ok(sm) -> tuple[bool, str]:
  """The car is off, or on with openpilot neither engaged nor steering (Always On Lateral).

  The valid flags don't matter: in accessory mode part of the car's CAN is silent, which marks aolAxisState invalid for
  as long as it lasts, but what it says about engagement still holds."""
  if not sm["deviceState"].started:
    return True, ""
  now = time.monotonic()
  recent = {s for s in ("selfdriveState", "aolAxisState") if sm.seen[s] and now - sm.recv_time[s] < STALE}
  ss, axis = sm["selfdriveState"], sm["aolAxisState"]
  if "selfdriveState" in recent and (ss.enabled or ss.active):
    return False, "paused while openpilot is engaged"
  if "aolAxisState" in recent and (axis.lateralActive or axis.longitudinalActive):
    return False, "paused while openpilot is steering"
  return True, ""


def load_ok(sm) -> tuple[bool, str]:
  """With the car on: openpilot has started up and the device has heat and memory to spare."""
  from openpilot.cereal import log
  ds = sm["deviceState"]
  if not ds.started:
    return True, ""
  if time.monotonic() - ds.startedMonoTime * 1e-9 < ONROAD_START_DELAY:
    return False, "waiting for openpilot to start"
  if ds.thermalStatus != log.DeviceState.ThermalStatus.ok or ds.maxTempC > ONROAD_MAX_TEMP:
    return False, "paused while the device is hot"
  if ds.memoryUsagePercent > ONROAD_MAX_MEMORY:
    return False, "paused while memory is low"
  return True, ""


def quiet_ok(sm) -> tuple[bool, str]:
  ok, why = disengaged_ok(sm)
  return load_ok(sm) if ok else (ok, why)


def may_sync(sm) -> tuple[bool, str]:
  if not sm.seen["deviceState"]:
    return False, "starting"
  ok, why = quiet_ok(sm)
  return network_ok(sm) if ok else (ok, why)


def route_in_progress(sm) -> str:
  if not sm["deviceState"].started:
    return ""
  from openpilot.common.params import Params
  return str(Params().get("CurrentRoute") or "")


class Paused(Exception):
  """openpilot engaged or started steering, the device got busy or hot, or the network changed during an upload."""


class GuardedFile:
  """A file being uploaded that stops, between chunks, once syncing is no longer allowed."""

  def __init__(self, f, sm):
    self.f, self.sm, self.checked = f, sm, time.monotonic()

  def __len__(self) -> int:  # requests: the Content-Length
    return os.fstat(self.f.fileno()).st_size

  def read(self, size: int = -1) -> bytes:
    now = time.monotonic()
    if now - self.checked >= CHECK_PERIOD:
      self.checked = now
      self.sm.update(0)
      ok, why = may_sync(self.sm)
      if not ok:
        raise Paused(why)
    data = self.f.read(size)
    if self.sm["deviceState"].started:
      time.sleep(len(data) / ONROAD_MAX_RATE)
    return data

  def seek(self, *args) -> int:
    return self.f.seek(*args)

  def tell(self) -> int:
    return self.f.tell()


def sync(client: Client, sm, status: dict) -> int:
  """One pass. Returns the number of files sent. Raises Paused when the car or the network no longer allows it."""
  client.json("POST", "/api/device/hello", hello_payload())
  have = inventory(skip_route=route_in_progress(sm))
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
  mark_synced(plan.get("synced", []))
  uploads = [(str(s), str(f)) for s, f in plan.get("upload", []) if f in UPLOADABLE and "/" not in s and ".." not in s]
  sizes = {(s["name"], f): n for s in have["segments"] for f, n in s["files"].items()}
  left = sum(sizes.get(item, 0) for item in uploads)
  sent = 0
  root = log_root()
  for index, (segment, name) in enumerate(uploads):
    sm.update(0)
    ok, why = may_sync(sm)
    if not ok:
      raise Paused(why)
    config.write_status(**{**status, "state": "syncing", "message": f"uploading {index + 1} of {len(uploads)}",
                           "left": len(uploads) - index, "bytes_left": left})
    path = os.path.join(root, segment, name)
    try:
      with open(path, "rb") as f:
        response = client.request("PUT", f"/api/device/upload/{segment}/{name}", data=GuardedFile(f, sm), timeout=(8, 300),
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
  from openpilot.common.realtime import set_core_affinity
  try:
    os.nice(10)
  except OSError:
    pass
  set_core_affinity([0, 1, 2])  # driving runs on the others
  # wakes at deviceState's 2 Hz; the others are only looked at
  sm = messaging.SubMaster(["deviceState", "selfdriveState", "aolAxisState"], poll="deviceState")
  status: dict = {"state": "idle", "message": "", "last_ok": 0.0, "sent": 0}
  next_try = 0.0
  backoff = IDLE_PERIOD
  prefs_set, prefs_tried = False, -1e9
  ts_checked = -1e9
  paused = ""
  hold_until = 0.0
  while True:
    sm.update(2000)
    now = time.monotonic()
    if sm.seen["deviceState"]:
      ok, why = quiet_ok(sm)
      if not ok:
        hold_until = now + ONROAD_HOLD
      elif sm["deviceState"].started and now < hold_until:
        ok, why = False, paused or status["message"]
      if not ok:  # engaged, or no room for it: no files, no network, no Tailscale calls
        if why != paused:
          config.write_status(**{**status, "state": "waiting", "message": why})
        paused = why
        time.sleep(1)
        continue
    paused = ""
    cfg = config.load()
    if now - ts_checked > 30.0:  # for the home tile: "TS DOWN" vs "NO SERVER"
      ts_checked = now
      if cfg["tailscale"]:
        try:
          from openpilot.starpilot.bradley.connect import tailscale
          status["ts"] = tailscale.status().get("state", "")
        except Exception:
          status["ts"] = "error"
      else:
        status.pop("ts", None)
    if cfg["tailscale"] and (not prefs_set or status.get("ts") in ("starting", "error")) and now - prefs_tried > 60.0:
      from openpilot.starpilot.bradley.connect import tailscale
      prefs_tried = now
      prefs_set = tailscale.apply_prefs()  # nodes signed in before the tailnet's DNS and routes were accepted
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
    ok, why = may_sync(sm)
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
    except Paused as e:
      status.update(state="waiting", message=str(e))
      next_try = 0.0  # carry on as soon as it may
      hold_until = time.monotonic() + ONROAD_HOLD
    except (PermissionError, ServerIdentityError) as e:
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
