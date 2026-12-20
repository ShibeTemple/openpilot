"""Bradley Connect: Tailscale on the comma, in userspace mode.

Everything lives in /data/tailscale, which survives OS updates; the read-only system partition is not touched:
  tailscale, tailscaled   the official static binaries from pkgs.tailscale.com, checked against the published SHA-256
  state/                  this node's identity (tailscaled.state)
tailscaled runs with --tun=userspace-networking: no kernel tunnel, and no route or DNS changes for the rest of the
system. Programs reach the tailnet only through its proxy on 127.0.0.1:1055 (HTTP and SOCKS5), which Bradley Connect
uses. From the tailnet, SSH to the device's Tailscale address reaches its sshd.

Names that only the tailnet knows (bradley-connect.comma.internal, served by a DNS server on the tailnet): the proxy
itself only resolves tailnet addresses and MagicDNS names, and sends anything else to the system's DNS. So resolve()
asks Tailscale's own resolver (100.100.100.100, over TCP through the SOCKS5 proxy), which follows the tailnet's DNS
settings when accept-dns is on. In userspace mode accept-dns and accept-routes change nothing for the rest of the
system: no resolv.conf, no routes (tailscaled installs no OS DNS configurator in this mode). They only shape what the
proxy can reach: names from the tailnet's DNS, and subnets behind a subnet router.
Sign-in: the device shows Tailscale's login link as a QR code; open it on your phone and approve the device.

Hooks (tag "Bradley's menu"): system/manager/process_config.py runs tailscaled.main() as bradley_tailscaled while
should_run() is true; selfdrive/ui/layouts/settings/bradley_network.py has the Network > Advanced rows.
"""
import hashlib
import ipaddress
import json
import os
import platform
import secrets
import shutil
import socket
import struct
import subprocess
import tarfile
import tempfile
import threading
import time

from openpilot.starpilot.bradley.connect import config

PROXY = "http://127.0.0.1:1055"
PROXY_LISTEN = "127.0.0.1:1055"
SOCKS = ("127.0.0.1", 1055)
TAILSCALE_DNS = "100.100.100.100"
TAILNET_PREFS = ("--accept-dns=true", "--accept-routes=true")  # see the module docstring
PACKAGES = "https://pkgs.tailscale.com/stable/"
PACKAGES_HOST = "pkgs.tailscale.com"
# When the network's own DNS doesn't answer (a hotspot or Wi-Fi that just joined, a captive DNS), the download asks
# these directly. The download is still checked against Tailscale's HTTPS certificate and published SHA-256.
PUBLIC_DNS = ("1.1.1.1", "8.8.8.8", "9.9.9.9")
DNS_RETRY_S = 2.0
ARCH = {"aarch64": "arm64", "arm64": "arm64", "x86_64": "amd64", "amd64": "amd64"}


def root() -> str:
  return os.path.join(os.path.dirname(config.path()), "tailscale")


def binary(name: str) -> str:
  return os.path.join(root(), name)


def socket_path() -> str:
  return os.path.join(root(), "tailscaled.sock")


def installed() -> bool:
  return all(os.access(binary(n), os.X_OK) for n in ("tailscale", "tailscaled"))


_should_run = {"t": -10.0, "value": False}


def should_run(started, params, CP) -> bool:
  """process_config: run tailscaled while Tailscale is on in Network > Advanced (re-read every 5 s)."""
  now = time.monotonic()
  if now - _should_run["t"] >= 5.0:
    try:
      _should_run["value"] = bool(config.load()["tailscale"]) and installed()
    except Exception:
      _should_run["value"] = False
    _should_run["t"] = now
  return _should_run["value"]


def daemon_args() -> list[str]:
  return [binary("tailscaled"), "--tun=userspace-networking", f"--statedir={os.path.join(root(), 'state')}",
          f"--socket={socket_path()}", f"--outbound-http-proxy-listen={PROXY_LISTEN}", f"--socks5-server={PROXY_LISTEN}",
          "--port=41641"]


def _cli(*args, timeout: float = 5.0) -> subprocess.CompletedProcess:
  return subprocess.run([binary("tailscale"), f"--socket={socket_path()}", *args], capture_output=True, text=True,
                        timeout=timeout, check=False)


def status() -> dict:
  """{'state': not_installed | off | starting | needs_login | running | error, 'url', 'name', 'ip', 'message'}"""
  if not installed():
    return {"state": "not_installed"}
  if not config.load()["tailscale"]:
    return {"state": "off"}
  try:
    result = _cli("status", "--json", timeout=4.0)
    data = json.loads(result.stdout or "{}")
  except (OSError, subprocess.TimeoutExpired, ValueError):
    return {"state": "starting"}
  backend = data.get("BackendState", "")
  me = data.get("Self") or {}
  ips = me.get("TailscaleIPs") or []
  out = {"name": (me.get("DNSName") or "").rstrip("."), "ip": next((ip for ip in ips if "." in ip), ""),
         "url": data.get("AuthURL") or ""}
  if backend == "Running":
    out["state"] = "running"
  elif backend in ("NeedsLogin", "NeedsMachineAuth"):
    out["state"] = "needs_login"
    out["message"] = "Approve the device in the Tailscale admin console" if backend == "NeedsMachineAuth" else ""
  elif backend in ("Starting", "NoState", ""):
    out["state"] = "starting"
  else:
    out["state"] = "off" if backend == "Stopped" else "error"
    out["message"] = backend
  return out


def hostname() -> str:
  try:
    from openpilot.common.hardware import HARDWARE
    serial = "".join(c for c in (HARDWARE.get_serial() or "") if c.isalnum()).lower()
    return f"comma-{serial[-6:]}" if serial else "comma"
  except Exception:
    return "comma"


def login() -> None:
  """Start `tailscale up`; it waits for the browser approval, and status() shows its login link meanwhile."""
  subprocess.Popen([binary("tailscale"), f"--socket={socket_path()}", "up", f"--hostname={hostname()}",
                    *TAILNET_PREFS, "--timeout=600s"],
                   stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)


def apply_prefs() -> bool:
  """For a device signed in before TAILNET_PREFS: set them on the running node. True once they are set."""
  try:
    return _cli("set", *TAILNET_PREFS, timeout=10.0).returncode == 0
  except (OSError, subprocess.TimeoutExpired):
    return False


def _recv_exact(sock: socket.socket, n: int) -> bytes:
  data = b""
  while len(data) < n:
    chunk = sock.recv(n - len(data))
    if not chunk:
      raise OSError("connection closed")
    data += chunk
  return data


def _socks_connect(host: str, port: int, timeout: float) -> socket.socket:
  sock = socket.create_connection(SOCKS, timeout=timeout)
  try:
    sock.sendall(b"\x05\x01\x00")  # SOCKS5, no authentication
    if _recv_exact(sock, 2) != b"\x05\x00":
      raise OSError("SOCKS5 proxy refused")
    sock.sendall(b"\x05\x01\x00\x01" + socket.inet_aton(host) + struct.pack(">H", port))
    head = _recv_exact(sock, 4)
    if head[1] != 0:
      raise OSError(f"SOCKS5 connect failed ({head[1]})")
    if head[3] == 1:
      bound = 4
    elif head[3] == 4:
      bound = 16
    elif head[3] == 3:
      bound = _recv_exact(sock, 1)[0]
    else:
      raise OSError("SOCKS5 reply not understood")
    _recv_exact(sock, bound + 2)  # the proxy's bound address and port
    return sock
  except BaseException:
    sock.close()
    raise


def dns_query(name: str) -> tuple[int, bytes]:
  qid = secrets.randbits(16)
  labels = b"".join(bytes([len(p)]) + p.encode("idna") for p in name.rstrip(".").split("."))
  return qid, struct.pack(">HHHHHH", qid, 0x0100, 1, 0, 0, 0) + labels + b"\x00" + struct.pack(">HH", 1, 1)


def _skip_name(msg: bytes, i: int) -> int:
  while True:
    length = msg[i]
    if length == 0:
      return i + 1
    if length & 0xC0 == 0xC0:
      return i + 2
    i += 1 + length


def dns_answer(msg: bytes, qid: int | None) -> str | None:
  """The first A record in a DNS reply (CNAMEs before it are followed by the server's own answer section)."""
  if len(msg) < 12:
    return None
  rid, flags, qd, an = struct.unpack(">HHHH", msg[:8])
  if (qid is not None and rid != qid) or flags & 0x000F:  # wrong reply, or an error (NXDOMAIN, SERVFAIL, ...)
    return None
  i = 12
  for _ in range(qd):
    i = _skip_name(msg, i) + 4
  for _ in range(an):
    i = _skip_name(msg, i)
    rtype, rclass, _ttl, length = struct.unpack(">HHIH", msg[i:i + 10])
    i += 10
    if rtype == 1 and rclass == 1 and length == 4:
      return socket.inet_ntoa(msg[i:i + 4])
    i += length
  return None


def _localapi_dns(name: str, timeout: float) -> str | None:
  """tailscaled's own resolver (split DNS included), over its LocalAPI: what `tailscale dns query` asks (1.76+)."""
  import base64
  import http.client
  import urllib.parse

  class _Unix(http.client.HTTPConnection):
    def connect(self):
      self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
      self.sock.settimeout(timeout)
      self.sock.connect(socket_path())

  conn = _Unix("local-tailscaled.sock", timeout=timeout)
  try:
    conn.request("GET", "/localapi/v0/dns-query?" + urllib.parse.urlencode({"name": name, "type": "A"}),
                 headers={"Host": "local-tailscaled.sock"})
    response = conn.getresponse()
    if response.status != 200:
      return None
    reply = json.loads(response.read())
  finally:
    conn.close()
  raw = reply.get("bytes", reply.get("Bytes")) if isinstance(reply, dict) else None
  if not isinstance(raw, str):
    return None
  return dns_answer(base64.b64decode(raw), None)


def _cli_dns(name: str, timeout: float) -> str | None:
  """`tailscale dns query <name> A`: the answer lines start with the name."""
  out = _cli("dns", "query", name, "A", timeout=timeout)
  if out.returncode != 0:
    return None
  for line in out.stdout.splitlines():
    fields = line.split()
    if fields and fields[0].rstrip(".").lower() == name.rstrip(".").lower():
      for field in reversed(fields):
        try:
          if ipaddress.ip_address(field).version == 4:
            return field
        except ValueError:
          continue
  return None


def resolve(name: str, timeout: float = 5.0) -> str | None:
  """An IPv4 address for name from Tailscale's resolver (the tailnet's DNS settings), or None.

  2026-12-09 on the comma: DNS to 100.100.100.100 through the SOCKS5 proxy found nothing for comma.internal although the
  tailnet sends .internal to the server's DNS, while the server's Tailscale address paired. So tailscaled's LocalAPI
  (its own resolver) comes first, then the CLI, then the SOCKS5 path."""
  try:
    ipaddress.ip_address(name)
    return name
  except ValueError:
    pass
  for ask in (_localapi_dns, _cli_dns):
    try:
      ip = ask(name, timeout)
      if ip:
        return ip
    except (OSError, ValueError, KeyError, IndexError, struct.error, UnicodeError, subprocess.TimeoutExpired):
      pass
  try:
    qid, query = dns_query(name)
    with _socks_connect(TAILSCALE_DNS, 53, timeout) as sock:
      sock.settimeout(timeout)
      sock.sendall(struct.pack(">H", len(query)) + query)
      size = struct.unpack(">H", _recv_exact(sock, 2))[0]
      return dns_answer(_recv_exact(sock, size), qid)
  except (OSError, ValueError, IndexError, struct.error, UnicodeError):
    return None


def public_lookup(name: str, servers=PUBLIC_DNS, timeout: float = 3.0) -> str | None:
  """An IPv4 address for name straight from public DNS servers (UDP, then TCP), bypassing the system resolver."""
  for server in servers:
    qid, query = dns_query(name)
    try:
      with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(timeout)
        sock.sendto(query, (server, 53))
        answer = dns_answer(sock.recv(4096), qid)
        if answer:
          return answer
    except OSError:
      pass
    try:
      with socket.create_connection((server, 53), timeout=timeout) as sock:
        sock.settimeout(timeout)
        sock.sendall(struct.pack(">H", len(query)) + query)
        size = struct.unpack(">H", _recv_exact(sock, 2))[0]
        answer = dns_answer(_recv_exact(sock, size), qid)
        if answer:
          return answer
    except (OSError, IndexError, struct.error):
      pass
  return None


class _DownloadLookup:
  """While installing: if the system can't look up pkgs.tailscale.com, wait once and retry, then ask public DNS.
  Only that name is touched; every other lookup in the process goes to the original resolver unchanged."""

  def __init__(self, host: str = PACKAGES_HOST):
    self.host = host
    self.address: str | None = None

  def __enter__(self):
    real = self.real = socket.getaddrinfo

    def getaddrinfo(host, *args, **kwargs):
      if not (isinstance(host, str) and host.rstrip(".").lower() == self.host):
        return real(host, *args, **kwargs)
      if self.address is not None:
        return real(self.address, *args, **kwargs)
      try:
        return real(host, *args, **kwargs)
      except socket.gaierror:
        time.sleep(DNS_RETRY_S)
      try:
        return real(host, *args, **kwargs)
      except socket.gaierror:
        address = public_lookup(self.host)
        if address is None:
          raise
        self.address = address
        return real(address, *args, **kwargs)

    self.ours = getaddrinfo
    socket.getaddrinfo = getaddrinfo
    return self

  def __exit__(self, *exc):
    if socket.getaddrinfo is self.ours:  # leave a wrapper someone added since alone
      socket.getaddrinfo = self.real
    return False


def install_error(e: BaseException) -> str:
  """What the install dialog says: short enough to read on the device."""
  import requests
  text = str(e)
  if isinstance(e, requests.ConnectionError):
    if "NameResolution" in text or "resolve" in text:
      return ("Can't look up pkgs.tailscale.com: this network's DNS isn't answering, and public DNS (1.1.1.1, 8.8.8.8) "
              "is blocked too. Check the comma has internet (a hotspot may need a moment), then try again.")
    return "Can't reach pkgs.tailscale.com. Check the comma has internet, then try again."
  if isinstance(e, requests.Timeout):
    return "pkgs.tailscale.com didn't answer in time. Try again."
  return text[:200]


def logout() -> None:
  try:
    _cli("logout", timeout=10.0)
  except (OSError, subprocess.TimeoutExpired):
    pass


def install(progress=None) -> str:
  """Download the latest stable static build into /data/tailscale. Returns the version. Raises on any failure."""
  with _DownloadLookup():
    return _install(progress)


def _install(progress=None) -> str:
  import requests
  arch = ARCH.get(platform.machine().lower())
  if arch is None:
    raise RuntimeError(f"No Tailscale build for {platform.machine()}")
  index = requests.get(PACKAGES, params={"mode": "json"}, timeout=15)
  index.raise_for_status()
  info = index.json()
  name = (info.get("Tarballs") or {}).get(arch)
  version = info.get("TarballsVersion") or ""
  if not name or not name.endswith(".tgz") or "/" in name:
    raise RuntimeError("Tailscale's download list has no build for this device")
  digest = requests.get(PACKAGES + name + ".sha256", timeout=15)
  digest.raise_for_status()
  expected = digest.text.split()[0].strip().lower()
  os.makedirs(root(), exist_ok=True)
  work = tempfile.mkdtemp(prefix=".install-", dir=root())
  try:
    archive = os.path.join(work, name)
    sha = hashlib.sha256()
    with requests.get(PACKAGES + name, stream=True, timeout=30) as response:
      response.raise_for_status()
      total = int(response.headers.get("Content-Length") or 0)
      done = 0
      with open(archive, "wb") as f:
        for chunk in response.iter_content(1 << 20):
          f.write(chunk)
          sha.update(chunk)
          done += len(chunk)
          if progress is not None and total:
            progress(done / total)
    if sha.hexdigest() != expected:
      raise RuntimeError("Tailscale download failed its checksum")
    with tarfile.open(archive) as tar:
      for member in tar.getmembers():
        base = os.path.basename(member.name)
        if base in ("tailscale", "tailscaled") and member.isfile():
          source = tar.extractfile(member)
          if source is None:
            continue
          target = os.path.join(work, base)
          with open(target, "wb") as out:
            shutil.copyfileobj(source, out)
          os.chmod(target, 0o755)
    for base in ("tailscale", "tailscaled"):
      if not os.path.isfile(os.path.join(work, base)):
        raise RuntimeError("Tailscale download is missing " + base)
    for base in ("tailscale", "tailscaled"):
      os.replace(os.path.join(work, base), binary(base))
    return version
  finally:
    shutil.rmtree(work, ignore_errors=True)


class StatusPoller:
  """Keeps status() fresh off the UI thread while something asks for it."""

  def __init__(self, period: float = 3.0):
    self.period = period
    self.value: dict = {"state": "not_installed" if not installed() else "starting"}
    self.message = ""  # install / login progress for the UI
    self._asked = 0.0
    self._thread = None
    self._lock = threading.Lock()

  def get(self) -> dict:
    self._asked = time.monotonic()
    with self._lock:
      if self._thread is None or not self._thread.is_alive():
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
    return self.value

  def _run(self) -> None:
    while time.monotonic() - self._asked < 15.0:
      try:
        self.value = status()
      except Exception as e:
        self.value = {"state": "error", "message": str(e)}
      time.sleep(self.period)
