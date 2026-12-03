"""Bradley Connect: Tailscale on the comma, in userspace mode.

Everything lives in /data/tailscale, which survives OS updates; the read-only system partition is not touched:
  tailscale, tailscaled   the official static binaries from pkgs.tailscale.com, checked against the published SHA-256
  state/                  this node's identity (tailscaled.state)
tailscaled runs with --tun=userspace-networking: no kernel tunnel, and no route or DNS changes for the rest of the
system. Programs reach the tailnet only through its proxy on 127.0.0.1:1055 (HTTP and SOCKS5), which Bradley Connect
uses. From the tailnet, SSH to the device's Tailscale address reaches its sshd.
Sign-in: the device shows Tailscale's login link as a QR code; open it on your phone and approve the device.

Hooks (tag "Bradley's menu"): system/manager/process_config.py runs tailscaled.main() as bradley_tailscaled while
should_run() is true; selfdrive/ui/layouts/settings/bradley_network.py has the Network > Advanced rows.
"""
import hashlib
import json
import os
import platform
import shutil
import subprocess
import tarfile
import tempfile
import threading
import time

from openpilot.starpilot.bradley.connect import config

PROXY = "http://127.0.0.1:1055"
PROXY_LISTEN = "127.0.0.1:1055"
PACKAGES = "https://pkgs.tailscale.com/stable/"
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
                    "--accept-dns=false", "--accept-routes=false", "--timeout=600s"],
                   stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)


def logout() -> None:
  try:
    _cli("logout", timeout=10.0)
  except (OSError, subprocess.TimeoutExpired):
    pass


def install(progress=None) -> str:
  """Download the latest stable static build into /data/tailscale. Returns the version. Raises on any failure."""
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
