"""Bradley's menu: Ghost Mode. The device never contacts comma.ai.

On by default on this branch; Network > Advanced Network Settings > Ghost Mode turns it off (at the next reboot).

Stopped:
  - comma: registration (pilotauth), athena (remote access, log streaming), drive uploads, prime / pairing / Firehose
    checks, comma's navigation and AGPS proxies, OS images from comma's CDN (commadist), upload blob storage
  - Konik (the other comma-connect style service)
  - StarPilot's own telemetry: usage statistics (stats.firestar.link) and crash reports (bugsink.firestar.link).
    Crash reports are still written to the device (<log root>/crash).
Left alone: GitHub (software updates), Hugging Face (driving models, sounds), StarPilot's OS-image mirror,
Galaxy (StarPilot's opt-in remote access), weather, maps, u-blox AssistNow with your own token, and Bradley Connect.

How, decided once per manager start so every process agrees until the next reboot:
  - manager_init sets STARPILOT_CLOUD_DISABLED, which StarPilot's registration, API client and manager already honour
    (no pilotauth, no athenad, no uploader; api_get raises before opening a socket)
  - usage_stats is not started and the crash reporter is not initialised
  - a resolver guard refuses the blocked names in the manager and in every Python process it forks, so a path missed
    here fails as if offline instead of reaching comma
Nothing is deleted on comma's side: a dongle ID registered before stays in comma's records, and drives uploaded before
stay in your comma connect account. The device just stops talking to them.

Hooks (single lines tagged "Bradley's menu"):
  - system/manager/manager.py, manager_init before register():  ghost.apply_at_boot(params)
  - system/manager/manager.py, manager_thread ignore list:       ghost.blocked_processes()
  - system/manager/process.py, launcher before sentry.init:      ghost.install_guard()
  - system/sentry.py, init:                                       no crash reporter in Ghost Mode
  - starpilot/ui/runtime_snapshot.py and starpilot/ui/home.py:    home screen says GHOST, no comma pairing prompt
  - system/ui/widgets/network.py, AdvancedNetworkSettings:        the toggle (selfdrive/ui/layouts/settings/bradley_network.py)
"""
import os
import re
import signal
import socket
import time

ENV = "BRADLEY_GHOST"
CLOUD_ENV = "STARPILOT_CLOUD_DISABLED"
# exact name or any subdomain
BLOCKED_DOMAINS = ("comma.ai", "commadotai.com", "konik.ai", "stats.firestar.link", "bugsink.firestar.link")
# comma's Azure upload containers and CDN: commadata2, commadataci, commadist, ...
BLOCKED_PATTERN = re.compile(r"^comma[a-z0-9-]*\.(?:blob\.core\.windows\.net|azureedge\.net)$")
BLOCKED_PROCESSES = ("manage_athenad", "uploader", "usage_stats")
ATHENA_MODULE = "openpilot.system.athena.manage_athenad"


def setting() -> bool:
  """What the menu says. Takes effect at the next manager start (reboot)."""
  from opendbc.car.mazda import bradley
  return bool(bradley.load()[bradley.GHOST_MODE])


_fallback = {"t": -1e9, "value": True}


def active() -> bool:
  """Whether this boot runs in Ghost Mode: manager_init's decision, or the menu setting before it has decided."""
  value = os.environ.get(ENV)
  if value in ("0", "1"):
    return value == "1"
  now = time.monotonic()
  if now - _fallback["t"] > 2.0:  # outside the manager (tools, previews): the setting, re-read at most every 2 s
    try:
      _fallback["value"] = setting()
    except Exception:
      _fallback["value"] = True  # unreadable settings: stay dark
    _fallback["t"] = now
  return _fallback["value"]


def blocked(host) -> bool:
  if isinstance(host, (bytes, bytearray)):
    host = bytes(host).decode("ascii", "ignore")
  if not isinstance(host, str):
    return False
  name = host.strip().rstrip(".").lower()
  if not name:
    return False
  return any(name == d or name.endswith("." + d) for d in BLOCKED_DOMAINS) or BLOCKED_PATTERN.match(name) is not None


def _refuse(host):
  raise socket.gaierror(getattr(socket, "EAI_NONAME", -2), f"Ghost Mode blocks {host}")


def install_guard(force: bool = False) -> bool:
  """Refuse name lookups of the blocked hosts in this process and in processes forked from it. Idempotent."""
  if getattr(socket, "_bradley_ghost_guard", False) or not (force or active()):
    return False
  real_getaddrinfo, real_gethostbyname, real_gethostbyname_ex = (socket.getaddrinfo, socket.gethostbyname,
                                                                 socket.gethostbyname_ex)

  def getaddrinfo(host, *args, **kwargs):
    if blocked(host):
      _refuse(host)
    return real_getaddrinfo(host, *args, **kwargs)

  def gethostbyname(host):
    if blocked(host):
      _refuse(host)
    return real_gethostbyname(host)

  def gethostbyname_ex(host):
    if blocked(host):
      _refuse(host)
    return real_gethostbyname_ex(host)

  socket.getaddrinfo, socket.gethostbyname, socket.gethostbyname_ex = getaddrinfo, gethostbyname, gethostbyname_ex
  socket._bradley_ghost_guard = True
  return True


def _stop_lingering_athena(params) -> None:
  """manage_athenad is started once and outlives manager restarts (manager never stops it). In Ghost Mode it goes."""
  try:
    pid = int(params.get("AthenadPid"))
    with open(f"/proc/{pid}/cmdline", "rb") as f:
      if ATHENA_MODULE.encode() not in f.read():
        return
    os.killpg(pid, signal.SIGTERM)  # started with setpgrp: athenad runs in its process group
  except (OSError, TypeError, ValueError):
    pass


def apply_at_boot(params) -> bool:
  """manager_init, before registration: fix this boot's Ghost Mode for every process the manager starts."""
  try:
    on = setting()
  except Exception:
    on = True
  os.environ[ENV] = "1" if on else "0"
  if on:
    os.environ[CLOUD_ENV] = "1"
    install_guard()
    _stop_lingering_athena(params)
  return on


def blocked_processes() -> list[str]:
  return list(BLOCKED_PROCESSES) if active() else []
