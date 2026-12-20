"""Bradley Connect settings on the device: server address, this device's token, Tailscale on/off."""
import ipaddress
import json
import os
import re
import tempfile
import time
from urllib.parse import urlsplit

from opendbc.car.mazda import bradley

NAME = "bradley_connect.json"
DEFAULT_PORT = 8640
ROOT = "/dev/shm" if os.path.isdir("/dev/shm") else tempfile.gettempdir()
STATUS_PATH = os.path.join(ROOT, "bradley_connect_status.json")
SYNC_NOW_PATH = os.path.join(ROOT, "bradley_connect_sync_now")
# pin: SHA-256 of the server certificate this device trusts when nothing else vouches for it (see daemon.Client)
DEFAULTS = {"server": "", "device_id": "", "token": "", "server_name": "", "paired_at": 0, "tailscale": False, "pin": ""}


def path() -> str:
  return os.path.join(os.path.dirname(bradley.settings_path()), NAME)


# Bradley's server, prefilled in SET UP (still editable): its Tailscale address and HTTPS port. Verified by the server's
# admin 2026-12-08: the certificate covers this address, and an address needs no DNS. comma.internal needs a resolver
# that knows .internal, which home Wi-Fi doesn't have and the tailnet may not give the comma.
SUGGESTED_SERVER = "100.109.45.11:8444"


def suggested_server() -> str:
  """What SET UP starts with: the saved server, else SUGGESTED_SERVER."""
  saved = load()["server"]
  return saved.split("://", 1)[-1] if saved else SUGGESTED_SERVER


def load() -> dict:
  value = dict(DEFAULTS)
  try:
    with open(path()) as f:
      stored = json.load(f)
    if isinstance(stored, dict):
      value.update({k: stored[k] for k in DEFAULTS if k in stored and isinstance(stored[k], type(DEFAULTS[k]))})
  except (OSError, ValueError):
    pass
  return value


def save(**changes) -> dict:
  value = load()
  value.update({k: v for k, v in changes.items() if k in DEFAULTS})
  target = path()
  os.makedirs(os.path.dirname(target), exist_ok=True)
  tmp = target + ".tmp"
  fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)  # holds the device token
  with os.fdopen(fd, "w") as f:
    json.dump(value, f)
    f.flush()
    os.fsync(f.fileno())
  os.replace(tmp, target)
  return value


def paired(value: dict | None = None) -> bool:
  value = load() if value is None else value
  return bool(value["server"] and value["token"])


def forget() -> None:
  save(server="", device_id="", token="", server_name="", paired_at=0, pin="")


SPARE_HTTPS_PORT = 8444


def server_candidates(text: str) -> list[str]:
  """What to try, in order, for what was typed. Raises ValueError.

  'https://x' / 'http://x'       -> as typed
  'nas', 'nas:9000'              -> http:// and the server's device port (8640) unless a port is given
  'bc.tail1234.ts.net'           -> https:// (tailscale serve)
  'comma.internal', '100.109.45.11' (any dotted name or an address, no port)
                                 -> https:// on 443, then on SPARE_HTTPS_PORT (8444, DEVOPS.md's spare port when
                                    something else owns 443), then http://<host>:8640. Typing the address without its
                                    port reached only 8640, which a server publishing HTTPS on 8444 doesn't serve.
  'bc.comma.internal:8444', '100.109.45.11:8444' (a dotted name or address with a port other than 8640)
                                 -> https:// first, then http://, both on that port (HTTPS published on a spare port
                                    because something else owns 443)
  """
  text = (text or "").strip().rstrip("/")
  if not text or text.endswith(":"):  # also a bare "http://"
    raise ValueError("Enter the server's address")
  if "://" in text:
    return [_normalize(text)]
  parts = urlsplit("//" + text)
  try:
    host, port = parts.hostname or "", parts.port
  except ValueError as e:
    raise ValueError("That doesn't look like a server address") from e
  if host.endswith(".ts.net"):
    return [_normalize("https://" + text)]
  try:
    ipaddress.ip_address(host)
    is_name, is_ip = False, True
  except ValueError:
    is_name, is_ip = "." in host, False
  if (is_name or is_ip) and port is None and not parts.path:
    bracketed = f"[{host}]" if ":" in host else host
    return [_normalize("https://" + text), _normalize(f"https://{bracketed}:{SPARE_HTTPS_PORT}"), _normalize("http://" + text)]
  if port is not None and port != DEFAULT_PORT and not parts.path and ("." in host or ":" in host):
    return [_normalize("https://" + text), _normalize("http://" + text)]
  return [_normalize("http://" + text)]


def normalize_server(text: str) -> str:
  """The first address server_candidates would try. Raises ValueError."""
  return server_candidates(text)[0]


def _normalize(text: str) -> str:
  parts = urlsplit(text)
  try:
    port = parts.port
  except ValueError as e:
    raise ValueError("That doesn't look like a server address") from e
  if parts.scheme not in ("http", "https") or not parts.hostname or parts.query or parts.fragment or parts.username:
    raise ValueError("That doesn't look like a server address")
  if not re.fullmatch(r"[A-Za-z0-9.\-:\[\]]+", parts.netloc):
    raise ValueError("That doesn't look like a server address")
  if port is None and parts.scheme == "http" and not parts.hostname.endswith(".ts.net"):
    port = DEFAULT_PORT  # the server's own port; a tailnet name usually sits behind tailscale serve on 80/443
  netloc = parts.hostname if ":" not in parts.hostname else f"[{parts.hostname}]"
  netloc += f":{port}" if port else ""
  return f"{parts.scheme}://{netloc}{parts.path.rstrip('/')}"


def on_tailnet(server: str) -> bool:
  host = urlsplit(server).hostname or ""
  if host.endswith(".ts.net"):
    return True
  try:
    return ipaddress.ip_address(host) in ipaddress.ip_network("100.64.0.0/10")
  except ValueError:
    return "." not in host  # a bare MagicDNS name


def write_status(**value) -> None:
  value["mono"] = time.monotonic()
  value["wall"] = time.time()  # noqa: TID251 shown as a wall-clock time
  tmp = f"{STATUS_PATH}.{os.getpid()}.tmp"
  try:
    with open(tmp, "w") as f:
      json.dump(value, f)
    os.replace(tmp, STATUS_PATH)
  except OSError:
    pass


def read_status() -> dict | None:
  try:
    with open(STATUS_PATH) as f:
      value = json.load(f)
    return value if isinstance(value, dict) else None
  except (OSError, ValueError):
    return None


def request_sync() -> None:
  try:
    with open(SYNC_NOW_PATH, "w") as f:
      f.write(str(time.time()))  # noqa: TID251 informational only
  except OSError:
    pass
