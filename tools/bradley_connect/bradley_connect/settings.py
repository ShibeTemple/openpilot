"""Configuration, all from environment variables (see DEVOPS.md for the full table)."""
import os
from dataclasses import dataclass


def _bool(name: str, default: bool) -> bool:
  value = os.environ.get(name)
  if value is None or value.strip() == "":
    return default
  return value.strip().lower() in ("1", "true", "yes", "on")


def _int(name: str, default: int) -> int:
  try:
    return int(os.environ.get(name, "").strip() or default)
  except ValueError:
    return default


@dataclass(frozen=True)
class Settings:
  data_dir: str = "/data"
  name: str = "Bradley Connect"
  # The web app and agent API. With the embedded Tailscale it is only reachable through `tailscale serve` (HTTPS on
  # the tailnet), so it listens on loopback; without it, set BC_UI_HOST=0.0.0.0 and publish BC_UI_PORT yourself.
  # With Tailscale the default is 127.0.0.2: userspace tailscaled hands connections from other tailnet machines to
  # 127.0.0.1:<port>, which would let them skip `tailscale serve` and fake its Tailscale-User-Login header.
  ui_host: str = "127.0.0.1"
  ui_port: int = 8641
  # The device port: pairing and uploads only (no web app), safe to publish on the LAN for devices without Tailscale.
  device_host: str = "0.0.0.0"
  device_port: int = 8640
  lan_ui: bool = False  # also serve the web app on the device port
  allowed_users: tuple[str, ...] = ()  # Tailscale logins allowed to use the web app (empty: anyone on the tailnet)
  tailscale: bool = False  # run tailscaled inside the container
  ts_hostname: str = "bradley-connect"
  ts_authkey_file: str = ""
  # HTTPS at a name on your own network (e.g. bradley-connect.comma.internal): the web app (behind a password) and the
  # device protocol on one port, with your admin's certificate or, until it exists, a self-signed one (tls.py).
  hostname: str = ""  # empty: no HTTPS listener
  https_port: int = 8443  # inside the container; publish it as 443
  http_port: int = 8080  # redirects to https://<hostname>; publish it as 80. 0: off
  public_https_port: int = 443  # the port clients use for HTTPS (the host side of the mapping), for the redirect
  tls_cert: str = "/certs/tls.crt"
  tls_key: str = "/certs/tls.key"
  password_file: str = ""  # the web app's password; empty: one is made and kept in <data>/web_password
  max_upload_bytes: int = 4 << 30
  rlogs: str = "all"  # default for Settings > Uploads: all | requested | none (which drives' rlogs the device sends)
  worker: bool = True

  @property
  def db_path(self) -> str:
    return os.path.join(self.data_dir, "bradley_connect.db")


def load() -> Settings:
  users = tuple(u.strip().lower() for u in os.environ.get("BC_ALLOWED_USERS", "").split(",") if u.strip())
  rlogs = os.environ.get("BC_RLOGS", "all").strip().lower()
  tailscale = _bool("BC_TAILSCALE", False)
  return Settings(
    data_dir=os.environ.get("BC_DATA", "/data"),
    name=os.environ.get("BC_NAME", "Bradley Connect").strip() or "Bradley Connect",
    ui_host=os.environ.get("BC_UI_HOST", "").strip() or ("127.0.0.2" if tailscale else "127.0.0.1"),
    ui_port=_int("BC_UI_PORT", 8641),
    device_host=os.environ.get("BC_DEVICE_HOST", "0.0.0.0"),
    device_port=_int("BC_DEVICE_PORT", 8640),
    lan_ui=_bool("BC_LAN_UI", False),
    allowed_users=users,
    tailscale=tailscale,
    ts_hostname=os.environ.get("TS_HOSTNAME", "bradley-connect").strip() or "bradley-connect",
    ts_authkey_file=os.environ.get("TS_AUTHKEY_FILE", ""),
    hostname=os.environ.get("BC_HOSTNAME", "").strip().lower().rstrip("."),
    https_port=_int("BC_HTTPS_PORT", 8443),
    http_port=_int("BC_HTTP_PORT", 8080),
    public_https_port=_int("BC_PUBLIC_HTTPS_PORT", 443),
    tls_cert=os.environ.get("BC_TLS_CERT", "").strip() or "/certs/tls.crt",
    tls_key=os.environ.get("BC_TLS_KEY", "").strip() or "/certs/tls.key",
    password_file=os.environ.get("BC_PASSWORD_FILE", "").strip(),
    max_upload_bytes=_int("BC_MAX_UPLOAD_MB", 4096) << 20,
    rlogs=rlogs if rlogs in ("all", "requested", "none") else "all",
    worker=_bool("BC_WORKER", True),
  )
