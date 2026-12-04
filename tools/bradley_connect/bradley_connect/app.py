"""The two listeners and who may use what.

  web app  (BC_UI_PORT, loopback by default): the web app, the JSON API and the device protocol. With the embedded
           Tailscale it is published on the tailnet by `tailscale serve` (HTTPS with a real certificate), which also
           tells the app who is asking (Tailscale-User-Login), for BC_ALLOWED_USERS.
  devices  (BC_DEVICE_PORT, all interfaces): only the device protocol, so it can be published on the LAN for a comma
           that syncs over home Wi-Fi without Tailscale. Every call needs a device token, and pairing needs a code that
           only the web app shows. BC_LAN_UI=1 also serves the web app here.
The web app's API takes a session cookie (set when the app loads) or an agent token (Authorization: Bearer bca_...).
"""
# ruff: noqa: TID251  (the server stores wall-clock times)
import hashlib
import hmac
import os
import secrets
import time

from starlette.applications import Starlette
from starlette.middleware import Middleware
from starlette.middleware.gzip import GZipMiddleware
from starlette.requests import Request
from starlette.responses import FileResponse, JSONResponse, PlainTextResponse, Response
from starlette.routing import Mount, Route
from starlette.staticfiles import StaticFiles

from bradley_connect import db, device_api, web_api
from bradley_connect import settings as settings_module

STATIC = os.path.join(os.path.dirname(__file__), "static")
COOKIE = "bc_session"
_state: dict = {"settings": None}
APP_PATHS = ("/", "/drives", "/tune", "/devices", "/settings")


def settings() -> settings_module.Settings:
  if _state["settings"] is None:
    _state["settings"] = settings_module.load()
  return _state["settings"]


def configure(value: settings_module.Settings) -> None:
  _state["settings"] = value
  os.makedirs(value.data_dir, exist_ok=True)
  db.configure(value.db_path)
  if db.get_meta("secret") is None:
    db.set_meta("secret", secrets.token_hex(32))


def _session_value() -> str:
  secret = str(db.get_meta("secret", "")).encode()
  return hmac.new(secret, b"bradley-connect-session-v1", hashlib.sha256).hexdigest()


def _agent_token(request: Request) -> bool:
  header = request.headers.get("authorization", "")
  if not header.lower().startswith("bearer "):
    return False
  token = header[7:].strip()
  row = db.one("SELECT id, last_used FROM tokens WHERE token_hash=?", device_api.hash_token(token))
  if row is None:
    return False
  if not row["last_used"] or time.time() - row["last_used"] > 60:
    db.run("UPDATE tokens SET last_used=? WHERE id=?", time.time(), row["id"])
  return True


def _user_allowed(request: Request) -> bool:
  allowed = settings().allowed_users
  if not allowed:
    return True
  return (request.headers.get("tailscale-user-login") or "").lower() in allowed


class Guard:
  """ASGI middleware for the web-app listener."""

  def __init__(self, app):
    self.app = app

  async def __call__(self, scope, receive, send):
    if scope["type"] != "http":
      return await self.app(scope, receive, send)
    request = Request(scope)
    path = scope["path"]
    if path.startswith("/api/device/") or path == "/healthz":
      return await self.app(scope, receive, send)  # devices carry their own token
    agent = _agent_token(request)
    if not agent and not _user_allowed(request):
      return await PlainTextResponse("This Tailscale user may not use Bradley Connect (BC_ALLOWED_USERS).",
                                     status_code=403)(scope, receive, send)
    if path.startswith("/api/"):
      cookie_ok = hmac.compare_digest(request.cookies.get(COOKIE, ""), _session_value())
      if not agent and not cookie_ok:
        return await JSONResponse({"error": "sign in: open the web app, or send an agent token"},
                                  status_code=401)(scope, receive, send)
      if not agent and request.method not in ("GET", "HEAD", "OPTIONS") and \
         request.headers.get("x-requested-with") != "bradley-connect":
        return await JSONResponse({"error": "missing X-Requested-With"}, status_code=403)(scope, receive, send)
    return await self.app(scope, receive, send)


def index(request: Request) -> Response:
  response = FileResponse(os.path.join(STATIC, "index.html"), media_type="text/html",
                          headers={"Cache-Control": "no-cache"})
  response.set_cookie(COOKIE, _session_value(), max_age=400 * 86400, httponly=True, samesite="strict",
                      secure=request.headers.get("x-forwarded-proto") == "https")
  return response


def healthz(request: Request) -> Response:
  return PlainTextResponse("ok")


DEVICE_ROUTES = [
  Route("/api/device/pair", device_api.pair, methods=["POST"]),
  Route("/api/device/hello", device_api.hello, methods=["POST"]),
  Route("/api/device/inventory", device_api.inventory, methods=["POST"]),
  Route("/api/device/upload/{segment}/{name}", device_api.upload, methods=["PUT"]),
  Route("/api/device/sidecar/{route}", device_api.sidecar, methods=["PUT"]),
  Route("/healthz", healthz),
]

API_ROUTES = [
  Route("/api/v1/status", web_api.status),
  Route("/api/v1/drives", web_api.list_drives),
  Route("/api/v1/drives/{key}", web_api.get_drive, methods=["GET"]),
  Route("/api/v1/drives/{key}", web_api.patch_drive, methods=["PATCH"]),
  Route("/api/v1/drives/{key}", web_api.delete_drive, methods=["DELETE"]),
  Route("/api/v1/drives/{key}/timeline", web_api.get_timeline),
  Route("/api/v1/drives/{key}/thumbs/{idx:int}.jpg", web_api.drive_thumb),
  Route("/api/v1/drives/{key}/raw/{idx:int}/{name}", web_api.drive_raw),
  Route("/api/v1/drives/{key}/{name}", web_api.drive_media),
  Route("/api/v1/download/estimate", web_api.download_estimate),
  Route("/api/v1/download", web_api.download),
  Route("/api/v1/learned", web_api.learned),
  Route("/api/v1/trends", web_api.trends),
  Route("/api/v1/devices", web_api.list_devices),
  Route("/api/v1/devices/pair", web_api.new_pair_code, methods=["POST"]),
  Route("/api/v1/devices/pair/{code}", web_api.pair_status),
  Route("/api/v1/devices/{id}", web_api.patch_device, methods=["PATCH"]),
  Route("/api/v1/devices/{id}", web_api.delete_device, methods=["DELETE"]),
  Route("/api/v1/tokens", web_api.list_tokens, methods=["GET"]),
  Route("/api/v1/tokens", web_api.create_token, methods=["POST"]),
  Route("/api/v1/tokens/{id:int}", web_api.delete_token, methods=["DELETE"]),
  Route("/api/v1/settings", web_api.get_settings, methods=["GET"]),
  Route("/api/v1/settings", web_api.patch_settings, methods=["PATCH"]),
  Route("/api/{rest:path}", web_api.not_found),
]

UI_ROUTES = [
  Route("/", index),
  Route("/drive/{id}", index),
  *[Route(p, index) for p in APP_PATHS if p != "/"],
  Mount("/static", app=StaticFiles(directory=STATIC), name="static"),
]


def web_app() -> Starlette:
  return Starlette(routes=DEVICE_ROUTES + API_ROUTES + UI_ROUTES,
                   middleware=[Middleware(Guard), Middleware(GZipMiddleware, minimum_size=2048)])


def device_app() -> Starlette:
  if settings().lan_ui:
    return web_app()
  return Starlette(routes=DEVICE_ROUTES)
