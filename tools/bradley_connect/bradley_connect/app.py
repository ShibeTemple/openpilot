"""The listeners and who may use what.

  web app  (BC_UI_PORT, loopback by default): the web app, the JSON API and the device protocol. With the embedded
           Tailscale it is published on the tailnet by `tailscale serve` (HTTPS with a real certificate), which also
           tells the app who is asking (Tailscale-User-Login), for BC_ALLOWED_USERS.
  https    (BC_HTTPS_PORT, with BC_HOSTNAME): the same app over HTTPS at a name on your own network
           (bradley-connect.comma.internal), with your admin's certificate or a self-signed one (tls.py). Nothing on the
           network vouches for who is asking, so the web app asks for a password (BC_PASSWORD_FILE, or one made and kept
           in <data>/web_password) and Tailscale headers are dropped. A plain-HTTP port (BC_HTTP_PORT) redirects here.
  devices  (BC_DEVICE_PORT, all interfaces): only the device protocol, so it can be published on the LAN for a comma
           that syncs over home Wi-Fi without Tailscale. Every call needs a device token, and pairing needs a code that
           only the web app shows. BC_LAN_UI=1 also serves the web app here.
The web app's API takes a session cookie (set when the app loads, or on the HTTPS listener when you sign in) or an agent
token (Authorization: Bearer bca_...).
"""
# ruff: noqa: TID251  (the server stores wall-clock times)
import asyncio
import hashlib
import hmac
import html
import os
import secrets
import time
from collections import defaultdict, deque
from urllib.parse import parse_qs

from starlette.applications import Starlette
from starlette.middleware import Middleware
from starlette.middleware.gzip import GZipMiddleware
from starlette.requests import Request
from starlette.responses import FileResponse, HTMLResponse, JSONResponse, PlainTextResponse, RedirectResponse, Response
from starlette.routing import Mount, Route
from starlette.staticfiles import StaticFiles

from bradley_connect import db, device_api, tls, web_api
from bradley_connect import settings as settings_module

STATIC = os.path.join(os.path.dirname(__file__), "static")
COOKIE = "bc_session"
_state: dict = {"settings": None, "password": None}
APP_PATHS = ("/", "/drives", "/tune", "/devices", "/settings")


def settings() -> settings_module.Settings:
  if _state["settings"] is None:
    _state["settings"] = settings_module.load()
  return _state["settings"]


def configure(value: settings_module.Settings) -> None:
  _state["settings"] = value
  _state["password"] = None
  os.makedirs(value.data_dir, exist_ok=True)
  db.configure(value.db_path)
  if db.get_meta("secret") is None:
    db.set_meta("secret", secrets.token_hex(32))


def web_password() -> str:
  """The HTTPS listener's password: BC_PASSWORD_FILE, else one made on first start and kept in <data>/web_password."""
  if _state["password"] is None:
    path = settings().password_file or os.path.join(settings().data_dir, "web_password")
    try:
      with open(path) as f:
        value = f.read().strip()
    except FileNotFoundError:
      value = ""
    if not value and not settings().password_file:
      value = secrets.token_urlsafe(18)
      fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
      with os.fdopen(fd, "w") as f:
        f.write(value + "\n")
      print(f"Bradley Connect: made a password for the web app, in {path}", flush=True)
    if not value:
      raise RuntimeError(f"BC_PASSWORD_FILE ({path}) is empty")
    _state["password"] = value
  return _state["password"]


def password_login() -> bool:
  return bool(settings().hostname)


def _session_value() -> str:
  secret = str(db.get_meta("secret", "")).encode()
  message = b"bradley-connect-session-v1"
  if password_login():  # changing the password signs every browser out
    message += hashlib.sha256(web_password().encode()).digest()
  return hmac.new(secret, message, hashlib.sha256).hexdigest()


def _cookie_ok(request: Request) -> bool:
  return hmac.compare_digest(request.cookies.get(COOKIE, ""), _session_value())


def _https(request: Request) -> bool:
  return request.url.scheme == "https" or request.headers.get("x-forwarded-proto") == "https"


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
  """ASGI middleware for a web-app listener. login=True: the HTTPS listener, where a password signs you in."""

  def __init__(self, app, login: bool = False):
    self.app = app
    self.login = login

  async def __call__(self, scope, receive, send):
    if scope["type"] != "http":
      return await self.app(scope, receive, send)
    if self.login:  # nothing vouches for Tailscale headers here
      scope = {**scope, "headers": [(k, v) for k, v in scope["headers"] if not k.lower().startswith(b"tailscale-")],
               "bc_login": True}
    request = Request(scope)
    path = scope["path"]
    if path.startswith("/api/device/") or path == "/healthz":
      return await self.app(scope, receive, send)  # devices carry their own token
    agent = _agent_token(request)
    if self.login:
      if path in ("/login", "/logout") or path.startswith("/static/"):  # the page's code, no data
        return await self.app(scope, receive, send)
      if not agent and not _cookie_ok(request):
        if path.startswith("/api/"):
          return await JSONResponse({"error": "sign in: open the web app, or send an agent token"},
                                    status_code=401)(scope, receive, send)
        return await _login_page(request)(scope, receive, send)
    elif not agent and not _user_allowed(request):
      return await PlainTextResponse("This Tailscale user may not use Bradley Connect (BC_ALLOWED_USERS).",
                                     status_code=403)(scope, receive, send)
    if path.startswith("/api/"):
      cookie_ok = _cookie_ok(request)
      if not agent and not cookie_ok:
        return await JSONResponse({"error": "sign in: open the web app, or send an agent token"},
                                  status_code=401)(scope, receive, send)
      if not agent and request.method not in ("GET", "HEAD", "OPTIONS") and \
         request.headers.get("x-requested-with") != "bradley-connect":
        return await JSONResponse({"error": "missing X-Requested-With"}, status_code=403)(scope, receive, send)
    return await self.app(scope, receive, send)


def _set_session(request: Request, response: Response) -> Response:
  response.set_cookie(COOKIE, _session_value(), max_age=400 * 86400, httponly=True, samesite="strict",
                      secure=_https(request))
  return response


def index(request: Request) -> Response:
  # on the HTTPS listener the Guard only lets a signed-in browser get here
  return _set_session(request, FileResponse(os.path.join(STATIC, "index.html"), media_type="text/html",
                                            headers={"Cache-Control": "no-cache"}))


# ---- sign-in (HTTPS listener) -----------------------------------------------------------------------------------------
_login_failures: dict[str, deque] = defaultdict(deque)
LOGIN_PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="color-scheme" content="dark light"><title>Bradley Connect</title>
<link rel="icon" href="/static/icon.svg" type="image/svg+xml">
<style>
:root{--bg:#0b0d12;--surface:#151922;--line:rgba(255,255,255,.13);--text:#eef1f7;--text-2:#a9b1c2;--accent:#6b95ff;
--danger:#ff6464;color-scheme:dark}
@media (prefers-color-scheme:light){:root{--bg:#f4f6fa;--surface:#fff;--line:rgba(15,23,42,.14);--text:#0f172a;
--text-2:#475569;--accent:#3b6cf0;--danger:#d93636;color-scheme:light}}
*{box-sizing:border-box}body{margin:0;min-height:100vh;display:grid;place-items:center;padding:16px;background:var(--bg);
color:var(--text);font:15px/1.5 Inter,ui-sans-serif,system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
form{width:100%;max-width:360px;background:var(--surface);border:1px solid var(--line);border-radius:16px;padding:28px}
h1{font-size:20px;margin:0 0 4px}p{margin:0 0 20px;color:var(--text-2);font-size:14px}
label{display:block;font-size:13px;color:var(--text-2);margin-bottom:6px}
input{width:100%;font:inherit;color:inherit;background:transparent;border:1px solid var(--line);border-radius:10px;
padding:10px 12px}input:focus{outline:2px solid var(--accent);outline-offset:1px}
button{margin-top:16px;width:100%;font:inherit;font-weight:600;color:#fff;background:var(--accent);border:0;
border-radius:10px;padding:11px}.error{color:var(--danger);margin:12px 0 0;font-size:14px}
</style></head><body>
<form method="post" action="/login">
<h1>Bradley Connect</h1><p>Sign in to see your drives.</p>
<input type="hidden" name="next" value="{next}">
<label for="pw">Password</label><input id="pw" name="password" type="password" autocomplete="current-password" autofocus required>
<button type="submit">Sign in</button>{error}
</form></body></html>"""


def _safe_next(value: str) -> str:
  return value if value.startswith("/") and not value.startswith("//") and "\\" not in value else "/"


def _login_page(request: Request, error: str = "", status_code: int = 200) -> HTMLResponse:
  target = request.query_params.get("next") or (request.url.path if request.url.path != "/login" else "/")
  page = LOGIN_PAGE.replace("{next}", html.escape(_safe_next(target), quote=True)).replace(
    "{error}", f'<p class="error" role="alert">{html.escape(error)}</p>' if error else "")
  return HTMLResponse(page, status_code=status_code, headers={"Cache-Control": "no-store"})


async def login(request: Request) -> Response:
  if request.method == "GET":
    return RedirectResponse("/", status_code=303) if _cookie_ok(request) else _login_page(request)
  ip = request.client.host if request.client else "?"
  window = _login_failures[ip]
  now = time.monotonic()
  while window and now - window[0] > 600:
    window.popleft()
  if len(window) >= 10:
    return _login_page(request, "Too many tries. Wait a few minutes.", 429)
  body = await request.body()
  form = parse_qs(body[:4096].decode("utf-8", "replace"))
  given = (form.get("password") or [""])[0]
  target = _safe_next((form.get("next") or ["/"])[0])
  if not hmac.compare_digest(hashlib.sha256(given.encode()).digest(), hashlib.sha256(web_password().encode()).digest()):
    window.append(now)
    await asyncio.sleep(1.0)
    return _login_page(request, "That password is wrong.", 401)
  window.clear()
  return _set_session(request, RedirectResponse(target, status_code=303))


def logout(request: Request) -> Response:
  response = RedirectResponse("/login", status_code=303)
  response.delete_cookie(COOKIE, httponly=True, samesite="strict", secure=_https(request))
  return response


async def redirect_to_https(scope, receive, send):
  """The plain-HTTP port next to the HTTPS one: send browsers (and a comma given http://) to https://<hostname>[:BC_PUBLIC_HTTPS_PORT]."""
  if scope["type"] != "http":
    return
  if scope["path"] == "/healthz":
    return await PlainTextResponse("ok")(scope, receive, send)
  query = scope.get("query_string", b"").decode("latin-1")
  port = settings().public_https_port
  host = settings().hostname + (f":{port}" if port and port != 443 else "")
  target = f"https://{host}{scope['path']}" + (f"?{query}" if query else "")
  return await RedirectResponse(target, status_code=308)(scope, receive, send)


def healthz(request: Request) -> Response:
  return PlainTextResponse("ok")


DEVICE_ROUTES = [
  Route("/api/device/pair", device_api.pair, methods=["POST"]),
  Route("/api/device/hello", device_api.hello, methods=["POST"]),
  Route("/api/device/inventory", device_api.inventory, methods=["POST"]),
  Route("/api/device/upload/{segment}/{name}", device_api.upload, methods=["PUT"]),
  Route("/api/device/sidecar/{route}", device_api.sidecar, methods=["PUT"]),
  Route("/api/device/tls", device_api.tls_proof, methods=["POST"]),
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


LOGIN_ROUTES = [
  Route("/login", login, methods=["GET", "POST"]),
  Route("/logout", logout, methods=["POST"]),
]


# already compressed, or served in byte ranges: gzip would only cost CPU, and on a ranged reply (a video seek) it drops the
# Content-Length and sends compressed bytes under a Content-Range for the raw file, which a player can't use
NO_GZIP_SUFFIXES = (".mp4", ".jpg", ".jpeg", ".png", ".zip", ".zst", ".bz2", ".ts", ".hevc", ".npz")


class Compress:
  """GZip for the pages and JSON, never for media, downloads or ranged requests."""

  def __init__(self, app, minimum_size: int = 2048):
    self.app = app
    self.gzip = GZipMiddleware(app, minimum_size=minimum_size)

  async def __call__(self, scope, receive, send):
    if scope["type"] == "http" and not _skip_gzip(scope):
      return await self.gzip(scope, receive, send)
    return await self.app(scope, receive, send)


def _skip_gzip(scope) -> bool:
  path = scope.get("path", "").lower()
  if path.endswith(NO_GZIP_SUFFIXES) or "/raw/" in path or "/download" in path:
    return True
  return any(k.lower() == b"range" for k, _v in scope.get("headers", []))


def web_app(login: bool = False) -> Starlette:
  routes = DEVICE_ROUTES + (LOGIN_ROUTES if login else []) + API_ROUTES + UI_ROUTES
  return Starlette(routes=routes, middleware=[Middleware(Guard, login=login), Middleware(Compress, minimum_size=2048)])


def https_app() -> Starlette:
  return web_app(login=True)


def device_app() -> Starlette:
  if settings().lan_ui:
    return web_app()
  return Starlette(routes=DEVICE_ROUTES)
