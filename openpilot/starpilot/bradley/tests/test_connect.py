"""Bradley Connect on the device: server address, saved token, and what it offers to upload."""
import os
import stat
import time

import pytest

from openpilot.cereal import custom, log
from openpilot.starpilot.bradley import steerwatchd
from openpilot.starpilot.bradley.connect import config, daemon


@pytest.fixture
def store(tmp_path, monkeypatch):
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path / "params"))
  return tmp_path


@pytest.mark.parametrize("text, url", [
  ("192.168.1.20", "https://192.168.1.20"),
  (" nas:9000/ ", "http://nas:9000"),
  ("bradley-connect.tail1234.ts.net", "https://bradley-connect.tail1234.ts.net"),
  ("http://bradley-connect.tail1234.ts.net", "http://bradley-connect.tail1234.ts.net"),
  ("bradley-connect:8640", "http://bradley-connect:8640"),
  ("https://connect.example.com/", "https://connect.example.com"),
  ("http://100.101.102.103", "http://100.101.102.103:8640"),
  ("[fd7a:115c:a1e0::1]", "https://[fd7a:115c:a1e0::1]"),
])
def test_server_address(text, url):
  assert config.normalize_server(text) == url


@pytest.mark.parametrize("text, urls", [
  ("bradley-connect.comma.internal", ["https://bradley-connect.comma.internal", "https://bradley-connect.comma.internal:8444",
                                      "http://bradley-connect.comma.internal:8640"]),
  ("comma.internal", ["https://comma.internal", "https://comma.internal:8444", "http://comma.internal:8640"]),
  ("100.109.45.11", ["https://100.109.45.11", "https://100.109.45.11:8444", "http://100.109.45.11:8640"]),
  ("[fd7a:115c:a1e0::1]", ["https://[fd7a:115c:a1e0::1]", "https://[fd7a:115c:a1e0::1]:8444", "http://[fd7a:115c:a1e0::1]:8640"]),
  ("https://192.168.1.20", ["https://192.168.1.20"]),
  ("bradley-connect.comma.internal:8640", ["http://bradley-connect.comma.internal:8640"]),
  ("nas", ["http://nas:8640"]),
  ("bradley-connect.comma.internal:8444", ["https://bradley-connect.comma.internal:8444", "http://bradley-connect.comma.internal:8444"]),
  ("100.109.45.11:8444", ["https://100.109.45.11:8444", "http://100.109.45.11:8444"]),
  ("192.168.1.20:8640", ["http://192.168.1.20:8640"]),
  ("nas:9000", ["http://nas:9000"]),
])
def test_bare_names_try_https_first(text, urls):
  assert config.server_candidates(text) == urls


@pytest.mark.parametrize("text", ["", "   ", "ftp://nas", "http://me@nas", "http://nas/?x=1", "nas name", "http://"])
def test_bad_server_address(text):
  with pytest.raises(ValueError):
    config.normalize_server(text)


@pytest.mark.parametrize("url, tailnet", [
  ("http://100.101.102.103:8640", True), ("http://bc.tail1234.ts.net", True), ("http://bradley-connect:8640", True),
  ("http://192.168.1.20:8640", False), ("https://connect.example.com", False),
])
def test_tailnet_addresses(url, tailnet):
  assert config.on_tailnet(url) is tailnet


def test_token_is_private(store):
  assert not config.paired()
  config.save(server="http://nas:8640", token="secret", device_id="d1", ignored="x", paired_at="not a number")
  assert stat.S_IMODE(os.stat(config.path()).st_mode) == 0o600
  value = config.load()
  assert config.paired(value) and value["token"] == "secret" and value["paired_at"] == 0 and "ignored" not in value
  config.forget()
  assert not config.paired() and config.load()["server"] == ""


def test_inventory(store, monkeypatch):
  root = store / "realdata"
  for name, files in {
    "0000002a--5c3a2b1d1e--2": {"qlog.zst": 10, "rlog.zst": 30, "qcamera.ts": 20, "fcamera.hevc": 40, "notes.txt": 1},
    "0000002a--5c3a2b1d1e--10": {"qlog.zst": 11},
    "0000002a--5c3a2b1d1e--11": {"qlog.zst": 12, "rlog.lock": 0},  # still recording
    "boot": {"x": 1},
  }.items():
    (root / name).mkdir(parents=True)
    for f, size in files.items():
      (root / name / f).write_bytes(b"x" * size)
  sidecars = store / "bradley"
  sidecars.mkdir()
  (sidecars / "0000002a--5c3a2b1d1e.json").write_text("{}")
  monkeypatch.setattr(steerwatchd, "sidecar_dir", lambda: str(sidecars))

  have = daemon.inventory(str(root))
  assert [s["name"] for s in have["segments"]] == ["0000002a--5c3a2b1d1e--2", "0000002a--5c3a2b1d1e--10"]
  assert have["segments"][0]["files"] == {"qlog.zst": 10, "rlog.zst": 30, "qcamera.ts": 20, "fcamera.hevc": 40}
  assert list(have["sidecars"]) == ["0000002a--5c3a2b1d1e"]


def _fake_socks_dns(answers: dict, seen: list):
  """A SOCKS5 proxy that answers TCP DNS for 100.100.100.100:53 itself, like the comma's tailscaled."""
  import socket
  import struct
  import threading
  from openpilot.starpilot.bradley.connect import tailscale
  server = socket.socket()
  server.bind(("127.0.0.1", 0))
  server.listen(4)

  def handle(conn):
    with conn:
      conn.recv(3)
      conn.sendall(b"\x05\x00")
      req = conn.recv(10)
      seen.append((socket.inet_ntoa(req[4:8]), struct.unpack(">H", req[8:10])[0]))
      conn.sendall(b"\x05\x00\x00\x01" + bytes(4) + b"\x00\x00")
      size = struct.unpack(">H", conn.recv(2))[0]
      query = conn.recv(size)
      qid = struct.unpack(">H", query[:2])[0]
      end = query.index(b"\x00", 12) + 5
      name = ".".join(p.decode() for p in _labels(query[12:end - 4]))
      if name in answers:
        cname = b"\xc0\x0c" + struct.pack(">HHIH", 5, 1, 60, 2) + b"\xc0\x0c"  # a CNAME first, as resolvers send
        a = b"\xc0\x0c" + struct.pack(">HHIH", 1, 1, 60, 4) + socket.inet_aton(answers[name])
        reply = struct.pack(">HHHHHH", qid, 0x8180, 1, 2, 0, 0) + query[12:end] + cname + a
      else:
        reply = struct.pack(">HHHHHH", qid, 0x8183, 1, 0, 0, 0) + query[12:end]  # NXDOMAIN
      conn.sendall(struct.pack(">H", len(reply)) + reply)

  def serve():
    while True:
      try:
        conn, _ = server.accept()
      except OSError:
        return
      threading.Thread(target=handle, args=(conn,), daemon=True).start()

  threading.Thread(target=serve, daemon=True).start()
  return server, ("127.0.0.1", server.getsockname()[1]), tailscale


def _a_reply(ip: str) -> bytes:
  import socket
  import struct
  question = b"\x05comma\x08internal\x00" + struct.pack(">HH", 1, 1)
  cname = b"\xc0\x0c" + struct.pack(">HHIH", 5, 1, 60, 2) + b"\xc0\x0c"
  a = b"\xc0\x0c" + struct.pack(">HHIH", 1, 1, 60, 4) + socket.inet_aton(ip)
  return struct.pack(">HHHHHH", 0, 0x8180, 1, 2, 0, 0) + question + cname + a


def test_names_resolve_through_tailscaleds_own_resolver(monkeypatch, tmp_path):
  """The LocalAPI answers with the raw DNS reply, base64 in JSON, over tailscaled's unix socket."""
  import base64
  import json
  import socket
  import threading
  from openpilot.starpilot.bradley.connect import tailscale
  sock_path = str(tmp_path / "ts.sock")
  monkeypatch.setattr(tailscale, "socket_path", lambda: sock_path)
  monkeypatch.setattr(tailscale, "_cli_dns", lambda name, timeout: pytest.fail("the LocalAPI answered"))
  monkeypatch.setattr(tailscale, "_socks_connect", lambda *a: pytest.fail("the LocalAPI answered"))
  asked = []
  server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
  server.bind(sock_path)
  server.listen()

  def serve():
    conn, _ = server.accept()
    with conn:
      request = b""
      while b"\r\n\r\n" not in request:
        request += conn.recv(4096)
      asked.append(request.split(b"\r\n")[0].decode())
      body = json.dumps({"bytes": base64.b64encode(_a_reply("100.109.45.11")).decode(), "resolvers": []}).encode()
      conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: %d\r\n\r\n" % len(body) + body)

  threading.Thread(target=serve, daemon=True).start()
  try:
    assert tailscale.resolve("comma.internal") == "100.109.45.11"
    assert asked == ["GET /localapi/v0/dns-query?name=comma.internal&type=A HTTP/1.1"]
  finally:
    server.close()


def test_names_resolve_through_the_tailscale_cli_when_the_localapi_cant(monkeypatch):
  import subprocess
  from openpilot.starpilot.bradley.connect import tailscale
  monkeypatch.setattr(tailscale, "socket_path", lambda: "/nonexistent/tailscaled.sock")
  monkeypatch.setattr(tailscale, "_socks_connect", lambda *a: pytest.fail("the CLI answered"))
  out = ("DNS query for \"comma.internal\" (A) using internal resolver:\n"
         "Forwarding to resolver: [{Addr:100.109.45.11}]\n\n"
         "Name                 TTL   Class   Type    Body\n"
         "----                 ---   -----   ----    ----\n"
         "comma.internal.      60    ClassINET TypeA  100.109.45.11\n")
  monkeypatch.setattr(tailscale, "_cli", lambda *a, **k: subprocess.CompletedProcess(a, 0, out, ""))
  assert tailscale.resolve("comma.internal") == "100.109.45.11"
  monkeypatch.setattr(tailscale, "_cli", lambda *a, **k: subprocess.CompletedProcess(a, 1, "", "unknown command"))
  monkeypatch.setattr(tailscale, "_socks_connect", lambda *a: (_ for _ in ()).throw(OSError("no proxy")))
  assert tailscale.resolve("comma.internal") is None


def _labels(data: bytes):
  i = 0
  while data[i]:
    yield data[i + 1:i + 1 + data[i]]
    i += 1 + data[i]


def test_names_only_the_tailnet_knows_resolve_through_tailscale(monkeypatch):
  seen = []
  server, addr, tailscale = _fake_socks_dns({"bradley-connect.comma.internal": "100.88.1.2"}, seen)
  monkeypatch.setattr(tailscale, "SOCKS", addr)
  monkeypatch.setattr(tailscale, "_localapi_dns", lambda name, timeout: None)  # the last resort on its own
  monkeypatch.setattr(tailscale, "_cli_dns", lambda name, timeout: None)
  try:
    assert tailscale.resolve("bradley-connect.comma.internal") == "100.88.1.2"
    assert seen == [("100.100.100.100", 53)]
    assert tailscale.resolve("nothing.comma.internal") is None
    assert tailscale.resolve("100.64.0.9") == "100.64.0.9"
  finally:
    server.close()


def test_comma_internal_goes_through_tailscale_by_address(store, monkeypatch):
  from openpilot.starpilot.bradley.connect import tailscale
  monkeypatch.setattr(daemon, "_system_resolves", lambda host: False)  # the Wi-Fi's DNS doesn't know it
  monkeypatch.setattr(tailscale, "resolve", lambda host: "100.88.1.2")
  client = daemon.Client({"server": "https://bradley-connect.comma.internal", "token": "", "tailscale": True})
  assert client.routes[0] is not None  # Tailscale first
  assert client._base_for(client.routes[0]) == "https://100.88.1.2"
  assert client._base_for(None) == "https://bradley-connect.comma.internal"
  off = daemon.Client({"server": "https://bradley-connect.comma.internal", "token": "", "tailscale": False})
  assert off.routes == [None]


def test_tailscale_prefs_take_the_tailnets_dns_and_routes():
  from openpilot.starpilot.bradley.connect import tailscale
  assert tailscale.TAILNET_PREFS == ("--accept-dns=true", "--accept-routes=true")


def test_install_falls_back_to_public_dns_for_the_download_only(monkeypatch):
  import socket
  from openpilot.starpilot.bradley.connect import tailscale
  asked = []

  def broken(host, *args, **kwargs):
    asked.append(host)
    if host == "pkgs.tailscale.com":
      raise socket.gaierror(-3, "Temporary failure in name resolution")
    return [(socket.AF_INET, socket.SOCK_STREAM, 6, "", (host, 443))]

  monkeypatch.setattr(socket, "getaddrinfo", broken)
  monkeypatch.setattr(tailscale, "DNS_RETRY_S", 0.0)
  monkeypatch.setattr(tailscale, "public_lookup", lambda name: "203.0.113.7")
  with tailscale._DownloadLookup():
    assert socket.getaddrinfo("pkgs.tailscale.com", 443)[0][4][0] == "203.0.113.7"
    assert socket.getaddrinfo("pkgs.tailscale.com", 443)[0][4][0] == "203.0.113.7"  # remembered, no second lookup
    assert socket.getaddrinfo("example.org", 443)[0][4][0] == "example.org"
  assert asked == ["pkgs.tailscale.com", "pkgs.tailscale.com", "203.0.113.7", "203.0.113.7", "example.org"]
  assert socket.getaddrinfo is broken  # restored


def test_install_error_is_readable():
  import requests
  from openpilot.starpilot.bradley.connect import tailscale
  e = requests.ConnectionError("HTTPSConnectionPool(host='pkgs.tailscale.com', port=443): Max retries exceeded "
                               "(Caused by NameResolutionError(...Failed to resolve 'pkgs.tailscale.com'))")
  assert tailscale.install_error(e).startswith("Can't look up pkgs.tailscale.com")


@pytest.fixture
def named_site(tmp_path):
  """An HTTPS site that, like Nginx Proxy Manager on 443, refuses a handshake that doesn't name it, and replies with the
  Host it was asked for."""
  import http.server
  import json
  import ssl
  import subprocess
  import threading
  key, crt = tmp_path / "k.pem", tmp_path / "c.pem"
  subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "1", "-subj", "/CN=comma.internal",
                  "-keyout", str(key), "-out", str(crt)], check=True, capture_output=True)
  ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
  ctx.load_cert_chain(str(crt), str(key))
  ctx.sni_callback = lambda sock, name, _: None if name == "comma.internal" else ssl.ALERT_DESCRIPTION_UNRECOGNIZED_NAME

  class Handler(http.server.BaseHTTPRequestHandler):
    def do_POST(self):
      self.rfile.read(int(self.headers.get("Content-Length") or 0))
      body = json.dumps({"host": self.headers.get("Host")}).encode()
      self.send_response(200)
      self.send_header("Content-Type", "application/json")
      self.send_header("Content-Length", str(len(body)))
      self.end_headers()
      self.wfile.write(body)

    def log_message(self, *args):
      pass

  server = http.server.HTTPServer(("127.0.0.1", 0), Handler)
  server.socket = ctx.wrap_socket(server.socket, server_side=True)
  threading.Thread(target=server.serve_forever, daemon=True).start()
  try:
    yield server.server_address[1]
  finally:
    server.shutdown()


def test_reached_by_address_the_site_is_still_asked_for_by_name(store, named_site):
  """Through Tailscale, comma.internal is reached at its address; the proxy on 443 still needs the name (SNI, Host)."""
  for insecure in (True, False):
    client = daemon.Client({"server": "https://comma.internal", "token": "", "tailscale": False,
                            "pin": "" if insecure else "00" * 32}, insecure=insecure)
    client._base_for = lambda proxies: f"https://127.0.0.1:{named_site}"
    if insecure:
      assert client.json("POST", "/api/device/pair", {}) == {"host": "comma.internal"}
    else:  # the pinned adapter names the site too: the handshake gets as far as the (wrong) pin
      with pytest.raises(Exception, match="(?i)fingerprint"):
        client.json("POST", "/api/device/pair", {})


def test_tailscales_502_is_a_failed_route_not_a_server_error(store, monkeypatch):
  import requests

  class Reply:
    def __init__(self, status):
      self.status_code, self.content = status, b"{}"

    def json(self):
      return {}

    def raise_for_status(self):
      if self.status_code >= 400:
        raise requests.HTTPError(response=self)

  client = daemon.Client({"server": "https://comma.internal", "token": "", "tailscale": False})
  client.routes = [{"https": "socks5h://127.0.0.1:1055"}, None]
  client._base_for = lambda proxies: "https://comma.internal"
  answers = iter([Reply(502), Reply(200)])
  monkeypatch.setattr(client.session, "request", lambda *a, **k: next(answers))
  assert client.request("POST", "/x").status_code == 200  # the direct route answered
  client.routes = [{"https": "socks5h://127.0.0.1:1055"}, None]
  answers = iter([Reply(502)])

  def gone(*a, **k):
    try:
      return next(answers)
    except StopIteration:
      raise requests.ConnectionError("no such host") from None
  monkeypatch.setattr(client.session, "request", gone)
  assert client.request("POST", "/x").status_code == 502  # nothing else answered: report what Tailscale said


def test_pairing_moves_past_an_address_that_only_answers_502(store, monkeypatch):
  import requests
  calls = []

  def fake_json(self, method, path, payload=None, **kwargs):
    calls.append(self.base)
    response = requests.Response()
    response.status_code = 502
    raise requests.HTTPError(response=response)
  monkeypatch.setattr(daemon.Client, "json", fake_json)
  with pytest.raises(RuntimeError, match="Can't reach the server.*answered 502.*comma.internal:8444"):
    daemon.pair("comma.internal", "ABCD1234")
  assert calls == ["https://comma.internal", "https://comma.internal:8444", "http://comma.internal:8640"]


def test_set_up_starts_with_bradleys_server_until_one_is_saved(store):
  assert config.suggested_server() == config.SUGGESTED_SERVER
  assert config.server_candidates(config.SUGGESTED_SERVER) == ["https://100.109.45.11:8444", "http://100.109.45.11:8444"]
  config.save(server="https://bc.example.com:8444")
  assert config.suggested_server() == "bc.example.com:8444"


def test_pairing_says_when_no_resolver_knows_the_name(store, monkeypatch):
  import requests
  from openpilot.starpilot.bradley.connect import tailscale
  config.save(tailscale=True)
  monkeypatch.setattr(daemon, "_system_resolves", lambda host: False)
  monkeypatch.setattr(tailscale, "resolve", lambda host: None)

  def gone(self, *a, **k):
    raise requests.ConnectionError("no such host")
  monkeypatch.setattr(daemon.Client, "json", gone)
  with pytest.raises(RuntimeError, match="Neither this Wi-Fi's DNS nor Tailscale's knows comma.internal.*100.109.45.11:8444"):
    daemon.pair("comma.internal", "ABCD1234")


@pytest.mark.parametrize("ip, says", [("10.10.1.160", "another network.*subnet router"), ("100.109.45.11", "100.109.45.11, which didn't answer")])
def test_pairing_reports_what_tailscales_dns_answered(store, monkeypatch, ip, says):
  import requests
  from openpilot.starpilot.bradley.connect import tailscale
  config.save(tailscale=True)
  monkeypatch.setattr(daemon, "_system_resolves", lambda host: False)
  monkeypatch.setattr(tailscale, "resolve", lambda host: ip)

  def gone(self, *a, **k):
    raise requests.ConnectionError("refused")
  monkeypatch.setattr(daemon.Client, "json", gone)
  with pytest.raises(RuntimeError, match=says):
    daemon.pair("comma.internal", "ABCD1234")


def test_pairing_moves_past_another_site_to_the_spare_port(store, monkeypatch):
  calls = []

  def fake_json(self, method, path, payload=None, **kwargs):
    calls.append(self.base)
    if self.base == "https://100.109.45.11":
      raise ValueError("an HTML page")  # a reverse proxy's default site on 443
    return {"token": "t", "device_id": "d", "server_name": "Bradley Connect"}
  monkeypatch.setattr(daemon.Client, "json", fake_json)
  cfg = daemon.pair("100.109.45.11", "ABCD1234")
  assert cfg["server"] == "https://100.109.45.11:8444"
  assert calls == ["https://100.109.45.11", "https://100.109.45.11:8444"]


def test_only_other_sites_still_says_so(store, monkeypatch):
  def fake_json(self, *a, **k):
    raise ValueError("an HTML page")
  monkeypatch.setattr(daemon.Client, "json", fake_json)
  with pytest.raises(RuntimeError, match="isn't Bradley Connect"):
    daemon.pair("https://example.com", "ABCD1234")


class Sm(dict):
  """SubMaster as the daemon uses it; on_update plays the car changing while a file is being sent."""
  def __init__(self, started, enabled=False, steering=False, metered=False, network="wifi", on_for=600.0, **device):
    device = log.DeviceState.new_message(started=started, networkType=network, networkMetered=metered,
                                         startedMonoTime=int(max(0.0, time.monotonic() - on_for) * 1e9), **device)
    super().__init__(deviceState=device, selfdriveState=log.SelfdriveState.new_message(enabled=enabled),
                     aolAxisState=custom.AolAxisState.new_message(lateralActive=steering))
    self.seen = self.alive = self.valid = dict.fromkeys(self, True)
    self.recv_time = dict.fromkeys(self, time.monotonic())
    self.on_update = lambda: None

  def update(self, timeout=0):
    self.on_update()


@pytest.mark.parametrize("car, allowed", [
  ({"started": False}, True), ({"started": True}, True),
  ({"started": False, "enabled": True, "steering": True}, True),  # car off: the last drive's state says nothing
  ({"started": True, "enabled": True}, False), ({"started": True, "steering": True}, False),
  ({"started": True, "metered": True}, False), ({"started": False, "metered": True}, False),
  ({"started": True, "network": "cell4G"}, False),
  ({"started": True, "on_for": 5.0}, False),  # openpilot is still starting up
  ({"started": True, "maxTempC": 84.0, "memoryUsagePercent": 80}, True),
  ({"started": True, "maxTempC": 86.0}, False), ({"started": True, "memoryUsagePercent": 86}, False),
  ({"started": True, "thermalStatus": "overheated"}, False),
  ({"started": False, "maxTempC": 86.0, "memoryUsagePercent": 86, "on_for": 5.0}, True)])
def test_syncs_only_with_the_car_off_or_not_engaged_on_unmetered_wifi(car, allowed):
  assert daemon.may_sync(Sm(**car))[0] is allowed


@pytest.mark.parametrize("steering", [False, True])
def test_accessory_mode_syncs_although_the_car_state_is_invalid(steering):
  """Part of the CAN is silent, so aolAxisState (and carState) stay invalid. Only steering itself may block."""
  sm = Sm(started=True, steering=steering)
  sm.valid = {**sm.valid, "aolAxisState": False}
  assert daemon.may_sync(sm)[0] is not steering


@pytest.mark.parametrize("engaged", [{"enabled": True}, {"steering": True}])
def test_engagement_counts_until_its_process_has_been_silent_for_a_while(engaged):
  sm = Sm(started=True, **engaged)
  for age, allowed in ((1.0, False), (daemon.STALE + 1.0, True)):  # the last drive's state, or a process that never came up
    sm.recv_time = dict.fromkeys(sm, time.monotonic() - age)
    assert daemon.may_sync(sm)[0] is allowed
  sm.seen = {**sm.seen, "selfdriveState": False, "aolAxisState": False}
  assert daemon.may_sync(sm)[0]


def test_uploads_are_slowed_down_only_with_the_car_on(monkeypatch, tmp_path):
  slept = []
  monkeypatch.setattr(daemon.time, "sleep", slept.append)
  (tmp_path / "f").write_bytes(bytes(1 << 20))
  for started in (False, True):
    with open(tmp_path / "f", "rb") as f:
      guarded = daemon.GuardedFile(f, Sm(started=started))
      while guarded.read(16384):
        pass
    assert sum(slept) == pytest.approx((1 << 20) / daemon.ONROAD_MAX_RATE if started else 0.0)


def test_inventory_has_the_finished_segments_of_the_drive_in_progress(store, monkeypatch, tmp_path):
  from openpilot.starpilot.bradley import steerwatchd
  root, side = tmp_path / "realdata", tmp_path / "side"
  side.mkdir()
  monkeypatch.setattr(steerwatchd, "sidecar_dir", lambda: str(side))
  for name in ("00000001--aaaa--0", "00000002--bbbb--0", "00000002--bbbb--1"):
    (root / name).mkdir(parents=True)
    (root / name / "qlog.zst").write_bytes(b"x")
  (root / "00000002--bbbb--1" / "rlog.lock").write_bytes(b"")  # being recorded
  for name in ("00000001--aaaa", "00000002--bbbb"):
    (side / f"{name}.json").write_text("{}")
  have = daemon.inventory(str(root), skip_route="00000002--bbbb")
  assert [s["name"] for s in have["segments"]] == ["00000001--aaaa--0", "00000002--bbbb--0"]
  assert list(have["sidecars"]) == ["00000001--aaaa"]  # the steering-watch file is still growing


@pytest.mark.parametrize("engages", [False, True])
def test_engaging_stops_an_upload_partway(monkeypatch, tmp_path, engages):
  """Through requests and a real socket: the whole file with its length, or an abort long before its end."""
  import threading
  from http.server import BaseHTTPRequestHandler, HTTPServer
  size, got = 8 << 20, {"bytes": 0, "length": None}

  class Server(BaseHTTPRequestHandler):
    def do_PUT(self):
      got["length"] = int(self.headers["Content-Length"])
      while got["bytes"] < got["length"] and (chunk := self.rfile.read(min(65536, got["length"] - got["bytes"]))):
        got["bytes"] += len(chunk)
      if got["bytes"] == got["length"]:
        self.send_response(200)
        self.end_headers()

    def log_message(self, *args):
      pass

  server = HTTPServer(("127.0.0.1", 0), Server)
  threading.Thread(target=server.serve_forever, daemon=True).start()
  monkeypatch.setattr(daemon, "CHECK_PERIOD", 0.0)
  (tmp_path / "rlog.zst").write_bytes(bytes(size))
  sm, updates = Sm(started=True), []

  def on_update():
    updates.append(1)
    if engages and len(updates) == 5:
      sm["aolAxisState"] = custom.AolAxisState.new_message(lateralActive=True)
  sm.on_update = on_update
  client = daemon.Client({"server": f"http://127.0.0.1:{server.server_port}", "token": "t"})
  try:
    with open(tmp_path / "rlog.zst", "rb") as f:
      if engages:
        with pytest.raises(daemon.Paused, match="steering"):
          client.request("PUT", "/upload", data=daemon.GuardedFile(f, sm))
      else:
        assert client.request("PUT", "/upload", data=daemon.GuardedFile(f, sm)).status_code == 200
        assert got == {"bytes": size, "length": size}
  finally:
    client.session.close()
    server.shutdown()
    server.server_close()
  assert (got["bytes"] < size // 2) is engages


def test_the_daemon_syncs_in_accessory_mode_and_waits_a_little_after_steering_stops(store, monkeypatch):
  """main() itself, onroad with an invalid aolAxisState throughout, on a clock that moves 0.5 s per deviceState."""
  import openpilot.cereal.messaging as messaging
  from openpilot.common import realtime
  clock, start, synced, statuses = [10_000.0], 10_000.0, [], []

  class Done(Exception):
    pass

  def steering():
    return 20.0 <= clock[0] - start < 40.0

  class FakeSubMaster(Sm):
    def __init__(self, services, poll):
      super().__init__(started=True)
      assert set(services) == set(self)
      self.valid = {**self.valid, "aolAxisState": False}

    def update(self, timeout=0):
      clock[0] += 0.5
      if clock[0] - start > 80.0:
        raise Done
      self.recv_time = dict.fromkeys(self, clock[0])
      self["aolAxisState"] = custom.AolAxisState.new_message(lateralActive=steering())

  def sync(client, sm, status):
    synced.append(clock[0] - start)
    return 1  # there is more: again in 5 s

  monkeypatch.setattr(daemon.time, "monotonic", lambda: clock[0])
  monkeypatch.setattr(daemon.time, "sleep", lambda s: clock.__setitem__(0, clock[0] + s))
  monkeypatch.setattr(messaging, "SubMaster", FakeSubMaster)
  monkeypatch.setattr(realtime, "set_core_affinity", lambda cores: None)
  monkeypatch.setattr(daemon.os, "nice", lambda n: 0)
  monkeypatch.setattr(daemon, "sync", sync)
  monkeypatch.setattr(config, "load", lambda: {**config.DEFAULTS, "server": "http://x", "token": "t", "device_id": "d"})
  monkeypatch.setattr(config, "write_status", lambda **value: statuses.append(value["message"]))
  with pytest.raises(Done):
    daemon.main()
  assert [t for t in synced if t < 20.0] and not [t for t in synced if 20.0 <= t < 40.0 + daemon.ONROAD_HOLD - 2.0]
  assert [t for t in synced if t > 50.0] and "paused while openpilot is steering" in statuses
