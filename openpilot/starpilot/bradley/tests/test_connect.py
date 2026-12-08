"""Bradley Connect on the device: server address, saved token, and what it offers to upload."""
import os
import stat

import pytest

from openpilot.starpilot.bradley import steerwatchd
from openpilot.starpilot.bradley.connect import config, daemon


@pytest.fixture
def store(tmp_path, monkeypatch):
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path / "params"))
  return tmp_path


@pytest.mark.parametrize("text, url", [
  ("192.168.1.20", "http://192.168.1.20:8640"),
  (" nas:9000/ ", "http://nas:9000"),
  ("bradley-connect.tail1234.ts.net", "https://bradley-connect.tail1234.ts.net"),
  ("http://bradley-connect.tail1234.ts.net", "http://bradley-connect.tail1234.ts.net"),
  ("bradley-connect:8640", "http://bradley-connect:8640"),
  ("https://connect.example.com/", "https://connect.example.com"),
  ("http://100.101.102.103", "http://100.101.102.103:8640"),
  ("[fd7a:115c:a1e0::1]", "http://[fd7a:115c:a1e0::1]:8640"),
])
def test_server_address(text, url):
  assert config.normalize_server(text) == url


@pytest.mark.parametrize("text, urls", [
  ("bradley-connect.comma.internal", ["https://bradley-connect.comma.internal", "http://bradley-connect.comma.internal:8640"]),
  ("comma.internal", ["https://comma.internal", "http://comma.internal:8640"]),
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


def _labels(data: bytes):
  i = 0
  while data[i]:
    yield data[i + 1:i + 1 + data[i]]
    i += 1 + data[i]


def test_names_only_the_tailnet_knows_resolve_through_tailscale(monkeypatch):
  seen = []
  server, addr, tailscale = _fake_socks_dns({"bradley-connect.comma.internal": "100.88.1.2"}, seen)
  monkeypatch.setattr(tailscale, "SOCKS", addr)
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
