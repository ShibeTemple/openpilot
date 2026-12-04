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
