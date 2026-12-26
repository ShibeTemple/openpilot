"""The real device sync code (openpilot/starpilot/bradley/connect/daemon.py) against a real server: pair, sync, process,
browse, download."""
import io
import json
import os
import socket
import threading
import time
import types
import zipfile

import numpy as np
import pytest
import requests
import uvicorn

from bradley_connect import app as app_module, db, media, settings as settings_module, worker
from synth import write_segment

pytestmark = pytest.mark.skipif(not media.available(), reason="needs ffmpeg")
ROUTE_A, ROUTE_B = "0000002a--5c3a2b1d1e", "0000002b--9f8e7d6c5b"


def free_port() -> int:
  with socket.socket() as s:
    s.bind(("127.0.0.1", 0))
    return s.getsockname()[1]


@pytest.fixture
def server(tmp_path):
  data = tmp_path / "data"
  value = settings_module.Settings(data_dir=str(data), ui_host="127.0.0.1", ui_port=free_port(), device_host="127.0.0.1",
                                   device_port=free_port(), worker=False)
  app_module.configure(value)
  worker.configure_for_tests(str(data))
  servers = [uvicorn.Server(uvicorn.Config(app_module.web_app(), host="127.0.0.1", port=value.ui_port, log_level="warning")),
             uvicorn.Server(uvicorn.Config(app_module.device_app(), host="127.0.0.1", port=value.device_port,
                                           log_level="warning"))]
  threads = [threading.Thread(target=s.run, daemon=True) for s in servers]
  for t in threads:
    t.start()
  for port in (value.ui_port, value.device_port):
    for _ in range(100):
      try:
        if requests.get(f"http://127.0.0.1:{port}/healthz", timeout=1).ok:
          break
      except requests.ConnectionError:
        time.sleep(0.05)
  yield value
  for s in servers:
    s.should_exit = True
  for t in threads:
    t.join(timeout=10)


@pytest.fixture
def browser(server):
  session = requests.Session()
  session.headers["X-Requested-With"] = "bradley-connect"
  base = f"http://127.0.0.1:{server.ui_port}"
  assert session.get(base + "/").ok  # sets the session cookie
  session.base = base
  return session


@pytest.fixture
def device(tmp_path, monkeypatch):
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path / "comma" / "params"))
  from openpilot.starpilot.bradley import steerwatchd
  from openpilot.starpilot.bradley.connect import daemon
  root = tmp_path / "comma" / "realdata"
  sidecars = tmp_path / "comma" / "bradley"
  sidecars.mkdir(parents=True)
  monkeypatch.setattr(daemon, "log_root", lambda: str(root))
  monkeypatch.setattr(steerwatchd, "sidecar_dir", lambda: str(sidecars))
  return types.SimpleNamespace(daemon=daemon, root=root, sidecars=sidecars)


class FakeSM:
  seen = {"deviceState": True}

  def __init__(self, metered=False):
    from openpilot.cereal import log
    self.state = types.SimpleNamespace(started=False, networkType=log.DeviceState.NetworkType.wifi, networkMetered=metered)

  def update(self, timeout=0):
    pass

  def __getitem__(self, key):
    return self.state


def drain_jobs(limit=200):
  for _ in range(limit):
    if not worker.run_one():
      # debounced jobs (video, hd) wait a minute: run them now
      if db.one("SELECT id FROM jobs WHERE state='queued'") is None:
        return
      db.run("UPDATE jobs SET run_after=0 WHERE state='queued'")
  raise AssertionError("jobs did not finish")


def test_pair_sync_browse_download(server, browser, device):
  # the drive the device holds: route A (3 segments, video, segment 2 with an rlog), route B still recording
  for idx in range(3):
    write_segment(str(device.root), ROUTE_A, 0, idx, video=True, rlog=idx == 2)
  write_segment(str(device.root), ROUTE_B, 1, 0, video=False)
  open(device.root / f"{ROUTE_B}--0" / "rlog.lock", "w").close()
  (device.sidecars / f"{ROUTE_A}.json").write_text(json.dumps({
    "version": 1, "route": ROUTE_A, "profile": "claude", "settings": {"LateralProfile": "claude"},
    "baseline": {"steer_actuator_delay": 0.35, "friction": 0.2, "lat_accel_factor": 1.45, "steer_ratio": 18.5},
    "summary": {"counts": {"late": 2, "overshoot": 0, "sharp": 1, "override": 1}, "curves": 4, "clean_curves": 3,
                "steer_s": 15.0, "limited_s": 3.0},
    "events": [{"kind": "late", "t": 3.2, "speed": 25.0, "request": 1.0, "actual": 0.6, "peak": 0.4, "duration": 0.3,
                "mono_ns": int(1003.2e9)}],
    "learned_start": {"delay": 0.45}, "learned_end": {"delay": 0.47, "friction": 0.21}}))

  # pair with a code from the web app
  code = browser.post(browser.base + "/api/v1/devices/pair").json()["code"]
  d = device.daemon
  with pytest.raises(RuntimeError, match="wrong or expired"):
    d.pair(f"127.0.0.1:{server.device_port}", "ZZZZZZ")
  cfg = d.pair(f"127.0.0.1:{server.device_port}", code.lower())
  assert cfg["token"].startswith("bcd_") and cfg["server"] == f"http://127.0.0.1:{server.device_port}"
  assert browser.get(f"{browser.base}/api/v1/devices/pair/{code}").json()["state"] == "paired"

  # the device port serves only the device protocol
  assert requests.get(f"http://127.0.0.1:{server.device_port}/api/v1/drives").status_code == 404
  # the web app needs its session or an agent token
  assert requests.get(f"{browser.base}/api/v1/drives").status_code == 401

  # sync until nothing is left; nothing on a metered connection
  client = d.Client(cfg)
  status = {"state": "idle"}
  with pytest.raises(d.Paused, match="metered"):
    d.sync(client, FakeSM(metered=True), status)
  assert db.one("SELECT COUNT(*) AS n FROM segments WHERE have LIKE '%qlog%'")["n"] == 0
  sent = d.sync(client, FakeSM(), status)
  assert sent == 3 + 3 + 1  # qlogs, qcameras, the one rlog; route B is still recording
  assert d.sync(client, FakeSM(), status) == 0

  drain_jobs()
  drives = browser.get(browser.base + "/api/v1/drives").json()["drives"]
  assert [x["name"] for x in drives] == [ROUTE_A]
  drive = drives[0]
  assert drive["profile_label"] == "Claude" and drive["files"]["qlog"] == 3 and drive["files"]["rlog"] == 1
  assert 0 < drive["engaged_pct"] < 100 and drive["distance"] > 100 and drive["overrides"] == 3
  assert drive["video"] and drive["sprite"]["frames"] == 3 and drive["poster"]
  assert drive["steer"]["counts"]["late"] == 2  # the device's file wins over the server's own count

  detail = browser.get(f"{browser.base}/api/v1/drives/{drive['id']}").json()
  assert detail["learned"]["end"]["delay"] == 0.47 and len(detail["video_map"]) == 3
  assert detail["video_map"][1][3] == pytest.approx(60.0, abs=0.5)  # segment 1 starts a minute into the drive
  timeline = browser.get(f"{browser.base}/api/v1/drives/{drive['id']}/timeline").json()
  assert timeline["duration"] > 120 and timeline["bookmarks"] == [1.5]
  assert timeline["steer"][0]["t"] == pytest.approx(3.2, abs=0.01)
  assert any(a["text"] == "Take Control" for a in timeline["alerts"])
  assert len(timeline["engaged"]) == 6  # each 6 s segment: engaged, a second off after the takeover, engaged again
  video = browser.get(f"{browser.base}/api/v1/drives/{drive['id']}/video.mp4", headers={"Range": "bytes=0-99"})
  assert video.status_code == 206 and len(video.content) == 100
  # a seek from a browser that accepts gzip: the bytes asked for, uncompressed, with their length (gzip broke seeking)
  size = int(video.headers["content-range"].split("/")[1])
  build = detail["video_v"]
  seek = browser.get(f"{browser.base}/api/v1/drives/{drive['id']}/video.mp4?v={build}",
                     headers={"Range": f"bytes={size // 2}-", "Accept-Encoding": "gzip, deflate, br"})
  assert seek.status_code == 206 and "content-encoding" not in seek.headers
  assert int(seek.headers["content-length"]) == size - size // 2 == len(seek.content)
  # one URL is one build of the video: an earlier build's URL is sent on to this one, never served this one's bytes
  stale = browser.get(f"{browser.base}/api/v1/drives/{drive['id']}/video.mp4?v=1000", headers={"Range": "bytes=0-99"},
                      allow_redirects=False)
  assert stale.status_code == 302 and stale.headers["location"].endswith(f"video.mp4?v={build}")

  # ask for full-resolution video: the device sends fcamera on its next sync
  for idx in range(3):
    write_segment(str(device.root), ROUTE_A, 0, idx, video=False, hd=True)
  browser.patch(f"{browser.base}/api/v1/drives/{drive['id']}", json={"want_hd": True})
  assert d.sync(client, FakeSM(), status) == 3
  drain_jobs()
  detail = browser.get(f"{browser.base}/api/v1/drives/{drive['id']}").json()
  assert detail["hd"] and len(detail["hd_map"]) == 3

  # Claude bundle: analysis arrays, summaries, the steering watch, README; no GPS anywhere
  zipped = browser.get(f"{browser.base}/api/v1/download", params={"kind": "claude", "routes": drive["id"]})
  assert zipped.ok
  with zipfile.ZipFile(io.BytesIO(zipped.content)) as z:
    names = set(z.namelist())
    assert {"README.md", "drives.json", "summary.jsonl", "learned_history.json", f"steering/{ROUTE_A}.json"} <= names
    assert {f"segments/{ROUTE_A}--{i}.npz" for i in range(3)} <= names
    sources = {s["segment"]: s["source"] for s in json.loads(z.read("drives.json"))[0]["segment_files"]}
    assert sources[f"{ROUTE_A}--2"] == "rlog" and sources[f"{ROUTE_A}--0"] == "qlog"
    with np.load(io.BytesIO(z.read(f"segments/{ROUTE_A}--2.npz"))) as arrays:
      assert len(arrays["cs.t"]) == 600  # the rlog: 100 Hz
    assert not any("gps" in n.lower() for n in names)
    assert b"latitude" not in z.read("drives.json")
  light = browser.get(f"{browser.base}/api/v1/download", params={"kind": "claude", "routes": drive["id"], "light": 1})
  with zipfile.ZipFile(io.BytesIO(light.content)) as z, np.load(io.BytesIO(z.read(f"segments/{ROUTE_A}--2.npz"))) as arrays:
    assert len(arrays["cs.t"]) == 60

  # raw logs, by "recent"
  raw = browser.get(f"{browser.base}/api/v1/download", params={"kind": "logs", "all": 1})
  with zipfile.ZipFile(io.BytesIO(raw.content)) as z:
    assert f"{ROUTE_A}--2/rlog.zst" in z.namelist() and not any(n.endswith(".ts") for n in z.namelist())

  # an agent token works without the browser session, and is shown once
  token = browser.post(browser.base + "/api/v1/tokens", json={"name": "claude"}).json()["token"]
  agent = requests.get(f"{browser.base}/api/v1/drives/{ROUTE_A}", headers={"Authorization": f"Bearer {token}"})
  assert agent.ok and agent.json()["id"] == drive["id"]
  assert "token" not in json.dumps(browser.get(browser.base + "/api/v1/tokens").json()["tokens"][0])

  # delete: gone for good, never asked for again
  browser.delete(f"{browser.base}/api/v1/drives/{drive['id']}")
  assert browser.get(browser.base + "/api/v1/drives").json()["drives"] == []
  plan = client.json("POST", "/api/device/inventory", d.inventory())
  assert not any(s.startswith(ROUTE_A) for s, _ in plan["upload"])


def test_unknown_device_must_pair_again(server):
  from openpilot.starpilot.bradley.connect import daemon
  client = daemon.Client({"server": f"http://127.0.0.1:{server.device_port}", "token": "bcd_nope", "tailscale": False})
  with pytest.raises(PermissionError):
    client.json("POST", "/api/device/hello", {})


def test_cross_site_writes_are_refused(server, browser):
  plain = requests.Session()
  plain.cookies.update(browser.cookies)
  assert plain.post(browser.base + "/api/v1/tokens", json={}).status_code == 403
  assert browser.post(browser.base + "/api/v1/tokens", json={}).ok


def test_allowed_users(server, browser):
  app_module._state["settings"] = settings_module.Settings(**{**server.__dict__, "allowed_users": ("bradley@example.com",)})
  try:
    assert requests.get(browser.base + "/").status_code == 403
    assert requests.get(browser.base + "/", headers={"Tailscale-User-Login": "Bradley@example.com"}).ok
  finally:
    app_module._state["settings"] = server


def test_bad_names_are_refused(server):
  db.run("INSERT INTO devices(id, name, token_hash, created) VALUES('00000000000000aa', 't', ?, 0)",
         __import__("hashlib").sha256(b"bcd_t").hexdigest())
  base = f"http://127.0.0.1:{server.device_port}/api/device/upload"
  headers = {"Authorization": "Bearer bcd_t"}
  for segment, name in (("..--x--1", "qlog"), (f"{ROUTE_A}--1", "evil.sh"), (f"{ROUTE_A}--x", "qlog")):
    assert requests.put(f"{base}/{segment}/{name}", data=b"x", headers=headers).status_code in (400, 404)
  assert requests.put(f"{base}/{ROUTE_A}--1/qlog", data=b"x", headers=headers).ok
  assert os.path.isfile(os.path.join(server.data_dir, "store", "00000000000000aa", ROUTE_A, "1", "qlog"))
