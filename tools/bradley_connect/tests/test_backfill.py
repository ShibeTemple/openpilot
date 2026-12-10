"""The 1.2.0 backfill: every segment with a log is reanalyzed once per extract_lateral version."""
import os

import numpy as np
import pytest
import zstandard

from bradley_connect import app as app_module, db, device_api, logs, settings as settings_module, worker
from bradley_connect.vendor import extract_lateral

from synth import segment_log

ROUTE = "0000002a--5c3a2b1d1e"
DEVICE = "00000000000000aa"


@pytest.fixture(autouse=True)
def server(tmp_path):
  data = str(tmp_path / "data")
  app_module.configure(settings_module.Settings(data_dir=data, worker=False))
  worker.configure_for_tests(data)
  db.run("INSERT INTO devices(id, name, token_hash, created) VALUES(?, 't', 'h', 0)", DEVICE)
  segs = [{"name": f"{ROUTE}--{i}", "files": {"qlog.zst": 1, "rlog.zst": 1}} for i in range(3)]
  device_api.plan({"id": DEVICE}, {"segments": segs, "sidecars": {}}, "all")
  cctx = zstandard.ZstdCompressor()
  for idx, name, hz in ((0, "qlog.zst", 10.0), (1, "rlog.zst", 100.0)):  # segment 2 has no log on the server
    path = worker.paths().raw(DEVICE, ROUTE, idx, name)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
      f.write(cctx.compress(segment_log(42, idx, 4.0, hz)))


def queued():
  return sorted(r["key"].split(":")[1] for r in db.q("SELECT key FROM jobs WHERE kind='reanalyze' AND state='queued'"))


def test_backfill_queues_each_segment_with_a_log_once():
  assert worker.schedule_backfill() == 4  # a reanalyze and a reparse each
  assert queued() == ["0", "1"]
  assert db.get_meta(worker.PARSE_KEY) == logs.PARSE_VERSION
  assert db.get_meta(worker.BACKFILL_KEY) == extract_lateral.VERSION
  assert worker.schedule_backfill() == 0  # a restart, or a redeploy of the same version
  assert len(queued()) == 2
  delay = db.one("SELECT run_after - created AS d FROM jobs WHERE kind='reanalyze'")["d"]
  assert delay >= worker.BACKFILL_DELAY - 1


def test_a_new_version_backfills_again():
  db.set_meta(worker.PARSE_KEY, logs.PARSE_VERSION)
  db.set_meta(worker.BACKFILL_KEY, extract_lateral.VERSION - 1)
  assert worker.schedule_backfill() == 2


def test_reanalyze_writes_the_speed_control_fields():
  route_id = db.one("SELECT id FROM routes WHERE name=?", ROUTE)["id"]
  seg = worker.paths().derived(DEVICE, ROUTE, "seg")
  for idx, kind in ((0, "qlog"), (1, "rlog")):
    worker.job_reanalyze(f"{route_id}:{idx}")
    with np.load(os.path.join(seg, f"{idx}.{kind}.npz")) as z:
      for key in ("plan.aTarget", "plan.shouldStop", "lead.dRel", "lead.present", "cs.aEgo", "cc.accel"):
        assert key in z.files, key
      assert z["plan.shouldStop"].any() and z["lead.present"].all()
  assert not os.path.exists(os.path.join(seg, "1.qlog.npz"))
  worker.job_reanalyze(f"{route_id}:2")  # nothing on the server: nothing written, no error
  assert not os.path.exists(os.path.join(seg, "2.qlog.npz"))


def test_old_maps_and_offsets_are_mended():
  """Parsed before 1.2.2, every segment's t0 was the drive's start: the reparse gives each its own, and the drive
  rebuild puts the offsets into the video map (the video itself is left alone)."""
  import json
  route = db.one("SELECT * FROM routes WHERE name=?", ROUTE)
  db.run("UPDATE segments SET t0=? WHERE route_id=?", 123, route["id"])
  assert worker._route_offsets(route) == {}  # one t0 for all: fall back to a minute per segment
  vj = worker.paths().derived(DEVICE, ROUTE, "video.json")
  os.makedirs(os.path.dirname(vj), exist_ok=True)
  with open(vj, "w") as f:
    json.dump({"map": [[0, 0.0, 4.0, 0.0], [1, 4.0, 4.0, 0.0]]}, f)
  for idx in (0, 1):
    worker.job_reparse(f"{route['id']}:{idx}")
  worker.job_route(str(route["id"]))
  with open(vj) as f:
    rows = json.load(f)["map"]
  assert [r[:3] for r in rows] == [[0, 0.0, 4.0], [1, 4.0, 4.0]]
  assert rows[0][3] == pytest.approx(0.0, abs=0.1) and rows[1][3] == pytest.approx(60.0, abs=0.1)
