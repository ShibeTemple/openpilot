"""Segments the comma deleted before they synced (missed sync), and the synced list the comma uses to delete first."""
import sqlite3

import pytest

from bradley_connect import app as app_module, db, device_api, settings as settings_module, web_api

ROUTE = "0000002a--5c3a2b1d1e"
DEVICE = {"id": "00000000000000aa"}
FULL = {"qlog.zst": 10, "qcamera.ts": 20, "rlog.zst": 30}


@pytest.fixture(autouse=True)
def server(tmp_path):
  app_module.configure(settings_module.Settings(data_dir=str(tmp_path / "data"), worker=False))
  db.run("INSERT INTO devices(id, name, token_hash, created) VALUES(?, 't', 'h', 0)", DEVICE["id"])


def inventory(*idxs, files=FULL):
  return {"segments": [{"name": f"{ROUTE}--{i}", "files": dict(files)} for i in idxs], "sidecars": {}}


def received(idx, files):
  for name, size in files.items():
    device_api._received(DEVICE["id"], ROUTE, idx, name, size)


def counts():
  route_id = db.one("SELECT id FROM routes WHERE name=?", ROUTE)["id"]
  return web_api._file_counts([route_id])[route_id]


def test_deleted_on_the_comma_is_missed_not_waiting():
  device_api.plan(DEVICE, inventory(0, 1, 2), "all")
  received(0, FULL)
  received(1, {"qlog.zst": 10})  # its video and rlog never arrived
  device_api.plan(DEVICE, inventory(2), "all")  # the comma deleted 0 and 1 to make room
  c = counts()
  assert c["missed"] == 1 and c["qcamera_missed"] == 1 and c["rlog_missed"] == 1 and c["qlog_missed"] == 0
  assert c["qcamera_on_device"] == 1  # only segment 2 is still waiting on the comma
  assert c["qlog"] == 2  # what arrived is kept


def test_a_segment_listed_again_is_no_longer_gone():
  device_api.plan(DEVICE, inventory(0, 1), "all")
  device_api.plan(DEVICE, inventory(1), "all")
  device_api.plan(DEVICE, inventory(0, 1), "all")
  assert counts()["missed"] == 0 and counts()["qcamera_on_device"] == 2


def test_an_empty_inventory_marks_nothing():
  device_api.plan(DEVICE, inventory(0, 1), "all")
  device_api.plan(DEVICE, {"segments": [], "sidecars": {}}, "all")
  assert counts()["missed"] == 0 and counts()["qcamera_on_device"] == 2


def test_hd_video_never_counts_as_missed():
  device_api.plan(DEVICE, inventory(0, files={**FULL, "fcamera.hevc": 99}), "all")
  received(0, FULL)
  device_api.plan(DEVICE, inventory(1), "all")
  assert counts()["missed"] == 0


def test_synced_lists_only_segments_the_server_has_everything_for():
  device_api.plan(DEVICE, inventory(0, 1, 2), "all")
  received(0, FULL)
  received(1, {"qlog.zst": 10, "qcamera.ts": 20})  # no rlog yet
  received(2, {"qlog.zst": 10, "qcamera.ts": 5, "rlog.zst": 30})  # a short video: not the comma's file
  plan = device_api.plan(DEVICE, inventory(0, 1, 2), "all")
  assert plan["synced"] == [f"{ROUTE}--0"]
  # rlogs only on request: segment 1 is complete without its rlog
  assert device_api.plan(DEVICE, inventory(0, 1, 2), "none")["synced"] == [f"{ROUTE}--0", f"{ROUTE}--1"]


def test_requested_hd_must_arrive_before_synced():
  device_api.plan(DEVICE, inventory(0, files={**FULL, "fcamera.hevc": 99}), "all")
  received(0, FULL)
  assert device_api.plan(DEVICE, inventory(0, files={**FULL, "fcamera.hevc": 99}), "all")["synced"] == [f"{ROUTE}--0"]
  db.run("UPDATE routes SET want_hd=1")
  assert device_api.plan(DEVICE, inventory(0, files={**FULL, "fcamera.hevc": 99}), "all")["synced"] == []


def test_drives_deleted_in_the_web_app_count_as_synced():
  device_api.plan(DEVICE, inventory(0), "all")
  db.run("UPDATE routes SET hidden=1")
  assert device_api.plan(DEVICE, inventory(0), "all")["synced"] == [f"{ROUTE}--0"]


def test_old_database_gets_the_gone_column(tmp_path):
  path = str(tmp_path / "old.db")
  with sqlite3.connect(path) as c:
    c.execute(" ".join(("CREATE TABLE segments (route_id INTEGER NOT NULL, idx INTEGER NOT NULL, on_device TEXT, have TEXT,",
                        "parsed REAL, wall REAL, t0 INTEGER, duration REAL, PRIMARY KEY(route_id, idx))")))
    c.execute("INSERT INTO segments(route_id, idx) VALUES(1, 0)")
  db.configure(path)
  db.configure(path)  # twice: the migration is idempotent
  assert db.one("SELECT gone FROM segments WHERE route_id=1")["gone"] is None


def test_device_tags_the_synced_segments(tmp_path):
  import os
  from openpilot.starpilot.bradley.connect import daemon
  from openpilot.system.loggerd.synced_attr import SYNCED_ATTR_NAME, SYNCED_ATTR_VALUE
  (tmp_path / f"{ROUTE}--0").mkdir()
  try:
    os.setxattr(tmp_path, "user.probe", b"1")
  except OSError:
    pytest.skip("no user xattrs on this filesystem")
  names = [f"{ROUTE}--0", f"{ROUTE}--9", "../escape", "nodashes", 7]
  assert daemon.mark_synced(names, root=str(tmp_path)) == 1
  assert os.getxattr(tmp_path / f"{ROUTE}--0", SYNCED_ATTR_NAME) == SYNCED_ATTR_VALUE
  assert daemon.mark_synced(names, root=str(tmp_path)) == 0  # already tagged: nothing rewritten


def test_segments_deleted_before_the_comma_ever_listed_them_are_missed():
  # the comma kept only 3..5 of a drive: 0..2 were freed before any sync, so the server never heard of them
  device_api.plan(DEVICE, inventory(3, 4, 5), "all")
  for idx in (3, 4, 5):
    received(idx, FULL)
  c = counts()
  assert c["segments"] == 6 and c["missed"] == 3 and c["qlog_missed"] == 3 and c["qcamera_missed"] == 3
  assert c["qlog"] == 3 and c["on_device"] == 3  # not "Uploading 3/6": nothing is left to wait for
  route_id = db.one("SELECT id FROM routes WHERE name=?", ROUTE)["id"]
  first = db.one("SELECT * FROM segments WHERE route_id=? AND idx=0", route_id)
  assert web_api._segment_missed(first) == list(web_api.NEVER_LISTED)  # the drive page marks it missed
  device_api.plan(DEVICE, inventory(3, 4, 5), "all")  # the next sync changes nothing
  assert counts()["missed"] == 3


def test_a_hole_the_comma_later_lists_is_no_longer_missed():
  device_api.plan(DEVICE, inventory(0, 2), "all")
  assert counts()["missed"] == 1
  device_api.plan(DEVICE, inventory(0, 1, 2), "all")  # listed after all (an inventory that skipped it)
  assert counts()["missed"] == 0 and counts()["on_device"] == 3


def test_existing_drives_get_their_holes_once(tmp_path):
  from bradley_connect import worker
  worker.configure_for_tests(str(tmp_path / "data"))
  device_api.plan(DEVICE, inventory(3, 4), "all")
  route_id = db.one("SELECT id FROM routes WHERE name=?", ROUTE)["id"]
  db.run("DELETE FROM segments WHERE route_id=? AND idx < 3", route_id)  # as on a server from before 1.2.3
  db.run("DELETE FROM meta WHERE key=?", worker.HOLES_KEY)
  assert worker.mark_holes() == 3 and counts()["missed"] == 3
  assert worker.mark_holes() == 0  # once
