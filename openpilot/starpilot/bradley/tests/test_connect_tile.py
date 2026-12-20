"""Bradley's menu: the home screen's CONNECT tile."""
import pytest

from openpilot.starpilot.bradley.connect.tile import BAD, BUSY, OK, WARN, tile

NOW, WALL = 1000.0, 1_800_000_000.0


def st(**kw):
  return {"mono": NOW - 1, "last_ok": WALL - 7200, **kw}


@pytest.mark.parametrize("status, expected", [
  (None, ("BC", "STOPPED", WARN)),
  ({"mono": NOW - 60, "state": "idle", "last_ok": WALL}, ("BC", "STOPPED", WARN)),
  (st(state="unpaired"), ("BRADLEY", "NOT SET UP", WARN)),
  (st(state="idle", last_ok=WALL - 30), ("BC ONLINE", "SYNCED", OK)),
  (st(state="idle", last_ok=0), ("BC", "CONNECTING", BUSY)),
  (st(state="syncing", left=12), ("BC ONLINE", "SYNC 12", BUSY)),
  (st(state="syncing", message="checking with the server"), ("BC ONLINE", "CHECKING", BUSY)),
  (st(state="waiting", message="waiting for Wi-Fi"), ("NO WI-FI", "LAST 2H", WARN)),
  (st(state="waiting", message="Wi-Fi is metered", last_ok=WALL - 300), ("METERED", "LAST 5M", WARN)),
  (st(state="unreachable", ts="needs_login"), ("TS DOWN", "LAST 2H", WARN)),
  (st(state="unreachable", ts="running"), ("NO SERVER", "LAST 2H", WARN)),
  (st(state="unreachable"), ("NO SERVER", "LAST 2H", WARN)),
  (st(state="error", last_ok=0), ("BC ERROR", "NEVER SYNCED", BAD)),
  (st(state="waiting", message="waiting for Wi-Fi", last_ok=WALL - 3 * 86400), ("NO WI-FI", "LAST 3D", WARN)),
])
def test_tile(status, expected):
  assert tile(status, NOW, WALL) == expected
