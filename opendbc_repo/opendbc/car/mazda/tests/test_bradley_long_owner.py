"""Bradley's menu: the pedal-owner report behind the onroad bar (display only)."""
import os
from types import SimpleNamespace as NS
from unittest.mock import patch

import pytest

from opendbc.car.mazda import bradley
from opendbc.car.mazda.values import CAR


def frame(*, long_active=True, acc_enabled=True, standstill=False):
  cp = NS(carFingerprint=CAR.MAZDA_CX_30, openpilotLongitudinalControl=True)
  cs = NS(acc={"ACC_ENABLED": acc_enabled}, out=NS(standstill=standstill))
  cc = NS(longActive=long_active)
  return cp, cs, cc


@pytest.fixture
def owner_file(tmp_path):
  with patch.object(bradley, "OWNER_PATH", str(tmp_path / "owner")), \
       patch.object(bradley, "_display_enabled_at_start", return_value=True), \
       patch.dict(bradley._owner_last, {"value": "", "t": 0.0}):
    yield


@pytest.fixture
def sng(request):
  with patch.object(bradley, "_mrcc_sng_enabled", return_value=request.param):
    yield


@pytest.mark.parametrize("sng", [False], indirect=True)
def test_share_by_mode(sng):
  assert bradley.openpilot_long_share(*frame(long_active=False, acc_enabled=False), 0.0, True) is None
  assert bradley.openpilot_long_share(*frame(long_active=False), 0.7, True) == 0.0  # MRCC-only / passthrough
  assert bradley.openpilot_long_share(*frame(), 0.0, False) == 1.0  # openpilot mode
  assert bradley.openpilot_long_share(*frame(), 0.37, True) == pytest.approx(0.37)  # blended crossfade
  assert bradley.openpilot_long_share(*frame(), 1.4, True) == 1.0


@pytest.mark.parametrize("sng", [True], indirect=True)
def test_share_mrcc_stop_and_go(sng):
  assert bradley.openpilot_long_share(*frame(), 1.0, True) == 0.0  # MRCC drives even if the blend says openpilot
  assert bradley.openpilot_long_share(*frame(standstill=True), 0.0, True) == 1.0  # the comma owns the stop


@pytest.mark.parametrize("sng", [False], indirect=True)
def test_report_round_trip_and_staleness(owner_file, sng):
  with patch.object(bradley.time, "monotonic", return_value=100.0):
    bradley.report_long_owner(*frame(), 0.43, True)
    assert bradley.read_long_owner() == pytest.approx(0.4)
  with patch.object(bradley.time, "monotonic", return_value=100.0 + bradley.OWNER_STALE_S + 0.1):
    assert bradley.read_long_owner() is None  # card stopped reporting
  with patch.object(bradley.time, "monotonic", return_value=200.0):
    bradley.report_long_owner(*frame(long_active=False, acc_enabled=False), 0.0, True)
    assert bradley.read_long_owner() is None  # cruise off: no bar


@pytest.mark.parametrize("sng", [False], indirect=True)
def test_writes_only_on_change_or_heartbeat(owner_file, sng):
  with patch.object(bradley.time, "monotonic", return_value=10.0):
    bradley.report_long_owner(*frame(), 1.0, False)
  mtime = os.stat(bradley.OWNER_PATH).st_mtime_ns
  os.utime(bradley.OWNER_PATH, ns=(0, 0))
  with patch.object(bradley.time, "monotonic", return_value=10.5):
    bradley.report_long_owner(*frame(), 1.0, False)
  assert os.stat(bradley.OWNER_PATH).st_mtime_ns == 0  # unchanged and inside the heartbeat: not rewritten
  with patch.object(bradley.time, "monotonic", return_value=11.1):
    bradley.report_long_owner(*frame(), 1.0, False)
  assert os.stat(bradley.OWNER_PATH).st_mtime_ns != 0 and mtime


@pytest.mark.parametrize("sng", [False], indirect=True)
def test_never_raises_into_the_control_loop(sng):
  with patch.object(bradley, "_display_enabled_at_start", return_value=True):
    with patch.object(bradley, "OWNER_PATH", "/nonexistent/dir/owner"):
      bradley.report_long_owner(*frame(), 1.0, False)  # unwritable path is swallowed
    cp, cs, cc = frame()
    cs.acc = {}  # malformed state is swallowed too
    bradley.report_long_owner(cp, cs, NS(longActive=False), 0.0, False)


@pytest.mark.parametrize("sng", [False], indirect=True)
def test_display_off_writes_nothing(tmp_path, sng):
  path = tmp_path / "owner"
  with patch.object(bradley, "OWNER_PATH", str(path)), patch.object(bradley, "_display_enabled_at_start", return_value=False):
    bradley.report_long_owner(*frame(), 1.0, False)
  assert not path.exists()


def test_display_defaults_off(tmp_path):
  with patch.dict(os.environ, {"PARAMS_ROOT": str(tmp_path / "params")}):
    assert bradley.load()[bradley.BRADLEY_DISPLAY] is False
