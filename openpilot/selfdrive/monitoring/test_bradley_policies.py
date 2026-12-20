"""Bradley's driver monitoring policies: starpilot (this branch's), frogpilot (mazda-frogpilot's), relaxed."""
from types import SimpleNamespace

import pytest

from opendbc.car.mazda import bradley
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.realtime import DT_DMON
from openpilot.selfdrive.monitoring.policy import DRIVER_MONITOR_SETTINGS, DriverMonitoring

AlertLevel = log.DriverMonitoringState.AlertLevel


@pytest.fixture(autouse=True)
def _isolated_params(tmp_path, monkeypatch):
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path / "params" / "d"))


def _driver(distracted: bool):
  ds = log.DriverStateV2.new_message()
  d = ds.leftDriverData
  d.faceOrientation = [0., 0., 0.]
  d.facePosition = [0., 0.]
  d.faceProb = 1.
  d.leftEyeProb = d.rightEyeProb = 1.
  d.leftBlinkProb = d.rightBlinkProb = 1. * distracted
  d.faceOrientationStd = [0., 0., 0.]
  d.facePositionStd = [0., 0.]
  return ds


def _sm(distracted=True, v_ego=20.0, standstill=False, enabled=True):
  return {
    'carState': car.CarState(vEgo=v_ego, standstill=standstill, gearShifter=car.CarState.GearShifter.drive),
    'selfdriveState': SimpleNamespace(enabled=enabled),
    'modelV2': SimpleNamespace(meta=SimpleNamespace(disengagePredictions=SimpleNamespace(brakeDisengageProbs=[0.0]))),
    'extrinsicsCalibration': SimpleNamespace(rpyCalib=[0.0, 0.0, 0.0]),
    'driverStateV2': _driver(distracted),
  }


def _first_time_at(policy: str, seconds: float, **sm_kwargs) -> dict:
  """Engaged and looking away the whole time: when each alert level first shows, in seconds."""
  DM = DriverMonitoring(settings=DRIVER_MONITOR_SETTINGS(policy=policy))
  sm = _sm(**sm_kwargs)
  first = {}
  for i in range(int(seconds / DT_DMON)):
    DM.run_step(sm)
    first.setdefault(int(DM.alert_level), i * DT_DMON)
  return first, DM


@pytest.mark.parametrize("policy, red", [("starpilot", 13.), ("frogpilot", 11.), ("relaxed", 20.)])
def test_red_alert_comes_at_each_policys_time(policy, red):
  first, _ = _first_time_at(policy, 40)
  # the distraction filter takes ~1 s to call a driver distracted, so each alert shows a little after its nominal time
  assert red < first[AlertLevel.three] < red + 2.5
  assert first[AlertLevel.one] < first[AlertLevel.two] < first[AlertLevel.three]


def test_starpilot_keeps_this_branchs_timings_and_timed_lockout():
  s = DRIVER_MONITOR_SETTINGS()
  assert (s._VISION_POLICY_ALERT_1_TIMEOUT, s._VISION_POLICY_ALERT_2_TIMEOUT, s._VISION_POLICY_ALERT_3_TIMEOUT) == (5., 8., 13.)
  assert (s._WHEELTOUCH_POLICY_ALERT_1_TIMEOUT, s._WHEELTOUCH_POLICY_ALERT_2_TIMEOUT,
          s._WHEELTOUCH_POLICY_ALERT_3_TIMEOUT) == (5., 15., 25.)
  assert not s._LOCKOUT_FOR_DRIVE and s._MAX_ALERT_3 == 2 and not s._LOWSPEED_IS_STANDSTILL
  assert DRIVER_MONITOR_SETTINGS(policy="nonsense").policy == "starpilot"


def test_unanswered_red_locks_out_for_the_drive_without_a_countdown():
  _, star = _first_time_at("starpilot", 40)
  _, frog = _first_time_at("frogpilot", 40)
  assert star.lockout_active and frog.lockout_active
  assert star.get_state_packet().driverMonitoringState.lockoutMinutesRemaining >= 1
  assert frog.get_state_packet().driverMonitoringState.lockoutMinutesRemaining == 0  # "until the car is turned off"

  # disengaged and watching the road: starpilot's first lockout ends after a minute, the drive lockout doesn't
  for DM in (star, frog):
    for _ in range(int(90 / DT_DMON)):
      DM.run_step(_sm(distracted=False, enabled=False))
  assert not star.lockout_active
  assert frog.lockout_active


def test_unanswered_red_still_slows_the_car_in_every_policy():
  for policy in bradley.DM_POLICIES:
    _, DM = _first_time_at(policy, 30)
    assert DM.get_state_packet().driverMonitoringState.noResponseForceDecel, policy


def test_frogpilot_holds_alerts_back_only_at_a_standstill():
  # 2 m/s, rolling: starpilot (below 10 km/h) holds back, frogpilot alerts
  star, _ = _first_time_at("starpilot", 30, v_ego=2.0)
  frog, _ = _first_time_at("frogpilot", 30, v_ego=2.0)
  assert AlertLevel.three not in star
  assert AlertLevel.three in frog
  # stopped: frogpilot holds back too
  stopped, _ = _first_time_at("frogpilot", 30, v_ego=0.0, standstill=True)
  assert AlertLevel.three not in stopped and AlertLevel.two not in stopped


def test_setting_is_saved_and_checked(tmp_path, monkeypatch):
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path / "params" / "d"))
  assert bradley.driver_monitoring_policy() == bradley.DM_FROGPILOT
  bradley.save(bradley.DRIVER_MONITORING, bradley.DM_RELAXED)
  assert bradley.driver_monitoring_policy() == bradley.DM_RELAXED
  with pytest.raises(ValueError):
    bradley.save(bradley.DRIVER_MONITORING, "off")
  assert bradley.load()[bradley.DRIVER_MONITORING] == bradley.DM_RELAXED
