"""Bradley: a driver who doesn't answer a red attention alert. openpilot keeps steering and slows the car to a stop in
its lane (controlsState.forceDecel -> CarControl.driverMonitoringEscalation); on the CX-30 that slowdown has to reach the
pedals in every mode where openpilot runs gas and brake, MRCC's set speed notwithstanding."""
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.mazda import bradley, mazdacan
from opendbc.car.mazda.tests.test_gen2_crawl_zone import Drive, op

LongCtrlState = structs.CarControl.Actuators.LongControlState
HIGHWAY = 30.  # m/s
CRUISING = op(0.0)  # MRCC holding its set speed


def step(d, escalation, accel=-1.0, stock=CRUISING, v_ego=HIGHWAY):
  CC = structs.CarControl(longActive=True, latActive=True, driverMonitoringEscalation=escalation)
  CC.actuators.accel = accel
  CC.actuators.torque = 0.3
  CC.actuators.longControlState = LongCtrlState.pid
  CS = SimpleNamespace(
    out=SimpleNamespace(vEgo=v_ego, standstill=False, steeringTorque=0., gasPressed=False),
    acc={"ACCEL_CMD": stock, "ACC_ENABLED": 1, "RESUME": 0, "HOLD": 0},
    op_crawl=False, distance_setting=3, cam_lkas=0, cp=SimpleNamespace(vl={"ACC": {"ACCEL_CMD": stock}}),
    openpilot_lead_status=False, openpilot_lead_d_rel=0., openpilot_lead_v_rel=0., openpilot_experimental_mode=False)
  actuators, _ = d.cc.update(CC.as_reader(), CS, 0)
  return CS.acc["ACCEL_CMD"], actuators


@pytest.fixture
def torques(monkeypatch):
  sent = []
  real = mazdacan.create_steering_control

  def record(packer, CP, frame, apply_torque, *a, **k):
    sent.append(apply_torque)
    return real(packer, CP, frame, apply_torque, *a, **k)
  monkeypatch.setattr(mazdacan, "create_steering_control", record)
  return sent


def test_blended_at_highway_speed_hands_the_slowdown_to_the_car(torques):
  d = Drive()
  for _ in range(300):  # attentive: nothing asks for openpilot, MRCC keeps its set speed
    cmd, _ = step(d, escalation=False)
  assert d.cc.blend_coeff == 0. and cmd == pytest.approx(CRUISING)

  for _ in range(400):  # 4 s unanswered: openpilot has the pedals and is slowing the car
    cmd, actuators = step(d, escalation=True)
  assert d.cc.blend_coeff == 1.
  assert cmd < op(-0.5)
  assert actuators.torque != 0 and torques[-1] != 0  # and it never stopped steering


def test_mrcc_stop_and_go_keeps_openpilots_slowdown(monkeypatch):
  monkeypatch.setattr(bradley, "_mrcc_sng_enabled", lambda: True)
  d = Drive()
  d.cc.blended_acc = False  # MRCC S&G runs openpilot long underneath, then puts MRCC's command back
  for _ in range(300):
    cmd, _ = step(d, escalation=False)
  assert cmd == pytest.approx(CRUISING)
  for _ in range(300):
    cmd, _ = step(d, escalation=True)
  assert cmd < op(-0.5)


def test_mrcc_command_only_stays_when_openpilot_has_long():
  cp = SimpleNamespace(carFingerprint=bradley.CAR.MAZDA_CX_30, openpilotLongitudinalControl=True)
  cs = SimpleNamespace(acc={"ACCEL_CMD": op(-1.0), "ACC_ENABLED": 1}, cp=SimpleNamespace(vl={"ACC": {"ACCEL_CMD": CRUISING}}))
  original = bradley._mrcc_sng_enabled
  try:
    bradley._mrcc_sng_enabled = lambda: True
    assert bradley.mrcc_accel_command(cp, cs, -1.0, escalation=True) == -1.0 and cs.acc["ACCEL_CMD"] == op(-1.0)
    assert bradley.mrcc_accel_command(cp, cs, -1.0) == pytest.approx(0.0) and cs.acc["ACCEL_CMD"] == CRUISING
  finally:
    bradley._mrcc_sng_enabled = original
