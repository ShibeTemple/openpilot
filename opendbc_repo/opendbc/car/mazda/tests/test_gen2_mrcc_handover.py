"""CX-30 (GEN2) blended ACC: handing over from MRCC to openpilot while a lead is stopping ahead.

Reported on the highway: MRCC (blue) braking for traffic, the bar turns white, the car eases off the brake for a
second, then brakes again. Two causes, both covered here: openpilot's PI integrated MRCC's braking as 'too slow'
and released that at the handover, and openpilot's shorter gap could ask for less braking than MRCC was applying.
"""
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.mazda.carcontroller import ACCEL_CMD_SCALE
from opendbc.car.mazda.gen2_longitudinal import KI, KP, policy_for
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.tests.test_gen2_longitudinal import make_cp
from opendbc.car.mazda.values import CAR
from openpilot.common.pid import PIDController
from openpilot.common.realtime import DT_CTRL

LongCtrlState = structs.CarControl.Actuators.LongControlState


@pytest.fixture(autouse=True)
def stalk_experimental_on(monkeypatch):
  """27jwong's 4-bar demand, which these tests describe, is Bradley's STALK_EXPERIMENTAL toggle (default off)."""
  from opendbc.car.mazda import bradley, carcontroller
  monkeypatch.setattr(carcontroller, "stalk_experimental_enabled", lambda: True)
  monkeypatch.setattr(bradley, "stalk_experimental_enabled", lambda: True)
HIGHWAY = 25.


def cmd(accel):
  return 2000 + accel * ACCEL_CMD_SCALE


def accel_of(command):
  return (command - 2000) / ACCEL_CMD_SCALE


def step(cc, op_accel, stock_accel, *, lead_v_rel, lead_d=30., distance_setting=3, v_ego=HIGHWAY):
  CC = structs.CarControl(longActive=True)
  CC.actuators.accel = op_accel
  CC.actuators.longControlState = LongCtrlState.pid
  CS = SimpleNamespace(
    out=SimpleNamespace(vEgo=v_ego, standstill=False, steeringTorque=0., gasPressed=False),
    acc={"ACCEL_CMD": cmd(stock_accel), "ACC_ENABLED": 1, "RESUME": 0, "HOLD": 0},
    op_crawl=False, distance_setting=distance_setting, cam_lkas=0,
    openpilot_lead_status=True, openpilot_lead_d_rel=lead_d, openpilot_lead_v_rel=lead_v_rel,
    openpilot_experimental_mode=False)
  cc.update(CC.as_reader(), CS, 0)
  return accel_of(CS.acc["ACCEL_CMD"])


def controller():
  ci = CarInterface(CarInterface.get_params(CAR.MAZDA_CX_30, gen_empty_fingerprint(), [], False, False, False))
  ci.CC.blended_acc = True
  return ci.CC


def test_handover_never_brakes_less_than_mrcc_with_a_closing_lead():
  cc = controller()
  # lead slowing hard: MRCC brakes at -1.5 while openpilot, with its shorter gap, still asks for +0.3
  sent = [step(cc, 0.3, -1.5, lead_v_rel=-4.0) for _ in range(500)]
  assert cc.blend_coeff == 1.0  # handed over (closing lead)
  assert max(sent) <= -1.5 + 1e-6


def test_floor_lets_openpilot_brake_harder():
  cc = controller()
  sent = [step(cc, -2.5, -1.0, lead_v_rel=-4.0) for _ in range(500)]
  assert np.isclose(sent[-1], -2.5, atol=1e-3)


def test_no_floor_when_the_lead_is_not_closing_or_mrcc_is_not_braking():
  cc = controller()
  for _ in range(500):  # crossfade to openpilot on the closest stalk setting, lead pulling away
    sent = step(cc, 0.5, -1.0, lead_v_rel=1.0, distance_setting=1)
  assert np.isclose(sent, 0.5, atol=1e-3)
  cc = controller()
  for _ in range(500):  # closing lead, MRCC coasting
    sent = step(cc, 0.5, 0.0, lead_v_rel=-4.0)
  assert np.isclose(sent, 0.5, atol=1e-3)


def test_closest_stalk_setting_is_openpilots_outright():
  cc = controller()
  for _ in range(500):
    sent = step(cc, 0.3, -1.5, lead_v_rel=-4.0, distance_setting=1)
  assert np.isclose(sent, 0.3, atol=1e-3)


def run_pid(policy, pid, target, a_ego, sent):
  error = target - a_ego
  last = getattr(run_pid, "last", 0.0)
  freeze = policy.prepare_pid(pid, target, error, HIGHWAY, last, (-3.5, 2.0), sent_accel=sent)
  out = policy.shape_output(float(pid.update(error, speed=HIGHWAY, feedforward=target, freeze_integrator=freeze)),
                            target, error, HIGHWAY)
  run_pid.last = out
  return out


def test_integrator_does_not_store_mrccs_braking():
  policy = policy_for(make_cp())
  pid = PIDController(KP, KI, pos_limit=2.0, neg_limit=-3.5, rate=1 / DT_CTRL)
  run_pid.last = 0.0
  # 4 s of MRCC braking at -1.5 while openpilot's plan says -0.5: the car is sent MRCC's -1.5
  for _ in range(400):
    run_pid(policy, pid, -0.5, -1.5, -1.5)
  assert abs(pid.i) < 0.05
  # at the handover openpilot's output is its plan plus the filtered P term, not a stored 'speed up'
  out = run_pid(policy, pid, -0.5, -1.5, run_pid.last)
  assert out < 0.0


def test_integrator_still_works_when_openpilot_drives():
  policy = policy_for(make_cp())
  pid = PIDController(KP, KI, pos_limit=2.0, neg_limit=-3.5, rate=1 / DT_CTRL)
  run_pid.last = 0.0
  for _ in range(300):
    run_pid(policy, pid, -0.5, -0.8, run_pid.last)  # sent == openpilot's own output
  # the car is braking more than planned: the integrator eases the request, as before this change
  assert pid.i > 0.5


def test_without_carOutput_nothing_changes():
  policy = policy_for(make_cp())
  pid = PIDController(KP, KI, pos_limit=2.0, neg_limit=-3.5, rate=1 / DT_CTRL)
  assert policy.prepare_pid(pid, -0.5, 1.0, HIGHWAY, 0.0, (-3.5, 2.0)) is False
