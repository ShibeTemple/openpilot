"""Bradley's menu, Advanced FrogPilot: the port must keep producing mazda-frogpilot's numbers.

GOLDEN was produced by running mazda-frogpilot f0526a2's own latcontrol_torque.py / pid.py / filter_simple.py on the
scenario below (lat_delay + 0.1, as its controlsd passed it), sampled every 250 frames.
"""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.starpilot.lateral import bradley_frogpilot as bf

GOLDEN = [(0, -0.0, 0.0, False), (250, -0.364504260447, 0.11169051379, False), (500, 1.0, 0.096293546259, True),
          (750, -1.0, 0.070005573332, True), (1000, 1.0, 0.11127614975, False), (1250, -1.0, 0.075279831886, True),
          (1500, -0.0, 0.0, False), (1750, -1.0, 0.116545155644, True), (2000, 0.39610922905, 0.095298849046, False),
          (2250, 0.20400638374, -0.02073770389, False), (2500, -0.235911487737, 0.039852473885, False),
          (2750, 0.563372882774, 0.070384532213, False)]


def scenario():
  for i in range(3000):
    v = 3 + 27 * abs(math.sin(i / 700))
    CS = SimpleNamespace(vEgo=v, steeringAngleDeg=10 * math.sin(i / 90) + 0.3 * math.sin(i * 1.7), steeringPressed=(i % 997) < 20)
    params = SimpleNamespace(angleOffsetDeg=0.3, roll=0.02 * math.sin(i / 300))
    yield (i % 1500) > 50, CS, params, (i % 400) < 5, 0.003 * math.sin(i / 80), 0.3 + 0.1 * math.sin(i / 1000)


class VM:
  sR = 15.5

  def calc_curvature(self, sa, u, roll):
    return sa / self.sR / (2.7 * (1 + 0.002 * u * u)) - 9.81 * roll / (u * u + 1e-3) * 0.01


class Owner:
  """The parts of StarPilot's LatControlTorque the port borrows."""
  steer_max = 1.0

  def __init__(self):
    self.sat_time, self.sat_limit, self.sat_check_min_speed, self.dt = 0., 0.8, 10., 0.01

  @staticmethod
  def torque_from_lateral_accel(la, p):
    return float(np.clip(la / p.latAccelFactor, -1.5, 1.5))

  @staticmethod
  def lateral_accel_from_torque(t, p):
    return t * p.latAccelFactor

  def _check_saturation(self, saturated, CS, steer_limited_by_safety, curvature_limited):
    if (saturated or curvature_limited) and CS.vEgo > self.sat_check_min_speed and not steer_limited_by_safety and not CS.steeringPressed:
      self.sat_time += self.dt
    else:
      self.sat_time -= self.dt
    self.sat_time = np.clip(self.sat_time, 0.0, self.sat_limit)
    return self.sat_time > (self.sat_limit - 1e-3)


def torque_cp(**overrides):
  values = {"latAccelOffset": 0.2, "latAccelFactor": 1.45, "friction": 0.33, "steeringAngleDeadzoneDeg": 0.0} | overrides
  return SimpleNamespace(lateralTuning=SimpleNamespace(torque=SimpleNamespace(as_builder=lambda: SimpleNamespace(**values))))


def test_controller_matches_mazda_frogpilot():
  controller = bf.TorqueController(Owner(), torque_cp(), 0.01)
  got = []
  for k, (active, CS, params, limited, curvature, delay) in enumerate(scenario()):
    out, lateral, pid_log = controller.update(active, CS, VM(), params, limited, curvature, False, delay)
    assert lateral == 0.0
    if k % 250 == 0:
      got.append((k, out, pid_log.i, pid_log.saturated))
  for (k, out, i, sat), (gk, gout, gi, gsat) in zip(got, GOLDEN, strict=True):
    assert k == gk
    assert out == pytest.approx(gout, abs=1e-9)
    assert i == pytest.approx(gi, abs=1e-9)
    assert sat == gsat


def test_controller_ignores_lat_accel_offset_and_logs_version():
  # mazda-frogpilot's configure_torque_tune sets latAccelOffset 0; the CX-30 never took live params there
  controller = bf.TorqueController(Owner(), torque_cp(latAccelOffset=0.5), 0.01)
  assert controller.torque_params.latAccelOffset == 0.0
  _, _, pid_log = controller.update(False, None, VM(), None, False, 0.0, False, 0.3)
  assert pid_log.version == bf.VERSION and not pid_log.active


def test_controller_output_stays_inside_steer_max():
  controller = bf.TorqueController(Owner(), torque_cp(), 0.01)
  CS = SimpleNamespace(vEgo=25.0, steeringAngleDeg=-40.0, steeringPressed=False)
  params = SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
  for _ in range(500):
    out, _, _ = controller.update(True, CS, VM(), params, False, 0.02, False, 0.4)
    assert abs(out) <= 1.0


def test_pid_anti_windup_matches_frogpilot():
  pid = bf.PIDController(1.0, 0.3, pos_limit=1.0, neg_limit=-1.0, rate=100)
  pid.update(5.0)  # saturated high with positive error: integrator must not grow
  assert pid.i == 0.0
  pid.update(-0.5, feedforward=2.0)  # saturated high, error pulling back: integrate
  assert pid.i == pytest.approx(-0.5 * 0.3 / 100)
  pid.update(0.1, freeze_integrator=True)
  assert pid.i == pytest.approx(-0.5 * 0.3 / 100)


def test_model_action_smooths_like_frogpilot():
  previous = log.ModelDataV2.Action(desiredCurvature=0.01)
  action = log.ModelDataV2.Action(desiredCurvature=0.02)
  bf.model_action(action, previous, 20.0, 0.05)
  alpha = 1 - math.exp(-0.05 / 0.1)
  assert action.desiredCurvature == pytest.approx(alpha * 0.02 + (1 - alpha) * 0.01)
  action = log.ModelDataV2.Action(desiredCurvature=0.02)
  bf.model_action(action, previous, 0.2, 0.05)
  assert action.desiredCurvature == pytest.approx(0.01)


def cx30(fingerprint="MAZDA_CX_30"):
  return SimpleNamespace(carFingerprint=fingerprint)


@pytest.fixture
def profile(monkeypatch):
  from opendbc.car.mazda import bradley
  monkeypatch.setattr(bradley, "at_start", lambda: dict(bradley.DEFAULTS))  # no fixed delay, whatever tune another test selected

  def select(active):
    monkeypatch.setattr(bf, "active", lambda CP: active and CP.carFingerprint == "MAZDA_CX_30")
  return select


class Learner:
  initial_lag = 0.535

  def __init__(self, mean, status):
    self.block_avg = SimpleNamespace(get=lambda: (mean, 0.01, mean, 0.01))
    self._status = status

  def get_status(self, block_avg):
    return self._status


def test_lagd_publishes_frogpilot_delay(profile):
  profile(True)
  assert bf.lagd_kwargs(cx30()) == {"min_vego": bf.LAGD_MIN_VEGO}
  msg = log.Event.new_message(lateralDelay={"lateralDelay": 0.21})
  bf.lagd_publish(cx30(), Learner(0.42, log.LateralDelay.Status.estimated), msg)
  assert msg.lateralDelay.lateralDelay == pytest.approx(0.42)
  bf.lagd_publish(cx30(), Learner(0.42, log.LateralDelay.Status.unestimated), msg)
  assert msg.lateralDelay.lateralDelay == pytest.approx(0.535)


def test_other_profiles_are_untouched(profile):
  profile(False)
  assert bf.lagd_kwargs(cx30()) == {}
  msg = log.Event.new_message(lateralDelay={"lateralDelay": 0.21})
  bf.lagd_publish(cx30(), Learner(0.42, log.LateralDelay.Status.estimated), msg)
  assert msg.lateralDelay.lateralDelay == pytest.approx(0.21)
  assert bf.create(Owner(), cx30(), 0.01) is None
  controls = SimpleNamespace(CP=cx30(), desired_curvature=0.004)
  assert bf.controlsd_curvature(controls, None, None, None, None, 0.0, True) == (0.004, True)


def test_controlsd_uses_model_curvature_with_clip_only(profile):
  profile(True)
  controls = SimpleNamespace(CP=cx30(), desired_curvature=0.0, curvature=0.003, lane_centering_applied=0.01)
  CS = SimpleNamespace(vEgo=25.0)
  model_v2 = SimpleNamespace(action=SimpleNamespace(desiredCurvature=0.00205))
  lp = SimpleNamespace(roll=0.0)
  curvature, limited = bf.controlsd_curvature(controls, CS, SimpleNamespace(latActive=True), model_v2, lp, 0.002, False)
  assert curvature == pytest.approx(0.00205) and not limited
  assert controls.lane_centering_applied == 0.0
  # disengaged: follow the measured curvature, rate-limited from the previous value
  curvature, _ = bf.controlsd_curvature(controls, CS, SimpleNamespace(latActive=False), model_v2, lp, 0.00297, False)
  assert curvature == pytest.approx(0.003)
