"""GEN2/GEN3 steering: straight ahead means no torque, and Bradley's tunes change the CX-30 only."""
from types import SimpleNamespace

import pytest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.mazda import bradley, interface
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR
from opendbc.car.vehicle_model import VehicleModel
from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque

CURVED = (CAR.MAZDA_3_2019, CAR.MAZDA_CX_30, CAR.MAZDA_CX_30_2023, CAR.MAZDA_CX_50)


@pytest.fixture
def tune(monkeypatch):
  caches = (bradley._openpilot10_selected, bradley._selected_tune, bradley._frogpilot_pipeline_selected)

  def select(profile, op10=False):
    monkeypatch.setattr(bradley, "load", lambda: {**bradley.DEFAULTS, bradley.LATERAL_PROFILE: profile, bradley.OPENPILOT_10: op10})
    curves = dict(interface.NON_LINEAR_TORQUE_PARAMS)
    bradley.apply_torque_curve(curves)
    monkeypatch.setattr(interface, "NON_LINEAR_TORQUE_PARAMS", curves)
    for cached in caches:
      cached.cache_clear()
  yield select
  monkeypatch.undo()
  for cached in caches:
    cached.cache_clear()


def steer(cp, controller, *, active, curvature):
  cs = structs.CarState(vEgo=25.).as_reader()
  params = log.VehicleParameters.new_message()
  return [controller.update(active, cs, VehicleModel(cp), params, False, curvature, False, 0.36)[0] for _ in range(50)][-1]


@pytest.mark.parametrize("op10", [False, True])
@pytest.mark.parametrize("profile", bradley.LATERAL_PROFILES)
def test_every_tune_steers_and_goes_straight(tune, profile, op10):
  tune(profile, op10)
  cp = CarInterface.get_params(CAR.MAZDA_CX_30, gen_empty_fingerprint(), [], False, False, False).as_reader()
  from openpilot.starpilot.bradley.openpilot10 import latcontrol_torque as op10_controller
  controller = (op10_controller.LatControlTorque if op10 else LatControlTorque)(cp, CarInterface(cp), DT_CTRL)
  assert steer(cp, controller, active=False, curvature=0.) == 0.
  offset = bradley.LATERAL_PROFILE_VALUES[profile]["torque_curve"][3]
  assert offset == (0.02331 if profile == bradley.JWONG else 0.)
  assert abs(steer(cp, controller, active=True, curvature=0.)) == pytest.approx(offset, abs=0.005)
  assert abs(steer(cp, controller, active=True, curvature=0.002)) > 0.1


@pytest.mark.parametrize("profile", bradley.LATERAL_PROFILES)
@pytest.mark.parametrize("car", [c for c in CURVED if c != CAR.MAZDA_CX_30])
def test_other_cars_keep_upstreams_curve_without_its_unused_offset(tune, car, profile):
  before = interface.NON_LINEAR_TORQUE_PARAMS[car][:3]
  tune(profile)
  assert interface.NON_LINEAR_TORQUE_PARAMS[car] == (*before, 0.)
  ci = SimpleNamespace(CP=SimpleNamespace(carFingerprint=car))
  torques, accels = CarInterface.get_lataccel_torque_siglin(ci)
  assert torques[int(abs(accels).argmin())] == pytest.approx(0., abs=1e-6)


def test_27jwong_values_are_his_own(tune):
  tune(bradley.JWONG)
  cp = CarInterface.get_params(CAR.MAZDA_CX_30, gen_empty_fingerprint(), [], False, False, False)
  torque = cp.lateralTuning.torque
  assert (cp.steerActuatorDelay, torque.latAccelFactor, torque.friction) == pytest.approx((0.25, 1.45, 0.33))
  assert interface.NON_LINEAR_TORQUE_PARAMS[CAR.MAZDA_CX_30] == (6.69417, 0.71168, 0.21504, 0.02331)
