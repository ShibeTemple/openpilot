from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from opendbc.car.mazda.interface import CarInterface as MazdaCarInterface
from opendbc.car.mazda.values import CAR as MAZDA_CAR
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, MAX_ACCEL_OFFSET
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.starpilot.longitudinal.tests.test_cruise_ceiling import messages


def test_e2e_longitudinal_runs_without_experimental_mode():
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  planner = LongitudinalPlanner(cp, init_v=20.0)
  for _ in range(10):
    sm, _ = messages(lead=False, e2e=False, force=False)
    sm['selfdriveState'].experimentalMode = False
    sm['modelV2'].action.desiredAcceleration = -1.1
    sm['carControl'].longActive = True
    planner.update(sm)
  assert planner.mpc.source == LongitudinalPlanSource.e2e
  assert planner.output_a_target < -0.5


def test_curve_speed_applies_offset_without_mutating_model_msg():
  cs = CurveSpeed(0.05)
  sm, _ = messages(lead=False, e2e=False, force=False)
  sm['modelV2'].position.t = [0.0, 2.0, 4.0]
  sm['modelV2'].velocity.x = [20.0, 20.0, 20.0]
  sm['modelV2'].orientationRate.z = [0.2, 0.2, 0.2]  # 4.0 m/s^2 > 2.8
  for _ in range(30):
    offset = cs.update(sm['modelV2'], 0.0)
  assert abs(offset - (-MAX_ACCEL_OFFSET)) < 1e-6


def test_cx30_planner_respects_safety_clamps():
  cp = MazdaCarInterface.get_non_essential_params(MAZDA_CAR.MAZDA_CX_30)
  planner = LongitudinalPlanner(cp, init_v=15.0)
  sm, _ = messages(lead=False, e2e=False, force=False)
  sm['selfdriveState'].experimentalMode = False
  sm['modelV2'].action.desiredAcceleration = -10.0
  planner.update(sm)
  assert planner.output_a_target >= -3.5
