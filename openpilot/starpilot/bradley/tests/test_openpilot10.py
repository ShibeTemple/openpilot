"""Bradley's menu, "openpilot 1.0 Profile": the switch, and that everything it promises to swap is swapped."""
from types import SimpleNamespace

import pytest

from opendbc.car.mazda import bradley
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.structs import car
from opendbc.car.vehicle_model import VehicleModel
from openpilot.cereal import log, messaging
from openpilot.common.realtime import DT_CTRL
from openpilot.starpilot.bradley.openpilot10 import longcontrol, planner
from openpilot.starpilot.bradley.openpilot10.latcontrol_torque import LatControlTorque as OpenpilotTorque
from openpilot.starpilot.lateral import bradley_frogpilot
from openpilot.starpilot.longitudinal import planner_selection

State = car.CarControl.Actuators.LongControlState


@pytest.fixture(autouse=True)
def settings_file(tmp_path, monkeypatch):
  monkeypatch.setattr(bradley, "settings_path", lambda: str(tmp_path / "bradley_menu.json"))
  caches = (bradley._openpilot10_selected, bradley._frogpilot_pipeline_selected)
  for cached in caches:
    cached.cache_clear()
  yield
  for cached in caches:
    cached.cache_clear()


def select():
  bradley.save(bradley.OPENPILOT_10, True)
  bradley._openpilot10_selected.cache_clear()


def cx30():
  return CarInterface.get_non_essential_params(bradley.CAR.MAZDA_CX_30)


def test_switch_overrides_and_restores_the_other_choices():
  bradley.save(bradley.LATERAL_PROFILE, bradley.CLAUDE)
  bradley.save(bradley.CLOSE_FOLLOW, True)
  bradley.save(bradley.OPENPILOT_10, True)
  on = bradley.load()
  assert on[bradley.LATERAL_PROFILE] == bradley.OP10
  assert not (on[bradley.MRCC_ONLY] or on[bradley.MRCC_SNG] or on[bradley.CLOSE_FOLLOW] or on[bradley.GEN2_LONG_TUNE])
  bradley.save(bradley.DRIVER_MONITORING, bradley.DM_FROGPILOT)  # saving something else keeps the stored choices
  bradley.save(bradley.OPENPILOT_10, False)
  off = bradley.load()
  assert off[bradley.LATERAL_PROFILE] == bradley.CLAUDE and off[bradley.CLOSE_FOLLOW] and off[bradley.GEN2_LONG_TUNE]


@pytest.mark.parametrize("key, value", [(bradley.LATERAL_PROFILE, bradley.JWONG), (bradley.MRCC_ONLY, True),
                                        (bradley.MRCC_SNG, True)])
def test_picking_a_tune_or_mrcc_mode_switches_it_off(key, value):
  bradley.save(bradley.OPENPILOT_10, True)
  bradley.save(key, value)
  assert not bradley.load()[bradley.OPENPILOT_10]


def test_cx30_tune():
  select()
  CP = cx30()
  torque = CP.lateralTuning.torque
  assert (CP.steerActuatorDelay, torque.latAccelFactor, torque.friction) == pytest.approx((0.335, 1.45, 0.33))
  assert CP.centerToFront / CP.wheelbase == pytest.approx(0.41)
  assert bradley.openpilot10_active(CP)
  assert not bradley.openpilot10_active(SimpleNamespace(carFingerprint="MAZDA_3_2019"))
  assert not bradley._blended_acc()  # MRCC never gets the pedals


def test_steering_is_upstreams_controller_on_upstreams_curvature():
  select()
  CP = cx30().as_reader()  # as controlsd reads it
  from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
  CI = CarInterface(CP)
  LaC = LatControlTorque(CP, CI, DT_CTRL)
  assert isinstance(LaC.bradley_frogpilot, OpenpilotTorque)
  CS = car.CarState.new_message(vEgo=20.0)
  VM = VehicleModel(CP)
  params = SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
  for _ in range(50):
    torque, _, pid_log = LaC.update(True, CS, VM, params, False, 0.002, False, 0.4)
  assert pid_log.active and torque < 0  # a left curve request, negative = left torque in this convention
  controls = SimpleNamespace(CP=CP, curvature=0.0, desired_curvature=0.009, lane_centering_applied=1.0)
  model = SimpleNamespace(action=SimpleNamespace(desiredCurvature=0.001))
  curvature, _ = bradley_frogpilot.controlsd_curvature(controls, CS, SimpleNamespace(latActive=True), model,
                                                       params, 0.001, False)
  assert curvature == pytest.approx(0.001)  # StarPilot's own 0.009 is replaced


@pytest.mark.parametrize("mean, estimated, published", [(0.9, True, 0.65), (0.05, True, 0.15), (0.4, True, 0.4),
                                                        (0.4, False, 0.535)])
def test_steer_delay_published_as_upstream(mean, estimated, published):
  select()
  status = log.LateralDelay.Status.estimated if estimated else log.LateralDelay.Status.unestimated
  learner = SimpleNamespace(block_avg=SimpleNamespace(get=lambda: (mean, 0, 0, 0)), get_status=lambda _: status,
                            initial_lag=0.535)
  msg = messaging.new_message('lateralDelay')
  bradley_frogpilot.lagd_publish(cx30(), learner, msg)
  assert msg.lateralDelay.lateralDelay == pytest.approx(published)


def plan(model_accel, *, v_ego=20.0, v_cruise_kph=108.0, experimental=False):
  sm = {
    'carState': car.CarState.new_message(vEgo=v_ego, vCruise=v_cruise_kph, vCruiseCluster=v_cruise_kph),
    'controlsState': messaging.new_message('controlsState').controlsState,
    'selfdriveState': log.SelfdriveState.new_message(enabled=True, experimentalMode=experimental,
                                                     personality=log.LongitudinalPersonality.relaxed),
    'carControl': car.CarControl.new_message(),
    'radarState': log.RadarState.new_message(),
    'vehicleParameters': messaging.new_message('vehicleParameters').vehicleParameters,
    'modelV2': log.ModelDataV2.new_message(),
  }
  sm['carControl'].longActive = True
  sm['modelV2'].init('leadsV3', 2)  # the model always sends its lead guesses; probability 0 = none
  sm['modelV2'].action.desiredAcceleration = model_accel
  longitudinal = planner.LongitudinalPlanner(cx30(), init_v=v_ego)
  for _ in range(40):
    longitudinal.update(sm)
  return longitudinal


@pytest.mark.parametrize("experimental", [False, True])
def test_the_model_drives_gas_and_brake_in_either_mode(experimental):
  braking = plan(-1.5, experimental=experimental)
  assert braking.output_a_target == pytest.approx(-1.5, abs=0.05)
  assert braking.mpc.source == log.LongitudinalPlan.LongitudinalPlanSource.e2e


def test_set_speed_still_caps_the_model():
  assert plan(1.5, v_ego=30.0, v_cruise_kph=108.0).output_a_target < 0.1


def test_gas_brake_controller_is_upstreams():
  CP = cx30()
  controller = longcontrol.LongControl(CP)
  CS = car.CarState.new_message(vEgo=10.0, aEgo=0.0)
  assert controller.update(True, CS, 0.5, False, (-3.5, 2.0), context=object()) > 0.5
  assert controller.long_control_state == State.pid
  controller.update(True, CS, 0.0, True, (-3.5, 2.0))
  assert controller.long_control_state == State.stopping
  assert controller.extension is None and not controller.takeoff_starting


def test_planner_process_is_picked_over_the_saved_choice():
  select()

  class Saved:
    def get(self, key, block=False):
      assert key == "CarParams"
      return cx30().to_bytes()

  imported = []
  planner_selection.run_selected(Saved(), lambda: pytest.fail("StarPilot's planner started"),
                                 importer=lambda name: imported.append(name) or SimpleNamespace(main=lambda: None))
  assert imported == ["openpilot.starpilot.bradley.openpilot10.plannerd"]


def test_plan_is_published():
  longitudinal = plan(-0.5)

  class Sm(dict):
    logMonoTime = {'modelV2': 0}
    def all_checks(self):
      return True

  sent = {}
  longitudinal.publish(Sm(radarState=log.RadarState.new_message()), SimpleNamespace(send=sent.__setitem__))
  published = sent['longitudinalPlan'].longitudinalPlan
  assert published.aTarget == pytest.approx(-0.5, abs=0.05) and published.allowThrottle and published.allowBrake


class Row:
  """A menu row without the drawing: title, selection and callback."""
  def __init__(self, title, description=None, *args, callback=None, selected_index=0, initial_state=False, **kwargs):
    self.title, self.callback = title() if callable(title) else title, callback
    self.action_item = SimpleNamespace(selected_button=selected_index, state=initial_state,
                                       set_value=lambda *_: None, get_state=lambda: self.action_item.state,
                                       set_state=lambda state: setattr(self.action_item, "state", state),
                                       set_selected_button=lambda i: setattr(self.action_item, "selected_button", i))


def test_menu_switch_and_selectors_agree(monkeypatch):
  from openpilot.selfdrive.ui.layouts.settings import bradley as menu

  monkeypatch.setattr(menu, "toggle_item", lambda t, d, state, **kw: Row(t, initial_state=state, **kw))
  monkeypatch.setattr(menu, "multiple_button_item", Row)
  monkeypatch.setattr(menu, "button_item", Row)
  for name in ("status_item", "_GuideHeader", "LearnedTuneView"):
    monkeypatch.setattr(menu, name, lambda: Row(""))
  monkeypatch.setattr(menu, "_request_restart", lambda: None)
  monkeypatch.setattr(menu, "_openpilot10_switch", None)

  by_title = {row.title: row for row in menu.bradley_menu_items()}
  switch, mode, lateral = (by_title[t] for t in ("openpilot 1.0 Profile", "Longitudinal Control", "Lateral Tune"))
  switch.callback(True)
  assert bradley.load()[bradley.OPENPILOT_10]
  assert (mode.action_item.selected_button, lateral.action_item.selected_button) == (1, -1)  # openpilot, no tune button
  lateral.callback(0)
  assert not bradley.load()[bradley.OPENPILOT_10] and not switch.action_item.get_state()
