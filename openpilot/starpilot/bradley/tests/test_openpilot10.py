"""Bradley's menu, "openpilot 1.0 Profile": the switch, and that everything it promises to swap is swapped."""
from types import SimpleNamespace

import pytest

from opendbc.car.mazda import bradley
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.structs import car
from openpilot.cereal import log, messaging
from openpilot.common.realtime import DT_CTRL
from openpilot.starpilot.bradley.openpilot10 import longcontrol, planner
from openpilot.starpilot.lateral import bradley_frogpilot
from openpilot.starpilot.longitudinal import planner_selection

State = car.CarControl.Actuators.LongControlState


@pytest.fixture(autouse=True)
def settings_file(tmp_path, monkeypatch):
  monkeypatch.setattr(bradley, "settings_path", lambda: str(tmp_path / "bradley_menu.json"))
  caches = (bradley._openpilot10_selected, bradley._frogpilot_pipeline_selected, bradley._op10_learning_selected,
            bradley._selected_tune, bradley._op10_calm_tune_selected)
  for cached in caches:
    cached.cache_clear()
  yield
  for cached in caches:
    cached.cache_clear()


def select():
  bradley.save(bradley.OPENPILOT_10, True)
  bradley._openpilot10_selected.cache_clear()
  bradley._selected_tune.cache_clear()


def cx30():
  return CarInterface.get_non_essential_params(bradley.CAR.MAZDA_CX_30)


def test_switch_moves_tune_and_monitoring_and_puts_them_back():
  bradley.save(bradley.LATERAL_PROFILE, bradley.CLAUDE)
  bradley.save(bradley.DRIVER_MONITORING, bradley.DM_RELAXED)
  bradley.save(bradley.CLOSE_FOLLOW, True)
  bradley.save(bradley.OPENPILOT_10, True)
  on = bradley.load()
  assert (on[bradley.LATERAL_PROFILE], on[bradley.DRIVER_MONITORING]) == (bradley.SCARAB, bradley.DM_OP10)
  assert not (on[bradley.MRCC_ONLY] or on[bradley.MRCC_SNG] or on[bradley.CLOSE_FOLLOW] or on[bradley.GEN2_LONG_TUNE])
  bradley.save(bradley.OPENPILOT_10, False)
  off = bradley.load()
  assert (off[bradley.LATERAL_PROFILE], off[bradley.DRIVER_MONITORING]) == (bradley.CLAUDE, bradley.DM_RELAXED)
  assert off[bradley.CLOSE_FOLLOW] and off[bradley.GEN2_LONG_TUNE]


def test_tune_and_monitoring_can_change_while_on_and_are_kept_when_switched_off():
  bradley.save(bradley.LATERAL_PROFILE, bradley.CLAUDE)
  bradley.save(bradley.OPENPILOT_10, True)
  bradley.save(bradley.LATERAL_PROFILE, bradley.MORETORE)
  bradley.save(bradley.DRIVER_MONITORING, bradley.DM_FROGPILOT)
  on = bradley.load()
  assert on[bradley.OPENPILOT_10]  # a tune or monitoring change never switches it off
  assert (on[bradley.LATERAL_PROFILE], on[bradley.DRIVER_MONITORING]) == (bradley.MORETORE, bradley.DM_FROGPILOT)
  bradley.save(bradley.OPENPILOT_10, False)
  off = bradley.load()
  assert (off[bradley.LATERAL_PROFILE], off[bradley.DRIVER_MONITORING]) == (bradley.MORETORE, bradley.DM_FROGPILOT)


def test_picking_the_op10_tune_never_switches_the_profile():
  bradley.save(bradley.LATERAL_PROFILE, bradley.OP10)
  assert not bradley.load()[bradley.OPENPILOT_10]


@pytest.mark.parametrize("key", [bradley.MRCC_ONLY, bradley.MRCC_SNG])
def test_an_mrcc_mode_switches_it_off(key):
  bradley.save(bradley.LATERAL_PROFILE, bradley.FROGPILOT)
  bradley.save(bradley.OPENPILOT_10, True)
  bradley.save(key, True)
  off = bradley.load()
  assert not off[bradley.OPENPILOT_10] and off[bradley.LATERAL_PROFILE] == bradley.FROGPILOT


def test_an_update_moves_the_op10_tune_to_scarab(tmp_path):
  import json
  from openpilot.starpilot.lateral import bradley_learned
  # saved by the previous version: switch on, the tune stored underneath, no rules version
  with open(bradley.settings_path(), "w") as f:
    json.dump({bradley.OPENPILOT_10: True, bradley.LATERAL_PROFILE: bradley.ADVANCED_FROGPILOT,
               bradley.DRIVER_MONITORING: bradley.DM_FROGPILOT}, f)
  now = bradley.load()
  assert (now[bradley.LATERAL_PROFILE], now[bradley.DRIVER_MONITORING]) == (bradley.SCARAB, bradley.DM_OP10)
  # what the OP 1.0 tune learned stays filed under it, for when it is picked again
  assert bradley_learned.owner({"owner": bradley.OP10}) == bradley.OP10
  assert bradley.OP10 not in bradley.PROFILE_REVISIONS
  # torqued keeps its learned friction and lat-accel factor only while the tune's two values are unchanged
  op10, frogpilot = bradley.LATERAL_PROFILE_VALUES[bradley.OP10], bradley.LATERAL_PROFILE_VALUES[bradley.FROGPILOT]
  assert (op10["friction"], op10["lat_accel_factor"]) == (frogpilot["friction"], frogpilot["lat_accel_factor"]) == (0.33, 1.45)
  assert {k: v for k, v in op10.items() if k != "steer_actuator_delay"} == \
         {k: v for k, v in frogpilot.items() if k != "steer_actuator_delay"}
  assert op10["steer_actuator_delay"] == 0.37
  bradley.save(bradley.CAR_BARS, False)  # any save writes the new rules and keeps the migrated choices
  assert bradley.load()[bradley.LATERAL_PROFILE] == bradley.SCARAB
  bradley.save(bradley.LATERAL_PROFILE, bradley.OP10)  # picking OP 1.0 afterwards sticks
  assert bradley.load()[bradley.LATERAL_PROFILE] == bradley.OP10
  bradley.save(bradley.OPENPILOT_10, False)  # and switching off finds what was underneath
  off = bradley.load()
  assert (off[bradley.LATERAL_PROFILE], off[bradley.DRIVER_MONITORING]) == (bradley.ADVANCED_FROGPILOT, bradley.DM_FROGPILOT)


def test_a_tune_in_the_profile_brings_its_values_but_not_frogpilots_code():
  bradley.save(bradley.OPENPILOT_10, True)
  bradley.save(bradley.LATERAL_PROFILE, bradley.MORETORE)
  select()
  CP = cx30()
  assert bradley.openpilot10_active(CP) and CP.steerActuatorDelay == pytest.approx(0.5)
  bradley.save(bradley.LATERAL_PROFILE, bradley.ADVANCED_FROGPILOT)
  bradley._frogpilot_pipeline_selected.cache_clear()
  assert not bradley.advanced_frogpilot_active(cx30())  # upstream's steering code
  bradley.save(bradley.OPENPILOT_10, False)
  bradley._frogpilot_pipeline_selected.cache_clear()
  assert bradley.advanced_frogpilot_active(cx30())


def test_an_early_build_that_stored_the_op10_tune_switches_off_to_the_default():
  import json
  with open(bradley.settings_path(), "w") as f:
    json.dump({bradley.OPENPILOT_10: True, bradley.LATERAL_PROFILE: bradley.OP10}, f)
  assert bradley.load()[bradley.LATERAL_PROFILE] == bradley.SCARAB
  bradley.save(bradley.OPENPILOT_10, False)
  assert bradley.load()[bradley.LATERAL_PROFILE] == bradley.DEFAULTS[bradley.LATERAL_PROFILE]


@pytest.mark.parametrize("tune, expected", [(bradley.OP10, bradley.SCARAB), (bradley.MORETORE, bradley.MORETORE)])
def test_the_last_version_moves_only_the_switchs_own_tune(tune, expected):
  import json
  with open(bradley.settings_path(), "w") as f:
    json.dump({bradley.OPENPILOT_10: True, bradley.LATERAL_PROFILE: tune, bradley.OP10_RULES: 2,
               bradley.TUNE_BEFORE_OP10: bradley.CLAUDE, bradley.DRIVER_MONITORING: bradley.DM_RELAXED}, f)
  now = bradley.load()
  assert (now[bradley.LATERAL_PROFILE], now[bradley.DRIVER_MONITORING]) == (expected, bradley.DM_RELAXED)
  bradley.save(bradley.OPENPILOT_10, False)
  assert bradley.load()[bradley.LATERAL_PROFILE] == (bradley.CLAUDE if expected == bradley.SCARAB else tune)


def test_op10_tune_is_left_alone_while_the_profile_is_off():
  import json
  with open(bradley.settings_path(), "w") as f:
    json.dump({bradley.LATERAL_PROFILE: bradley.OP10, bradley.OP10_RULES: 2}, f)
  assert bradley.load()[bradley.LATERAL_PROFILE] == bradley.OP10


def test_scarab_brings_the_whole_measured_tune():
  """cx30-steering-handoff.md: friction, factor, curve and steerActuatorDelay as OP 1.0; delay 0.36; three constants."""
  from openpilot.starpilot.bradley.openpilot10 import latcontrol_torque as op10
  scarab, base = bradley.LATERAL_PROFILE_VALUES[bradley.SCARAB], bradley.LATERAL_PROFILE_VALUES[bradley.OP10]
  assert {k: v for k, v in scarab.items() if k not in ("fixed_delay", "calm")} == base
  assert scarab["fixed_delay"] == 0.36
  select()
  CP = cx30().as_reader()
  assert bradley.fixed_lateral_delay(CP) == 0.36 and bradley.openpilot10_calm_tune(CP)
  LaC = op10.LatControlTorque(CP, CarInterface(CP), DT_CTRL)
  assert (LaC.friction_threshold, LaC.jerk_gain) == (0.25, 0.2)
  assert LaC.jerk_filter.alpha == pytest.approx(DT_CTRL / (1 / (2 * 3.141592653589793 * 0.6) + DT_CTRL))
  other = SimpleNamespace(carFingerprint="MAZDA_3_2019")
  assert bradley.fixed_lateral_delay(other) is None and not bradley.profile_calm_tune(other)
  bradley.save(bradley.LATERAL_PROFILE, bradley.OP10)
  bradley._selected_tune.cache_clear()
  assert bradley.fixed_lateral_delay(CP) is None and not bradley.openpilot10_calm_tune(CP)


@pytest.mark.parametrize("tune, constants", [(bradley.SCARAB, (0.25, 0.2)), (bradley.FROGPILOT, (0.2, 0.3)),
                                             (bradley.MORETORE, (0.2, 0.3))])
def test_starpilots_controller_takes_the_constants_from_scarab_only(tune, constants):
  from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
  bradley.save(bradley.LATERAL_PROFILE, tune)
  CP = cx30().as_reader()
  LaC = LatControlTorque(CP, CarInterface(CP), DT_CTRL)
  assert (LaC.friction_threshold, LaC.jerk_gain) == constants


@pytest.mark.parametrize("op10_mode", [True, False])
@pytest.mark.parametrize("estimated", [True, False])
def test_scarab_publishes_its_fixed_delay_and_leaves_the_learner_alone(op10_mode, estimated):
  bradley.save(bradley.LATERAL_PROFILE, bradley.SCARAB)
  if op10_mode:
    select()
  status = log.LateralDelay.Status.estimated if estimated else log.LateralDelay.Status.unestimated
  learner = SimpleNamespace(block_avg=SimpleNamespace(get=lambda: (0.5, 0, 0, 0)), get_status=lambda _: status, initial_lag=0.57)
  msg = messaging.new_message('lateralDelay')
  msg.lateralDelay.lateralDelayEstimate = 0.5
  bradley_frogpilot.lagd_publish(cx30(), learner, msg)
  assert msg.lateralDelay.lateralDelay == pytest.approx(0.36)
  assert msg.lateralDelay.lateralDelayEstimate == pytest.approx(0.5)  # what lagd saves and restores


def test_cx30_tune():
  select()
  CP = cx30()
  torque = CP.lateralTuning.torque
  assert (CP.steerActuatorDelay, torque.latAccelFactor, torque.friction) == pytest.approx((0.37, 1.45, 0.33))
  assert CP.centerToFront / CP.wheelbase == pytest.approx(0.41)
  assert bradley.openpilot10_active(CP)
  assert not bradley.openpilot10_active(SimpleNamespace(carFingerprint="MAZDA_3_2019"))
  assert not bradley._blended_acc()  # MRCC never gets the pedals


def test_starpilots_controls_carry_no_profile_hooks():
  # the profile runs upstream's own controlsd (test_openpilot10_upstream), so StarPilot's is left as it was
  select()
  CP = cx30().as_reader()
  from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
  LaC = LatControlTorque(CP, CarInterface(CP), DT_CTRL)
  assert LaC.bradley_frogpilot is None
  controls = SimpleNamespace(CP=CP, curvature=0.0, desired_curvature=0.009, lane_centering_applied=1.0)
  model = SimpleNamespace(action=SimpleNamespace(desiredCurvature=0.001))
  CS = car.CarState.new_message(vEgo=20.0)
  curvature, _ = bradley_frogpilot.controlsd_curvature(controls, CS, SimpleNamespace(latActive=True), model,
                                                       SimpleNamespace(roll=0.0), 0.001, False)
  assert curvature == pytest.approx(0.009)


@pytest.mark.parametrize("mean, estimated, published", [(0.9, True, 0.65), (0.05, True, 0.15), (0.4, True, 0.4),
                                                        (0.4, False, 0.535)])
def test_steer_delay_published_as_upstream(mean, estimated, published):
  select()
  bradley.save(bradley.LATERAL_PROFILE, bradley.OP10)
  bradley._selected_tune.cache_clear()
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
    self.title_now = title if callable(title) else lambda: title  # titles and descriptions are drawn live
    self.description = description if callable(description) else lambda: description or ""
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
  dm = by_title["Driver Monitoring"]
  switch.callback(True)
  assert bradley.load()[bradley.OPENPILOT_10]
  tunes, policies = [key for key, _ in menu.LATERAL_PROFILES], [key for key, _ in menu.DM_POLICIES]
  assert mode.action_item.selected_button == 1  # openpilot
  assert lateral.action_item.selected_button == tunes.index(bradley.SCARAB)
  assert dm.action_item.selected_button == policies.index(bradley.DM_OP10)
  lateral.callback(tunes.index(bradley.JWONG))
  dm.callback(policies.index(bradley.DM_RELAXED))
  assert bradley.load()[bradley.OPENPILOT_10] and switch.action_item.get_state()  # still on


def menu_rows(monkeypatch):
  from openpilot.selfdrive.ui.layouts.settings import bradley as menu
  monkeypatch.setattr(menu, "toggle_item", lambda t, d, state, **kw: Row(t, d, initial_state=state, **kw))
  monkeypatch.setattr(menu, "multiple_button_item", Row)
  monkeypatch.setattr(menu, "button_item", Row)
  for name in ("status_item", "_GuideHeader", "LearnedTuneView"):
    monkeypatch.setattr(menu, name, lambda: Row(""))
  monkeypatch.setattr(menu, "_request_restart", lambda: None)
  monkeypatch.setattr(menu, "_openpilot10_switch", None)
  monkeypatch.setitem(menu._op10_cache, "t", -10.0)
  return menu, {row.title: row for row in menu.bradley_menu_items()}


def test_menu_marks_what_makes_openpilot10_drive_differently(monkeypatch):
  menu, rows = menu_rows(monkeypatch)
  switch, lateral, dm = rows["openpilot 1.0 Profile"], rows["Lateral Tune"], rows["Driver Monitoring"]
  tire, stop, follow = rows["27jwong Tire Speed Correction"], rows["Blended Stop & Go: mazda-frogpilot"], \
    rows["Follow Distance from the Car"]
  assert "openpilot 1.0:</b>" not in lateral.description()  # off: no notes at all
  switch.callback(True)
  assert [r.title_now() for r in (lateral, dm, tire)] == ["Lateral Tune *", "Driver Monitoring", "27jwong Tire Speed Correction"]
  assert "Now differs from openpilot 1.0:</b> Lateral Tune." in switch.description()
  assert "fixed at 0.36 s" in lateral.description()
  tunes, policies = [k for k, _ in menu.LATERAL_PROFILES], [k for k, _ in menu.DM_POLICIES]
  lateral.callback(tunes.index(bradley.CLAUDE))
  dm.callback(policies.index(bradley.DM_RELAXED))
  tire.callback(True)
  assert [r.title_now() for r in (lateral, dm, tire)] == \
    ["Lateral Tune *", "Driver Monitoring *", "27jwong Tire Speed Correction *"]
  text = lateral.description()
  assert text.startswith("<b>* Differs from openpilot 1.0:</b>")
  assert "steer delay 0.335 instead of 0.37" in text and "steer ratio starting at 18.5" in text
  assert "FrogPilot steering code does not run" in text
  assert "Now differs from openpilot 1.0:</b> Lateral Tune, Driver Monitoring, 27jwong Tire Speed Correction" in \
    switch.description()
  for row in (stop, follow):  # in OP 1.0 these change nothing upstream would not do
    assert not row.title_now().endswith("*") and row.description().startswith("<b>With openpilot 1.0:</b>")
  assert "Safe to leave on" in stop.description() and "1.45 s" in follow.description()
  switch.callback(False)
  assert not lateral.title_now().endswith("*") and "openpilot 1.0:</b>" not in dm.description()


def test_every_menu_setting_has_an_openpilot10_note():
  bradley.save(bradley.OPENPILOT_10, True)
  notes = bradley.openpilot10_notes(bradley.load())
  from openpilot.selfdrive.ui.layouts.settings import bradley as menu
  assert set(menu.OP10_ROW_NAMES) <= set(notes)
  # of the switch's own choices only Scarab, the tune measured for this model, departs from openpilot 1.0
  assert [key for key, (differs, _) in notes.items() if differs] == [bradley.LATERAL_PROFILE]
  bradley.save(bradley.LATERAL_PROFILE, bradley.OP10)
  assert not any(differs for differs, _ in bradley.openpilot10_notes(bradley.load()).values())


def test_menu_comparison_table_rows_match_their_columns():
  from openpilot.selfdrive.ui.layouts.settings import bradley as menu
  for _, headers, fractions, rows, _ in menu.GUIDE_PAGES:
    assert len(headers) == len(fractions) and sum(fractions) == pytest.approx(1.0)
    assert all(len(row) in (1, len(headers)) for row in rows)


def test_learned_torque_is_applied_only_where_the_controller_uses_it():
  from openpilot.starpilot.bradley import openpilot10
  from openpilot.starpilot.bradley.openpilot10 import controlsd
  assert "mazda" not in openpilot10.UPSTREAM_TORQUED_CARS and controlsd.UPSTREAM_TORQUED_CARS is openpilot10.UPSTREAM_TORQUED_CARS
  for profile in bradley.LATERAL_PROFILES:
    assert not bradley.learned_torque_applied({bradley.LATERAL_PROFILE: profile, bradley.OPENPILOT_10: True})
    assert bradley.learned_torque_applied({bradley.LATERAL_PROFILE: profile, bradley.OPENPILOT_10: False}) == \
      (profile not in bradley.FROGPILOT_PIPELINE)
    assert not bradley.runs_frogpilot_pipeline({bradley.LATERAL_PROFILE: profile, bradley.OPENPILOT_10: True})


def op10_drive(on=True, profile=bradley.OP10):
  return {bradley.OPENPILOT_10: on, bradley.LATERAL_PROFILE: profile, "car": str(bradley.CAR.MAZDA_CX_30)}


def test_developer_sidebar_shows_the_locked_friction_openpilot10_steers_with():
  from openpilot.starpilot.bradley import applied
  from openpilot.starpilot.ui.live_developer_sidebar import DeveloperMetrics
  select()
  CP = cx30()
  torque = applied.openpilot10_applied_torque(CP, op10_drive())
  shown = {m.label: m.value for m in DeveloperMetrics().observe(drive=1, car=None, delay=None, torque=None, parameters=None,
                                                               metric=True, cp=CP, applied=torque)}
  assert shown["LOCKED FRICTION"] == "0.33000" and shown["LOCKED LAT ACCEL"] == "1.45000"
  assert applied.openpilot10_applied_torque(CP, op10_drive(on=False)) is None  # StarPilot's own report then
  assert applied.openpilot10_applied_torque(CP, {}) is None


def test_steering_column_shows_friction_fixed_in_openpilot10():
  from openpilot.starpilot.ui import bradley_steer_column as column
  learned = {"delay": 0.57, "delay_learned": False, "friction": 0.203, "laf": 1.45, "torque_learned": True}
  for profile in (bradley.OP10, bradley.MORETORE, bradley.ADVANCED_FROGPILOT):
    by_label = {b["label"]: b for b in column.bubbles(learned, None, profile, op10_drive(profile=profile))}
    base = bradley.profile_baseline(profile)
    assert by_label["FRICTION"]["value"] == f"{base['friction']:.3f}" and by_label["FRICTION"]["detail"] == "fixed in OP 1.0"
  by_label = {b["label"]: b for b in column.bubbles(learned, None, bradley.MORETORE, op10_drive(on=False, profile=bradley.MORETORE))}
  assert by_label["FRICTION"]["value"] == "0.203"  # StarPilot's controller applies the learned value


def test_lookahead_bar_uses_the_timing_the_running_drive_uses(monkeypatch):
  from openpilot.starpilot.bradley import applied
  from openpilot.starpilot.ui import bradley_lookahead
  bradley.save(bradley.LATERAL_PROFILE, bradley.ADVANCED_FROGPILOT)
  for on, frogpilot in ((True, False), (False, True)):
    monkeypatch.setattr(applied, "running_drive", lambda on=on: op10_drive(on=on, profile=bradley.ADVANCED_FROGPILOT))
    monkeypatch.setitem(bradley_lookahead._cache, "t", -10.0)
    assert bradley_lookahead._settings()[1] is frogpilot


def test_learning_mode_unlocks_friction_only_with_the_profile_on(monkeypatch):
  from openpilot.starpilot.bradley import applied
  from openpilot.starpilot.ui import bradley_steer_column as column
  from openpilot.starpilot.ui.live_developer_sidebar import DeveloperMetrics
  assert not bradley.load()[bradley.OP10_LEARNING]  # off by default
  on = {**op10_drive(), bradley.OP10_LEARNING: True}
  assert bradley.learned_torque_applied(on) and not bradley.learned_torque_applied(op10_drive())
  select()
  bradley.save(bradley.OP10_LEARNING, True)
  assert bradley.openpilot10_learning(cx30())
  bradley.save(bradley.OPENPILOT_10, False)
  bradley._openpilot10_selected.cache_clear()
  assert not bradley.openpilot10_learning(cx30())  # no effect with the profile off

  CP = cx30()
  learned = SimpleNamespace(useParams=True, valid=True, frictionCoefficientFiltered=0.203, latAccelFactorFiltered=1.45)
  shown = {m.label: m.value for m in DeveloperMetrics().observe(drive=1, car=None, delay=None, torque=None, parameters=None,
                                                               metric=True, cp=CP, applied=applied.openpilot10_applied_torque(CP, on, learned))}
  assert shown["LEARNED FRICTION"] == "0.20300" and shown["LOCKED LAT ACCEL"] == "1.45000"
  waiting = applied.openpilot10_applied_torque(CP, on, None)  # torqued not publishing yet: the tune's values, unlocked
  assert (waiting.friction, waiting.manualFriction) == (pytest.approx(0.33), False)
  values = {"delay": 0.57, "delay_learned": False, "friction": 0.203, "laf": 1.45, "torque_learned": True}
  friction = {b["label"]: b for b in column.bubbles(values, None, bradley.OP10, on)}["FRICTION"]
  assert friction["value"] == "0.203" and friction["detail"] != "fixed in OP 1.0"


def test_learning_mode_is_marked_as_a_departure(monkeypatch):
  menu, rows = menu_rows(monkeypatch)
  switch, learning = rows["openpilot 1.0 Profile"], rows["openpilot 1.0 Learning Mode"]
  switch.callback(True)
  assert learning.title_now() == "openpilot 1.0 Learning Mode" and "Steer delay is learned either way" in learning.description()
  learning.callback(True)
  assert bradley.load()[bradley.OP10_LEARNING] and learning.title_now() == "openpilot 1.0 Learning Mode *"
  assert "instead of the tune's 0.33" in learning.description() and "openpilot 1.0 Learning Mode" in switch.description()
