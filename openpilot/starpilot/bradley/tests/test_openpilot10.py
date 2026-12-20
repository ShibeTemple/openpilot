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
  bradley.at_start.cache_clear()
  yield
  bradley.at_start.cache_clear()


def select():
  bradley.save(bradley.OPENPILOT_10, True)
  bradley.at_start.cache_clear()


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
  bradley.at_start.cache_clear()
  assert not bradley.advanced_frogpilot_active(cx30())  # upstream's steering code
  bradley.save(bradley.OPENPILOT_10, False)
  bradley.at_start.cache_clear()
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
  bradley.at_start.cache_clear()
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
  bradley.at_start.cache_clear()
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
    self.visible = lambda: True

  def set_visible(self, visible):
    self.visible = visible


TUNES, DM = "Steering Tune", "Driver Monitoring"


def menu_rows(monkeypatch):
  from openpilot.selfdrive.ui.layouts.settings import bradley as menu
  saved = {"BlendedACC": False}
  params = SimpleNamespace(get_bool=saved.get, put_bool=lambda k, v, block=False: saved.update({k: v}))
  monkeypatch.setattr(menu, "Params", lambda: params)
  monkeypatch.setattr(menu, "toggle_item", lambda t, d, state, **kw: Row(t, d, initial_state=state, **kw))
  monkeypatch.setattr(menu, "multiple_button_item", Row)
  monkeypatch.setattr(menu, "button_item", lambda t, text, d, **kw: Row(t, d, **kw))
  for name in ("status_item", "BradleyGuide", "LearnedTuneView"):
    monkeypatch.setattr(menu, name, lambda: Row(""))
  monkeypatch.setattr(menu, "text_item", lambda t, value, d: Row(t, d))
  monkeypatch.setattr(menu, "_request_restart", lambda: None)
  front = menu.bradley_menu_items()
  return menu, {row.title: row for item in front for row in (item, *getattr(item, "submenu", ()))}


def choose(menu, row, options, value):
  row.callback([key for key, _ in options].index(value))


def chosen(row, options):
  return [key for key, _ in options][row.action_item.selected_button]


def test_menu_mode_moves_tune_and_monitoring_and_puts_them_back(monkeypatch):
  bradley.save(bradley.CLOSE_FOLLOW, True)
  menu, rows = menu_rows(monkeypatch)
  mode, tune, dm, follow = rows["Driving Mode"], rows[TUNES], rows[DM], rows["Low-Speed Close Follow"]
  for value in bradley.DRIVE_MODES[1:]:
    choose(menu, mode, menu.MODES, value)
    assert chosen(mode, menu.MODES) == value and not bradley.load()[bradley.OPENPILOT_10]
  choose(menu, mode, menu.MODES, bradley.MODE_OP10)
  assert bradley.load()[bradley.OPENPILOT_10]
  assert (chosen(tune, menu.LATERAL_PROFILES), chosen(dm, menu.DM_POLICIES)) == (bradley.SCARAB, bradley.DM_OP10)
  choose(menu, dm, menu.DM_POLICIES, bradley.DM_RELAXED)
  assert chosen(mode, menu.MODES) == bradley.MODE_OP10
  choose(menu, mode, menu.MODES, bradley.MODE_BLENDED)
  # the tune comes back, the monitoring picked meanwhile stays, and what OP 1.0 masked is shown as saved
  assert (chosen(tune, menu.LATERAL_PROFILES), chosen(dm, menu.DM_POLICIES)) == (bradley.ADVANCED_FROGPILOT, bradley.DM_RELAXED)
  assert follow.action_item.state and bradley.load()[bradley.CLOSE_FOLLOW]


def test_menu_reaches_every_setting_and_hides_only_what_does_nothing(monkeypatch):
  from openpilot.starpilot.bradley import applied
  menu, rows = menu_rows(monkeypatch)
  grouped = [key for _, _, _, keys in menu.GROUPS for key in keys]
  front = {bradley.LATERAL_PROFILE, bradley.DRIVER_MONITORING, *applied.MODE_KEYS}
  assert sorted(grouped) == sorted(set(bradley.DEFAULTS) - front - {bradley.GHOST_MODE})  # Ghost Mode is under Network
  assert set(menu.DESCRIPTIONS) == set(grouped)
  for title, _, _, keys in menu.GROUPS:
    assert [row.title for row in rows[title].submenu][-len(keys) - 1:-1] == [applied.NAMES[key] for key in keys]
  for mode in bradley.DRIVE_MODES:
    choose(menu, rows["Driving Mode"], menu.MODES, mode)
    choose(menu, rows[TUNES], menu.LATERAL_PROFILES, bradley.MORETORE)
    for key in grouped:
      assert rows[applied.NAMES[key]].visible() == (mode in bradley.SETTING_MODES.get(key, bradley.DRIVE_MODES))
  choose(menu, rows["Driving Mode"], menu.MODES, bradley.MODE_OP10)
  choose(menu, rows[TUNES], menu.LATERAL_PROFILES, bradley.OP10)
  assert rows["Calm Steering"].visible()
  choose(menu, rows[TUNES], menu.LATERAL_PROFILES, bradley.SCARAB)
  assert not rows["Calm Steering"].visible() and "Calm Steering" in rows[menu.STEERING].submenu[-1].description()


def test_option_groups_open_their_own_page_and_back_returns(monkeypatch):
  """The comma 3's settings screen with the real menu: OPEN, change a setting, Back, all by touch requests."""
  from openpilot.selfdrive.ui.layouts.settings import bradley as menu
  from openpilot.starpilot.ui.feature_settings_state import FeatureUiAction
  from openpilot.starpilot.ui.starpilot_settings_adapter_large import StarPilotSettingsAdapterLarge
  from openpilot.starpilot.ui.tests.test_native_settings_pages import fake_fonts
  monkeypatch.setattr(menu.gui_app, "font", lambda *_: menu.rl.Font())  # no window, so no fonts are loaded
  left, items = [], [menu.text_item("End to End", "")]
  menu.add_bradley_menu(items)
  panel = SimpleNamespace(_scroller=SimpleNamespace(_items=items), _update_state=lambda: None,
                          show_event=lambda: None, hide_event=lambda: None)
  pane = StarPilotSettingsAdapterLarge(panel, fake_fonts(), "Toggles", lambda: left.append(1))
  pane.show_event()

  def rows():
    return {row.label: row for row in pane.snapshot().rows}

  def open_page(label, kind="action"):
    pane._emit(FeatureUiAction(kind, rows()[label], 0))
    return pane.snapshot().parent_title, pane.snapshot().title

  def back():
    pane._emit(FeatureUiAction("back", None, 0))
  assert list(rows()) == ["Bradley's Menu", "End to End"]
  assert open_page("Bradley's Menu", "details") == ("Toggles", "Bradley's Menu")  # a tap anywhere on the row
  top = list(rows())
  assert "End to End" not in top and top[-4:] == [menu.STEERING, menu.SPEED, menu.SCREEN, "Compare Tunes & Modes"]
  pushed = []
  monkeypatch.setattr(menu.gui_app, "push_widget", pushed.append)
  pane._emit(FeatureUiAction("action", rows()["Compare Tunes & Modes"], 0))
  assert isinstance(pushed[0], menu.BradleyGuide)
  pane._emit(FeatureUiAction("scroll", None, 1))
  scroll = pane.scroll
  assert scroll > 0 and open_page(menu.SCREEN) == ("Bradley's Menu", menu.SCREEN) and pane.scroll == 0
  before = bradley.load()[bradley.INFO_LINE]
  pane._emit(FeatureUiAction("change", rows()["Onroad Info Line"], 1))
  assert bradley.load()[bradley.INFO_LINE] is not before
  pane._update_state()
  back()
  assert list(rows()) == top and pane.scroll == scroll
  back()
  assert list(rows()) == ["Bradley's Menu", "End to End"] and not left
  back()
  assert left
  open_page("Bradley's Menu")
  open_page(menu.STEERING)
  pane.hide_event()
  pane.show_event()
  assert pane.snapshot().title == "Toggles"  # leaving Settings starts at the top again


def test_sidebar_back_button_goes_up_one_page_at_a_time(monkeypatch):
  """With the sidebar showing, Back is StarPilot's round button there: tapped for real, through the shell's own routing."""
  from openpilot.selfdrive.ui.layouts.settings import bradley as menu
  from openpilot.starpilot.ui import runtime_app
  from openpilot.starpilot.ui.feature_settings_state import FeatureUiAction
  from openpilot.starpilot.ui.presentation import Profile
  from openpilot.starpilot.ui.settings_state import Destination, SettingsInput, SettingsState
  from openpilot.starpilot.ui.starpilot_settings_adapter_large import StarPilotSettingsAdapterLarge
  from openpilot.starpilot.ui.shell import ShellMode, ShellRequest
  from openpilot.starpilot.ui.tests.test_native_settings_pages import fake_fonts
  monkeypatch.setattr(menu.gui_app, "font", lambda *_: menu.rl.Font())
  items = []
  menu.add_bradley_menu(items)
  panel = SimpleNamespace(_scroller=SimpleNamespace(_items=items), _update_state=lambda: None,
                          show_event=lambda: None, hide_event=lambda: None)
  pane = StarPilotSettingsAdapterLarge(panel, fake_fonts(), "Toggles", lambda: None)
  pane.show_event()
  layout = SimpleNamespace(_large_panels={Destination.TOGGLES: pane}, _network_bridge=None)
  star = runtime_app.StarShellSession.__new__(runtime_app.StarShellSession)
  star.profile, star._mode, star.selected, star._snapshot_cache = Profile.LARGE, ShellMode.SETTINGS, Destination.TOGGLES, None
  star._on_destination_change = None
  star.input = SimpleNamespace(cancel=lambda: None)
  star.native_back = lambda destination: runtime_app.StarMainLayout._large_panel_back(layout, destination)
  sidebar = SettingsInput(Profile.LARGE, lambda action: star._emit(ShellRequest("settings", action)), lambda: star.selected)

  def tap_back():
    sidebar.press(250, 160, SettingsState(sidebar_expanded=True))
    sidebar.release(250, 160, SettingsState(sidebar_expanded=True))
    return pane.snapshot().title, star.selected

  def open_row(label, kind="action"):
    pane._emit(FeatureUiAction(kind, next(row for row in pane.snapshot().rows if row.label == label), 0))
    return pane.snapshot().title
  for title in (menu.STEERING, menu.SPEED, menu.SCREEN):
    open_row("Bradley's Menu")
    assert open_row(title) == title
    assert tap_back() == ("Bradley's Menu", Destination.TOGGLES)
    assert tap_back() == ("Toggles", Destination.TOGGLES)
  open_row("Bradley's Menu")
  for picker in ("Driving Mode", "Driver Monitoring"):
    assert open_row(picker, "open").startswith(picker) and pane.snapshot().editor
    assert tap_back() == ("Bradley's Menu", Destination.TOGGLES)
  tap_back()
  assert tap_back()[1] == Destination.STAR  # from Toggles itself, as before


def test_menu_marks_what_makes_openpilot10_drive_differently(monkeypatch):
  menu, rows = menu_rows(monkeypatch)
  mode, tune, dm, tire, learning = (rows[t] for t in ("Driving Mode", TUNES, DM, "27jwong Tire Speed Correction", "Learned Friction"))
  tire.callback(True)
  assert "openpilot 1.0:</b>" not in tire.description() and not tire.title_now().endswith("*")
  choose(menu, mode, menu.MODES, bradley.MODE_OP10)
  tire.callback(False)
  assert [r.title_now().endswith("*") for r in (tune, dm, tire, learning)] == [True, False, False, False]
  assert "fixed at 0.36 s" in tune.description() and mode.description().endswith("openpilot 1.0:</b> Steering Tune.")
  choose(menu, tune, menu.LATERAL_PROFILES, bradley.CLAUDE)
  choose(menu, dm, menu.DM_POLICIES, bradley.DM_RELAXED)
  learning.callback(True)
  text = tune.description()
  assert text.startswith("<b>* Differs from openpilot 1.0:</b>") and "steer delay 0.335 instead of 0.37" in text
  assert "steer ratio starting at 18.5" in text and "FrogPilot steering code does not run" in text
  assert "instead of the tune's 0.33" in learning.description()
  assert mode.description().endswith("Steering Tune, Learned Friction, Driver Monitoring.")
  choose(menu, tune, menu.LATERAL_PROFILES, bradley.OP10)
  assert not tune.title_now().endswith("*")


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
  bradley.at_start.cache_clear()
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
