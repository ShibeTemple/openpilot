"""The openpilot 1.0 profile runs upstream openpilot 1.0's own processes, fed this tree's real message schemas."""
import subprocess
from types import SimpleNamespace

import pytest

from opendbc.car.mazda import bradley
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.structs import car
from openpilot.cereal import log, messaging
from openpilot.common.basedir import BASEDIR
from openpilot.starpilot.bradley import openpilot10
from openpilot.starpilot.bradley.openpilot10 import controlsd as up_controlsd
from openpilot.starpilot.bradley.openpilot10 import dmonitoringd as up_dmonitoringd
from openpilot.starpilot.bradley.openpilot10 import radard as up_radard
from openpilot.starpilot.bradley.openpilot10.desire_helper import UpstreamDesireHelper
from openpilot.starpilot.bradley.openpilot10.monitoring_policy import DriverMonitoring

UPSTREAM = "64dce15d2592b306701995c1ab32ed09e2802be0"


@pytest.fixture(autouse=True)
def settings_file(tmp_path, monkeypatch):
  monkeypatch.setattr(bradley, "settings_path", lambda: str(tmp_path / "bradley_menu.json"))
  bradley.at_start.cache_clear()
  yield
  bradley.at_start.cache_clear()


def select(on=True):
  bradley.save(bradley.OPENPILOT_10, on)
  bradley.at_start.cache_clear()


def cx30():
  return CarInterface.get_non_essential_params(bradley.CAR.MAZDA_CX_30)


class FakeParams:
  def __init__(self, car_params=None, persistent=None):
    self.store = {"CarParams": car_params}
    self.persistent = persistent

  def get(self, key, block=False):
    if key == "CarParams" and self.store["CarParams"] is None and block:
      pytest.fail("blocked waiting for CarParams")
    return self.store.get(key)

  def get_bool(self, key):
    return False

  def put_bool(self, key, value):
    pass


class FakeSM:
  """messaging.SubMaster with real capnp readers, so a field this tree's cereal lacks fails here."""
  def __init__(self, services, *args, **kwargs):
    self.data = {}
    for s in services:
      try:
        self.data[s] = getattr(messaging.new_message(s), s)
      except Exception:  # list services (onroadEvents)
        self.data[s] = getattr(messaging.new_message(s, 0), s)
    if 'modelV2' in self.data:  # a running model always sends these
      self.data['modelV2'].meta.disengagePredictions.brakeDisengageProbs = [0.0] * 6
    self.seen = dict.fromkeys(services, True)
    self.alive = dict.fromkeys(services, True)
    self.recv_frame = dict.fromkeys(services, 0)
    self.valid = dict.fromkeys(services, True)
    self.updated = dict.fromkeys(services, True)
    self.logMonoTime = dict.fromkeys(services, 0)

  def __getitem__(self, s):
    return self.data[s]

  def __setitem__(self, s, value):
    self.data[s] = value

  def update(self, timeout=0):
    pass

  def all_checks(self, services=None):
    return all(self.valid[s] for s in (services or self.valid))


class FakePM:
  def __init__(self, services):
    self.services = services
    self.sent = {}

  def send(self, s, dat):
    assert s in self.services
    self.sent[s] = dat.as_reader() if hasattr(dat, "as_reader") else dat


def upstream_source(path):
  return subprocess.run(["git", "show", f"{UPSTREAM}:{path}"], cwd=BASEDIR, capture_output=True, text=True).stdout


# --- which processes run upstream's code

def test_selected_only_for_the_cx30_with_the_switch_on():
  params = FakeParams(cx30().to_bytes())
  assert not openpilot10.selected(params)
  select()
  assert openpilot10.selected(params)
  other = CarInterface.get_non_essential_params("MAZDA_3_2019")
  assert not openpilot10.selected(FakeParams(other.to_bytes()))


@pytest.mark.parametrize("policy", [bradley.DM_OP10, bradley.DM_FROGPILOT, bradley.DM_STARPILOT, bradley.DM_RELAXED])
@pytest.mark.parametrize("profile", [True, False])
def test_monitoring_follows_the_monitoring_choice_in_either_mode(monkeypatch, policy, profile):
  from openpilot.selfdrive.monitoring import dmonitoringd
  bradley.save(bradley.OPENPILOT_10, profile)
  bradley.save(bradley.DRIVER_MONITORING, policy)
  ran = []
  monkeypatch.setattr(up_dmonitoringd, "main", lambda: ran.append("upstream"))
  monkeypatch.setattr(dmonitoringd, "dmonitoringd_thread", lambda: ran.append("starpilot"))
  dmonitoringd.main()
  assert ran == (["upstream"] if policy == bradley.DM_OP10 else ["starpilot"])


@pytest.mark.parametrize("module, upstream_module", [
  ("openpilot.selfdrive.controls.controlsd", "openpilot.starpilot.bradley.openpilot10.controlsd"),
  ("openpilot.selfdrive.controls.radard", "openpilot.starpilot.bradley.openpilot10.radard"),
])
@pytest.mark.parametrize("on", [True, False])
def test_process_runs_upstreams_main_only_in_the_profile(monkeypatch, module, upstream_module, on):
  import importlib
  mod, up = importlib.import_module(module), importlib.import_module(upstream_module)
  monkeypatch.setattr(openpilot10, "selected", lambda params, block=True: on)
  ran = []
  monkeypatch.setattr(up, "main", lambda: ran.append("upstream"))
  monkeypatch.setattr(mod, "config_realtime_process", lambda *a, **k: (_ for _ in ()).throw(SystemExit("starpilot")),
                      raising=False)
  monkeypatch.setattr(mod, "dmonitoringd_thread", lambda: ran.append("starpilot"), raising=False)
  try:
    mod.main()
  except SystemExit:
    ran.append("starpilot")
  assert ran == (["upstream"] if on else ["starpilot"])


# --- the copies are upstream's

@pytest.mark.parametrize("ours, theirs", [
  ("latcontrol_torque.py", "openpilot/selfdrive/controls/lib/latcontrol_torque.py"),
  ("radard.py", "openpilot/selfdrive/controls/radard.py"),
  ("desire_helper.py", "openpilot/selfdrive/controls/lib/desire_helper.py"),
  ("monitoring_policy.py", "openpilot/selfdrive/monitoring/policy.py"),
  ("controlsd.py", "openpilot/selfdrive/controls/controlsd.py"),
  ("dmonitoringd.py", "openpilot/selfdrive/monitoring/dmonitoringd.py"),
])
def test_copies_keep_every_upstream_line_that_decides_anything(ours, theirs):
  theirs_src = upstream_source(theirs)
  if not theirs_src:
    pytest.skip("upstream commit not fetched")
  mine = (openpilot10.__path__[0] + "/" + ours)
  with open(mine) as f:
    our_lines = {line.rstrip() for line in f}
  # the documented changes: imports, main()'s placement, and the four fields this cereal lacks
  allowed = ("import ", "from ", "#!", "config_realtime_process", "if __name__", "main()", "dm.lockoutUntilRestart",
             "if self.lockout_active and not dm.lockoutUntilRestart", "dm.sleepAlert1Count", "dm.visionPolicyState.alwaysOnSleep",
             "if self.sm.all_checks(['lateralTorqueParameters']) and torque_params.useParams:",
             # Always On Lateral: the subscriptions, and the monitoring step's engaged input
             "'driverMonitoringState', 'onroadEvents', 'driverAssistance'], poll='selfdriveState')",
             "def run_step(self, sm, demo=False):", "enabled = sm['selfdriveState'].enabled",
             ("sm = messaging.SubMaster(['driverStateV2', 'extrinsicsCalibration', 'carState', 'selfdriveState', 'modelV2'], " +
              "poll='driverStateV2')"), "valid = sm.all_checks()", "DM.run_step(sm, demo=demo_mode)")
  missing = [line for line in theirs_src.splitlines() if line.strip() and line.rstrip() not in our_lines
             and not line.strip().startswith(allowed)]
  assert missing == []


# --- controlsd: upstream's loop, end to end on the CX-30

def make_controls(monkeypatch, *, aol=False):
  monkeypatch.setattr(up_controlsd, "feature_enabled", lambda params, cp, feature, env, **kw: aol and feature == "aol")
  select()
  CP = cx30()
  monkeypatch.setattr(up_controlsd, "Params", lambda: FakeParams(CP.to_bytes()))
  monkeypatch.setattr(up_controlsd.messaging, "SubMaster", FakeSM)
  monkeypatch.setattr(up_controlsd.messaging, "PubMaster", FakePM)
  return up_controlsd.Controls()


def drive(controls, *, curvature=0.002, a_target=0.5, active=True, steps=50):
  sm = controls.sm
  sm['carState'] = car.CarState.new_message(vEgo=20.0, vCruise=100.0, vCruiseCluster=100.0, canValid=True)
  sm['carState'].cruiseState.enabled = True
  sm['selfdriveState'] = log.SelfdriveState.new_message(enabled=active, active=active)
  sm['vehicleParameters'] = log.VehicleParameters.new_message(stiffnessFactor=1.0, steerRatio=15.0)
  sm['lateralDelay'] = log.LateralDelay.new_message(lateralDelay=0.3)
  sm['longitudinalPlan'] = log.LongitudinalPlan.new_message(aTarget=a_target)
  sm['modelV2'] = log.ModelDataV2.new_message()
  sm['modelV2'].action.desiredCurvature = curvature
  sm.valid['lateralManeuverPlan'] = False
  for _ in range(steps):
    CC, lac_log = controls.state_control()
    controls.publish(CC, lac_log)
  return controls.pm.sent


def test_controls_steer_to_the_models_curvature_and_follow_the_plan(monkeypatch):
  controls = make_controls(monkeypatch)
  assert type(controls.LaC).__module__ == "openpilot.starpilot.bradley.openpilot10.latcontrol_torque"
  assert type(controls.LoC).__module__ == "openpilot.starpilot.bradley.openpilot10.longcontrol"
  sent = drive(controls)
  CC = sent['carControl'].carControl
  assert CC.latActive and CC.longActive
  assert sent['controlsState'].controlsState.desiredCurvature == pytest.approx(0.002, abs=2e-4)
  assert CC.actuators.torque < 0 and CC.actuators.accel > 0  # a left curve; negative = left torque in this convention
  assert sent['controlsState'].controlsState.lateralControlState.which() == 'torqueState'


def test_controls_hold_nothing_when_disengaged(monkeypatch):
  sent = drive(make_controls(monkeypatch), active=False)
  CC = sent['carControl'].carControl
  assert not CC.latActive and not CC.longActive
  assert CC.actuators.torque == 0 and CC.actuators.accel == 0


def test_controls_ignore_learned_torque_for_mazda_as_upstream(monkeypatch):
  controls = make_controls(monkeypatch)
  tune = controls.LaC.torque_params.latAccelFactor
  tp = messaging.new_message('lateralTorqueParameters').lateralTorqueParameters
  tp.useParams, tp.latAccelFactorFiltered = True, 9.0
  controls.sm['lateralTorqueParameters'] = tp
  drive(controls, steps=2)
  assert controls.LaC.torque_params.latAccelFactor == tune  # upstream's torqued does not learn for Mazda


def test_learning_mode_steers_with_the_learned_friction(monkeypatch):
  bradley.save(bradley.OP10_LEARNING, True)
  controls = make_controls(monkeypatch)
  tp = messaging.new_message('lateralTorqueParameters').lateralTorqueParameters
  tp.useParams, tp.frictionCoefficientFiltered, tp.latAccelFactorFiltered = True, 0.203, 1.45
  controls.sm['lateralTorqueParameters'] = tp
  drive(controls, steps=2)
  assert controls.LaC.torque_params.friction == pytest.approx(0.203)
  tp.useParams, tp.frictionCoefficientFiltered = False, 0.25  # torqued not ready: the last applied values stay
  drive(controls, steps=2)
  assert controls.LaC.torque_params.friction == pytest.approx(0.203)


# --- radard

def test_radard_publishes_the_models_lead():
  RD = up_radard.RadarD(0.1)
  sm = FakeSM(['modelV2', 'carState', 'radarTracks'])
  sm['carState'] = car.CarState.new_message(vEgo=20.0)
  sm['modelV2'] = log.ModelDataV2.new_message()
  sm['modelV2'].velocity.x = [20.0] * 33
  leads = sm['modelV2'].init('leadsV3', 3)
  for lead in leads:
    lead.prob = 0.9
    lead.t = [0.0, 2.0, 4.0, 6.0, 8.0, 10.0]
    lead.x = [30.0] * 6
    lead.y = [0.0] * 6
    lead.v = [18.0] * 6
    lead.a = [0.0] * 6
    lead.xStd = lead.yStd = lead.vStd = lead.aStd = [0.5] * 6
  pm = FakePM(['radarState'])
  for _ in range(5):
    RD.update(sm, car.RadarData.new_message())
    RD.publish(pm)
  lead = pm.sent['radarState'].radarState.leadOne
  assert lead.present and lead.dRel == pytest.approx(30.0, abs=3.0)


# --- driver monitoring

def test_monitoring_policy_runs_and_publishes(monkeypatch):
  DM = DriverMonitoring(rhd_saved=False, always_on=False)
  sm = FakeSM(['driverStateV2', 'extrinsicsCalibration', 'carState', 'selfdriveState', 'modelV2'])
  sm['carState'] = car.CarState.new_message(vEgo=20.0, gearShifter=car.CarState.GearShifter.drive)
  sm['selfdriveState'] = log.SelfdriveState.new_message(enabled=True, active=True)
  sm['extrinsicsCalibration'] = log.ExtrinsicsCalibration.new_message(rpyCalib=[0.0, 0.0, 0.0])
  sm['modelV2'] = log.ModelDataV2.new_message()
  sm['modelV2'].meta.disengagePredictions.brakeDisengageProbs = [0.0] * 6
  for _ in range(20):
    DM.run_step(sm)
  dat = DM.get_state_packet()
  dm = dat.driverMonitoringState
  assert not dm.lockout and dm.alertLevel is not None


@pytest.mark.parametrize("aol", [False, True])
def test_monitoring_process_publishes_with_this_trees_cereal(monkeypatch, aol):
  monkeypatch.setattr(up_dmonitoringd, "config_realtime_process", lambda *a: None)
  monkeypatch.setattr(up_dmonitoringd, "Params", FakeParams)
  monkeypatch.setattr(up_dmonitoringd, "feature_requested", lambda params, feature: aol and feature == "aol")
  monkeypatch.setattr(up_dmonitoringd, "monitoring_lateral_engaged", lambda sm, now_ns: True)
  steps = []
  real_step = DriverMonitoring.run_step
  monkeypatch.setattr(DriverMonitoring, "run_step", lambda self, sm, demo=False, aol_lateral_engaged=False:
                      steps.append(aol_lateral_engaged) or real_step(self, sm, demo, aol_lateral_engaged))
  pm = FakePM(['driverMonitoringState'])
  monkeypatch.setattr(up_dmonitoringd.messaging, "PubMaster", lambda services: pm)
  frames = iter(range(3))
  subscribed = []

  class SM(FakeSM):
    def __init__(self, services, *args, **kwargs):
      subscribed.extend(services)
      super().__init__(services, *args, **kwargs)

    def update(self, timeout=0):
      if next(frames, None) is None:
        raise StopIteration
  monkeypatch.setattr(up_dmonitoringd.messaging, "SubMaster", SM)
  with pytest.raises(StopIteration):
    up_dmonitoringd.dmonitoringd_thread()
  assert 'driverMonitoringState' in pm.sent
  assert ('aolAxisState' in subscribed) == aol and steps and all(step == aol for step in steps)


# --- modeld: lane changes as upstream

def test_lane_change_is_upstreams_nudge_and_never_automatic():
  DH = UpstreamDesireHelper(object())
  CS = car.CarState.new_message(vEgo=25.0, leftBlinker=True)
  for _ in range(10):  # blinker alone (StarPilot's auto lane change would start here)
    DH.update(CS, True, 0.0, auto_evidence=True, engaged=True, navigation_turn=None)
  assert DH.lane_change_state == log.LaneChangeState.preLaneChange
  CS.steeringPressed, CS.steeringTorque = True, 1.0
  DH.update(CS, True, 0.0, auto_evidence=True, engaged=True, navigation_turn=None)
  assert DH.lane_change_state == log.LaneChangeState.laneChangeStarting
  assert DH.auto_status == "manualRequired"


def test_upstream_desire_helper_has_everything_modeld_calls():
  # modeld's loop calls these on whichever helper it built; a missing one crash-loops modeld ("Process Not Running")
  import re
  with open(f"{BASEDIR}/openpilot/selfdrive/modeld/modeld.py") as f:
    modeld_src = f.read()
  used = set(re.findall(r"\bDH\.(\w+)", modeld_src)) | {"policy", "lane_change_state"}
  DH = UpstreamDesireHelper(object())
  assert used and all(hasattr(DH, name) for name in used), used - {n for n in used if hasattr(DH, n)}
  CS = car.CarState.new_message(vEgo=25.0, leftBlinker=True)
  assert DH.waiting_for_lane(CS)
  CS.vEgo = 5.0
  assert not DH.waiting_for_lane(CS)


def test_profile_drives_the_built_in_model_whatever_is_saved(monkeypatch, tmp_path):
  from openpilot.starpilot.bradley.openpilot10 import model_selection
  from openpilot.starpilot.models import manager
  # a comma that had the locally compiled Scarab selected: the same model is built in as Crumbly Cheddar
  manager.atomic_json(tmp_path / "preferences.json", {"small": "scarab", "big": "", "scarabDefaultApplied": True})
  starpilot = manager.resolve_runtime(False, root=tmp_path)
  ours = model_selection()
  assert ours.small_path.is_file() and not ours.allow_big
  assert (ours.small_id, ours.small_path, ours.small_version, ours.small_sha256) == (
    starpilot.small_id, starpilot.small_path, starpilot.small_version, starpilot.small_sha256) == (
    manager.DEFAULT_SMALL, manager.shipped_default(), "v16", manager.DEFAULT_SMALL_SHA256)


def test_action_timing_is_upstreams():
  from openpilot.selfdrive.modeld import constants, modeld
  # upstream modeld: LAT_SMOOTH_SECONDS 0.0, LONG_SMOOTH_SECONDS 0.3
  assert (constants.LAT_SMOOTH_SECONDS, modeld.LONG_SMOOTH_SECONDS, up_controlsd.LAT_SMOOTH_SECONDS) == (0.0, 0.3, 0.0)


# --- Always On Lateral in the profile

def aol_controls(monkeypatch, *, lateral=True, native_lateral=True, allowed=True, longitudinal=False):
  controls = make_controls(monkeypatch, aol=True)
  assert controls.aol and 'aolAxisState' in controls.sm.data
  axis = SimpleNamespace(sessionId="s1", nativeAcknowledged=True, lateralActive=lateral, desiredLateral=lateral,
                         longitudinalActive=longitudinal, desiredLongitudinal=longitudinal)
  native = SimpleNamespace(requestedLateral=native_lateral, lateralAllowed=allowed, requestedLongitudinal=longitudinal,
                           longitudinalAllowed=True)
  monkeypatch.setattr(up_controlsd, "current_axis", lambda sm, now_ns: axis)
  monkeypatch.setattr(up_controlsd, "current_native", lambda sm, CP, now_ns, axis_session_id=None: native)
  return controls


def test_aol_steers_with_cruise_off(monkeypatch):
  sent = drive(aol_controls(monkeypatch), active=False)  # selfdrived not engaged: AOL alone
  CC = sent['carControl'].carControl
  assert CC.latActive and not CC.longActive and CC.actuators.torque != 0


@pytest.mark.parametrize("kw", [{"native_lateral": False}, {"allowed": False}, {"lateral": False}])
def test_aol_needs_the_pandas_agreement(monkeypatch, kw):
  sent = drive(aol_controls(monkeypatch, **kw), active=False)
  assert not sent['carControl'].carControl.latActive


def test_without_aol_upstreams_engagement_rule_is_untouched(monkeypatch):
  controls = make_controls(monkeypatch)
  assert not controls.aol
  assert not drive(controls, active=False)['carControl'].carControl.latActive


def test_monitoring_counts_aol_steering_as_engaged(monkeypatch):
  seen = []
  DM = DriverMonitoring(rhd_saved=False, always_on=False)
  monkeypatch.setattr(DM, "_update_events", lambda driver_engaged, op_engaged, lowspeed, wrong_gear: seen.append(op_engaged))
  sm = FakeSM(['driverStateV2', 'extrinsicsCalibration', 'carState', 'selfdriveState', 'modelV2'])
  sm['carState'] = car.CarState.new_message(vEgo=20.0, gearShifter=car.CarState.GearShifter.drive)
  sm['extrinsicsCalibration'] = log.ExtrinsicsCalibration.new_message(rpyCalib=[0.0, 0.0, 0.0])
  DM.run_step(sm)
  DM.run_step(sm, aol_lateral_engaged=True)
  assert seen == [False, True]
