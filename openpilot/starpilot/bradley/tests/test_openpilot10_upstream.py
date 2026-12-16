"""The openpilot 1.0 profile runs upstream openpilot 1.0's own processes, fed this tree's real message schemas."""
import subprocess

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
  caches = (bradley._openpilot10_selected, bradley._frogpilot_pipeline_selected)
  for cached in caches:
    cached.cache_clear()
  yield
  for cached in caches:
    cached.cache_clear()


def select(on=True):
  bradley.save(bradley.OPENPILOT_10, on)
  bradley._openpilot10_selected.cache_clear()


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


def test_monitoring_falls_back_to_the_last_car_with_the_car_off(monkeypatch):
  select()
  import openpilot.starpilot.schema_cache as schema_cache
  monkeypatch.setattr(schema_cache, "get_cache", lambda params, key: cx30().to_bytes() if key == "CarParamsPersistent" else None)
  assert openpilot10.selected(FakeParams(None), block=False)
  monkeypatch.setattr(schema_cache, "get_cache", lambda params, key: None)
  assert not openpilot10.selected(FakeParams(None), block=False)  # no car seen yet: StarPilot's


@pytest.mark.parametrize("module, upstream_module", [
  ("openpilot.selfdrive.controls.controlsd", "openpilot.starpilot.bradley.openpilot10.controlsd"),
  ("openpilot.selfdrive.controls.radard", "openpilot.starpilot.bradley.openpilot10.radard"),
  ("openpilot.selfdrive.monitoring.dmonitoringd", "openpilot.starpilot.bradley.openpilot10.dmonitoringd"),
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
             "if self.sm.all_checks(['lateralTorqueParameters']) and torque_params.useParams:")
  missing = [line for line in theirs_src.splitlines() if line.strip() and line.rstrip() not in our_lines
             and not line.strip().startswith(allowed)]
  assert missing == []


# --- controlsd: upstream's loop, end to end on the CX-30

def make_controls(monkeypatch):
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


def test_monitoring_process_publishes_with_this_trees_cereal(monkeypatch):
  monkeypatch.setattr(up_dmonitoringd, "config_realtime_process", lambda *a: None)
  monkeypatch.setattr(up_dmonitoringd, "Params", FakeParams)
  pm = FakePM(['driverMonitoringState'])
  monkeypatch.setattr(up_dmonitoringd.messaging, "PubMaster", lambda services: pm)
  frames = iter(range(3))

  class SM(FakeSM):
    def update(self, timeout=0):
      if next(frames, None) is None:
        raise StopIteration
  monkeypatch.setattr(up_dmonitoringd.messaging, "SubMaster", SM)
  with pytest.raises(StopIteration):
    up_dmonitoringd.dmonitoringd_thread()
  assert 'driverMonitoringState' in pm.sent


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


def test_profile_drives_scarab_once_compiled(monkeypatch, tmp_path):
  from openpilot.starpilot.models import manager
  monkeypatch.setattr(manager, "compiled_scarab", lambda: None)
  waiting = manager.resolve_openpilot10_runtime()
  assert waiting.small_id == manager.DEFAULT_SMALL and not waiting.allow_big
  pkl = tmp_path / "scarab.pkl"
  monkeypatch.setattr(manager, "compiled_scarab", lambda: (pkl, "ab" * 32, {}))
  ready = manager.resolve_openpilot10_runtime()
  assert (ready.small_id, ready.small_path, ready.allow_big) == (manager.SCARAB_MODEL_ID, pkl, False)


def test_action_timing_is_upstreams():
  from openpilot.selfdrive.modeld import constants, modeld
  # upstream modeld: LAT_SMOOTH_SECONDS 0.0, LONG_SMOOTH_SECONDS 0.3
  assert (constants.LAT_SMOOTH_SECONDS, modeld.LONG_SMOOTH_SECONDS, up_controlsd.LAT_SMOOTH_SECONDS) == (0.0, 0.3, 0.0)
