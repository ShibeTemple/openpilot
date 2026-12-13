"""Mazda: the CEM standstill hold ends the way mazda-frogpilot's stop-and-go goes: planner go, model go, lead away."""
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from openpilot.starpilot.conditional_mode.stop_release import (DEPARTED_DWELL_NS, DEPARTED_GLITCH_NS, DepartedLeadRelease,
                                                               departed_owner_for)

DRIVE = 1_000_000_000
STEP = 50_000_000
DRIVE_GEAR = structs.CarState.GearShifter.drive


def mazda(**kw):
  values = {'openpilotLongitudinalControl': True, 'passive': False, 'dashcamOnly': False, 'notCar': False, 'brand': 'mazda'}
  values.update(kw)
  return SimpleNamespace(**values)


class SM(dict):
  def __init__(self, now, **over):
    lead = SimpleNamespace(present=True, dRel=8., vLead=2.3, aLeadK=1.4, yRel=0.2)
    lead.__dict__.update(over.pop('lead', {}))
    super().__init__(
      carState=SimpleNamespace(canValid=True, canTimeout=False, accFaulted=False, doorOpen=False, seatbeltUnlatched=False,
                               standstill=True, gearShifter=DRIVE_GEAR, gasPressed=False, brakePressed=False),
      carControl=SimpleNamespace(enabled=True, longActive=True),
      selfdriveState=SimpleNamespace(enabled=True),
      radarState=SimpleNamespace(leadOne=lead),
      modelV2=SimpleNamespace(action=SimpleNamespace(shouldStop=False, desiredAcceleration=0.23)),
    )
    for name, fields in over.items():
      self[name].__dict__.update(fields)
    self.valid = dict.fromkeys(self, True)
    self.alive = dict.fromkeys(self, True)
    self.logMonoTime = dict.fromkeys(self, now - 10_000_000)


def held(**kw):
  values = {'committed': True, 'standstill_committed': True, 'standstill_reason': 'light'}
  values.update(kw)
  return SimpleNamespace(**values)


def planner(**kw):
  values = {'mpc': SimpleNamespace(solution_status=0), 'output_should_stop': False, 'output_a_target': 0.23,
                'force_stop_plan': SimpleNamespace(forcing=False, should_stop=False)}
  values.update(kw)
  return SimpleNamespace(**values)


def run(ticks, scene=lambda tick, now: SM(now), plan=lambda tick: planner(), detector=None, cp=None):
  owner, cp, detector = DepartedLeadRelease(), cp or mazda(), detector or held()
  out = []
  for tick in range(ticks):
    now = DRIVE + 2_000_000_000 + tick * STEP
    out.append(owner.sample(scene(tick, now), cp, plan(tick), detector, now_ns=now, drive_id=DRIVE))
  return out


def test_only_mazda_openpilot_long():
  assert isinstance(departed_owner_for(mazda()), DepartedLeadRelease)
  assert departed_owner_for(mazda(brand='ford')) is None
  assert departed_owner_for(mazda(openpilotLongitudinalControl=False)) is None
  assert departed_owner_for(mazda(passive=True)) is None


def test_goes_after_the_dwell():
  out = run(10)
  first = out.index(True)
  assert not any(out[:first]) and all(out[first:])
  assert first * STEP == DEPARTED_DWELL_NS


def test_drive_0000003a_departure_releases():
  # 1223.0-1224.0 s: lead 7.2 -> 10 m at 1.5 -> 3.3 m/s, model 0.12-0.29, planner (replayed) 0.16-0.30, no stop.
  leads = [(7.2, 1.48, 1.08), (7.5, 1.8, 1.2), (8.0, 2.27, 1.37), (8.6, 2.6, 1.4), (9.2, 3.0, 1.45), (10.0, 3.34, 1.49)]
  out = run(len(leads) * 2, scene=lambda tick, now: SM(now, lead=dict(zip(('dRel', 'vLead', 'aLeadK'), leads[tick // 2], strict=True)),
                                                       modelV2={'action': SimpleNamespace(shouldStop=False, desiredAcceleration=0.12 + .015 * tick)}),
            plan=lambda tick: planner(output_a_target=0.16 + 0.01 * tick))
  assert any(out)


def test_a_single_noisy_frame_does_not_restart_the_dwell():
  # the lead track blinks for one frame mid-dwell
  out = run(10, scene=lambda tick, now: SM(now, lead={'present': tick != 3}))
  assert out.index(True) * STEP == DEPARTED_DWELL_NS  # the dwell kept counting through it
  # and a blink on the release frame itself is no go
  assert run(10, scene=lambda tick, now: SM(now, lead={'present': tick != 6}))[6] is False


def test_a_lasting_failure_restarts_the_dwell():
  bad = range(2, 2 + DEPARTED_GLITCH_NS // STEP + 1)
  out = run(20, scene=lambda tick, now: SM(now, lead={'vLead': 0. if tick in bad else 2.3}))
  assert out.index(True) == bad[-1] + 1 + DEPARTED_DWELL_NS // STEP


@pytest.mark.parametrize('case', ['model-stop', 'model-no-go', 'planner-stop', 'planner-coast', 'lead-stopped', 'lead-braking',
                                  'lead-other-lane', 'no-lead', 'lead-far', 'mpc-failed'])
def test_no_go_without_all_three_agreeing(case):
  scene = {
    'model-stop': {'modelV2': {'action': SimpleNamespace(shouldStop=True, desiredAcceleration=0.3)}},
    'model-no-go': {'modelV2': {'action': SimpleNamespace(shouldStop=False, desiredAcceleration=0.0)}},
    'lead-stopped': {'lead': {'vLead': 0.2}},
    'lead-braking': {'lead': {'aLeadK': -1.}},
    'lead-other-lane': {'lead': {'yRel': 2.5}},
    'no-lead': {'lead': {'present': False}},
    'lead-far': {'lead': {'dRel': 45.}},
  }.get(case, {})
  plan = {
    'planner-stop': {'output_should_stop': True},
    'planner-coast': {'output_a_target': 0.05},
    'mpc-failed': {'mpc': SimpleNamespace(solution_status=1)},
  }.get(case, {})
  assert not any(run(20, scene=lambda tick, now: SM(now, **scene), plan=lambda tick: planner(**plan)))


@pytest.mark.parametrize('case', ['gas', 'brake', 'disengaged', 'moving', 'park', 'sign', 'not-held', 'forced-stop', 'stale',
                                  'can-invalid'])
def test_hard_vetoes(case):
  scene = {
    'gas': {'carState': {'gasPressed': True}},
    'brake': {'carState': {'brakePressed': True}},
    'disengaged': {'carControl': {'longActive': False}},
    'moving': {'carState': {'standstill': False}},
    'park': {'carState': {'gearShifter': structs.CarState.GearShifter.park}},
    'can-invalid': {'carState': {'canValid': False}},
  }.get(case, {})
  detector = held(standstill_reason='sign') if case == 'sign' else held(standstill_committed=False) if case == 'not-held' else held()
  plan = planner(force_stop_plan=SimpleNamespace(forcing=True, should_stop=True)) if case == 'forced-stop' else planner()

  def make(tick, now):
    sm = SM(now, **scene)
    if case == 'stale':
      sm.logMonoTime['radarState'] = now - 200_000_000
    return sm
  assert not any(run(20, scene=make, plan=lambda tick: plan, detector=detector))


def test_a_veto_mid_dwell_restarts_it():
  out = run(20, scene=lambda tick, now: SM(now, carState={'brakePressed': tick == 4}))
  assert out.index(True) == 5 + DEPARTED_DWELL_NS // STEP


class Detector(SimpleNamespace):
  def reset(self):
    self.committed = self.standstill_committed = False

  def _reset_light(self):
    self.light_reset = True


def hold_frames(ticks, brand='mazda', plan=planner, scene=lambda tick, now: SM(now)):
  """The planner's CEM standstill hold, frame by frame: what plannerd publishes (should_stop, a_target)."""
  from openpilot.selfdrive.controls.plannerd import apply_conditional_stop_hold
  cp = mazda(brand=brand, passive=False)
  detector = Detector(committed=True, standstill_committed=True, standstill_reason='light', commit_distance_m=3.,
                      commit_clear_since_s=None)
  ready = SimpleNamespace(status='ready', safe_mode=False)
  host = SimpleNamespace(mode=SimpleNamespace(drive_id=DRIVE, projector=SimpleNamespace(stop_detector=detector)),
                         settings=SimpleNamespace(current=None, verdict=lambda *a, **k: ready),
                         _fresh_service=lambda *a: True,
                         stopped_lead_release=SimpleNamespace(sample=lambda *a, **k: False, reset=lambda: None))
  out = []
  for tick in range(ticks):
    now = DRIVE + 2_000_000_000 + tick * STEP
    sm = scene(tick, now)
    sm['modelV2'].timestampEof = now - 20_000_000
    sm['radarState'].leadTwo = SimpleNamespace(present=False)
    sm.logMonoTime['modelV2'] = now - 10_000_000
    sm.recv_time = {'modelV2': (now - 10_000_000) / 1e9}
    sm.all_checks = lambda *a: True
    p = plan()
    p.force_stop_plan.resume_override = False
    apply_conditional_stop_hold(host, p, sm, cp, now, DRIVE, now_boot_ns=now)
    out.append((p.output_should_stop, round(p.output_a_target, 2)))
  return out, detector


def test_planner_hold_ends_and_the_plan_goes():
  out, detector = hold_frames(12)
  dwell = DEPARTED_DWELL_NS // STEP
  assert all(frame == (True, 0.) for frame in out[:dwell])  # STOP while the dwell runs
  assert out[dwell] == (False, 0.23)  # then the planner's own go is published, untouched
  assert all(frame == (False, 0.23) for frame in out[dwell:])
  assert not detector.committed and not detector.standstill_committed and detector.light_reset


def test_planner_hold_stays_for_other_brands_and_red_lights():
  out, detector = hold_frames(12, brand='hyundai')
  assert all(frame == (True, 0.) for frame in out) and detector.standstill_committed
  out, detector = hold_frames(12, scene=lambda tick, now: SM(now, modelV2={'action': SimpleNamespace(shouldStop=True,
                                                                                                       desiredAcceleration=0.)}))
  assert all(frame == (True, 0.) for frame in out) and detector.standstill_committed
