"""CX-30 (GEN2): the ACC message openpilot sends is accepted by the panda in every gas/brake mode.

The panda never forwards the radar's own ACC message and drops one from openpilot that is out of range or sent without
longitudinal permission, so a refused message leaves the car with none. The radar's message cannot be passed on as it
is: it reads 4000 while MRCC is not engaged, and can ask for more than the panda allows.
"""
from types import SimpleNamespace

import pytest

from opendbc.can import CANParser
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.mazda import bradley
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_mazda_gen2_aol import ENGAGED, GAS_OVERRIDE, OFF, READY
from opendbc.safety.tests import test_mazda_gen2_aol as panda_tests

LongCtrlState = structs.CarControl.Actuators.LongControlState
MODES = {"blended": {}, "openpilot": {}, "openpilot 1.0": {bradley.OPENPILOT_10: True}, "MRCC": {bradley.MRCC_ONLY: True},
         "MRCC S&G": {bradley.MRCC_SNG: True}}
# cruise state, radar accel / enabled / hold / resume, standstill, what MRCC modes must send (accel, hold, resume)
CASES = {
  "cruise off": (OFF, 4000, 0, 0, 0, False, (2000, 0, 0)),
  "cruise ready": (READY, 4000, 0, 0, 0, False, (2000, 0, 0)),
  "cruising": (ENGAGED, 2100, 1, 0, 0, False, (2100, 0, 0)),
  "hard radar brake": (ENGAGED, 1200, 1, 0, 0, False, (1300, 0, 0)),
  "strong radar gas": (ENGAGED, 2600, 1, 0, 0, False, (2400, 0, 0)),
  "marker while engaged": (ENGAGED, 4000, 1, 0, 0, False, (2000, 0, 0)),
  "radar holds a stop": (ENGAGED, 1900, 1, 1, 0, True, (1900, 1, 0)),
  "radar resumes": (ENGAGED, 2100, 1, 0, 1, True, (2100, 0, 1)),
  "driver on the gas": (GAS_OVERRIDE, 2100, 1, 0, 0, False, (2000, 0, 0)),
  "driver brakes": (READY, 1900, 1, 1, 0, False, (2000, 0, 0)),
}
CACHES = (bradley._openpilot10_selected, bradley._mrcc_sng_enabled, bradley._mrcc_only_enabled, bradley._selected_tune,
          bradley._frogpilot_pipeline_selected, bradley._blended_frogpilot_stop_default)


@pytest.fixture(autouse=True)
def fresh_settings(monkeypatch):
  for cached in CACHES:
    cached.cache_clear()
  yield
  monkeypatch.undo()
  for cached in CACHES:
    cached.cache_clear()


class Panda:
  def __init__(self, experience, word):
    self.bench = panda_tests.TestMazdaGen2Aol()
    self.bench.configure(experience=experience, word=word)

  def observe(self, state, request, standstill, brake):
    self.bench.warm(request=request & 1)
    for _ in range(3):
      self.bench.frame(state=state, request=request, speed=0 if standstill else 80, gas=state == GAS_OVERRIDE, brake=brake)

  def accepts(self, msg):
    return self.bench.safety.safety_tx_hook(libsafety_py.make_CANPacket(msg[0], msg[2], msg[1]))


def acc_message(msgs):
  (msg,) = [m for m in msgs if m[0] == 0x220]
  parser = CANParser("mazda_2019", [("ACC", 0)], 2)
  parser.update([(1_000_000_000, [msg])])
  values = parser.vl["ACC"]
  return msg, (values["ACCEL_CMD"], values["HOLD"], values["RESUME"])


def car_state(cs, accel, enabled, hold, resume, standstill, gas, brake):
  cs.acc = {"ACCEL_CMD": accel, "ACC_ENABLED": enabled, "HOLD": hold, "RESUME": resume}
  cs.cp = SimpleNamespace(vl={"ACC": dict(cs.acc)})
  cs.out = structs.CarState(vEgo=0. if standstill else 15., standstill=standstill, brakePressed=brake, gasPressed=gas)
  cs.distance_setting, cs.op_crawl = 2, standstill


@pytest.mark.parametrize("experience", [0, 32])  # Always On Lateral off, on
@pytest.mark.parametrize("case", CASES)
@pytest.mark.parametrize("mode", MODES)
def test_panda_accepts_the_acc_message(monkeypatch, mode, case, experience):
  state, accel, enabled, hold, resume, standstill, mrcc_sends = CASES[case]
  monkeypatch.setattr(bradley, "load", lambda: {**bradley.DEFAULTS, **MODES[mode]})
  cp = CarInterface.get_params(CAR.MAZDA_CX_30, gen_empty_fingerprint(), [], False, False, False)
  ci = CarInterface(cp)
  ci.CC.blended_acc, ci.CC.frame = mode == "blended", 1000
  brake = case == "driver brakes"
  car_state(ci.CS, accel, enabled, hold, resume, standstill, state == GAS_OVERRIDE, brake)
  active = state == ENGAGED and cp.openpilotLongitudinalControl
  cc = structs.CarControl(longActive=active, enabled=active)
  cc.actuators.accel = -1. if standstill else .5
  cc.actuators.longControlState = LongCtrlState.off if not active else LongCtrlState.stopping if standstill else LongCtrlState.pid
  panda = Panda(experience, cp.safetyConfigs[0].safetyParam)
  panda.observe(state, (0 if state == OFF else 1) | (2 if active else 0), standstill, brake)

  _, msgs = ci.CC.update(cc.as_reader(), ci.CS, 1_000_000_000)
  msg, sent = acc_message(msgs)
  assert panda.accepts(msg)
  if not active:
    assert sent == (2000, 0, 0)
  elif mode == "MRCC":
    assert sent == mrcc_sends
  elif mode == "MRCC S&G":
    assert sent[0] == mrcc_sends[0]


@pytest.mark.parametrize("case", CASES)
def test_panda_accepts_the_stock_cruise_gestures_message(case):
  state, accel, enabled, hold, resume, standstill, sends = CASES[case]
  cp = CarInterface.get_params(CAR.MAZDA_CX_30, gen_empty_fingerprint(), [], False, False, False)
  ci = CarInterface(cp)
  brake = case == "driver brakes"
  car_state(ci.CS, accel, enabled, hold, resume, standstill, state == GAS_OVERRIDE, brake)
  ci.CS.stock_cruise = True
  panda = Panda(0, cp.safetyConfigs[0].safetyParam)
  panda.observe(state, 0, standstill, brake)
  _, msgs = ci.CC.update(structs.CarControl().as_reader(), ci.CS, 1_000_000_000)
  msg, sent = acc_message(msgs)
  assert panda.accepts(msg) and sent == sends


@pytest.mark.parametrize("experience, offered", [(0, True), (32, False)])
def test_the_gesture_is_not_offered_where_the_panda_would_drop_its_message(monkeypatch, experience, offered):
  monkeypatch.setattr(bradley, "_stock_gesture_enabled", lambda: True)
  monkeypatch.setattr(bradley, "_write_stock_cruise", lambda active: None)
  cp = SimpleNamespace(carFingerprint=CAR.MAZDA_CX_30, openpilotLongitudinalControl=True, alternativeExperience=experience)
  cs = SimpleNamespace()
  for available, cancel in ((False, 0), (True, 0), (True, 1), (True, 0), (True, 1)):
    out = SimpleNamespace(cruiseState=SimpleNamespace(available=available, enabled=False))
    active = bradley.stock_cruise_update(cp, cs, out, cancel, True)
  assert active is offered and out.cruiseState.available is not offered


def test_the_stop_style_is_synced_live_but_never_during_an_engagement(monkeypatch):
  live = {"on": False}
  monkeypatch.setattr(bradley, "load", lambda: dict(bradley.DEFAULTS))
  monkeypatch.setattr(bradley, "blended_frogpilot_stop_enabled", lambda: live["on"])
  ci = CarInterface(CarInterface.get_params(CAR.MAZDA_CX_30, gen_empty_fingerprint(), [], False, False, False))
  ci.CC.blended_acc = True

  def frame(active):
    car_state(ci.CS, 2000, 1, 0, 0, False, False, False)
    ci.CC.update(structs.CarControl(longActive=active).as_reader(), ci.CS, 1_000_000_000)
    return ci.CC.frogpilot_stop, ci.CC.hold_whole_stop
  assert frame(False) == (False, True)
  live["on"] = True
  assert frame(True) == (False, True)
  assert frame(False) == (True, False)
