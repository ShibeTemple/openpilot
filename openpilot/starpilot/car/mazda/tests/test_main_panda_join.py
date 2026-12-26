"""CX-30: MAIN pressed before openpilot may steer. The real card intent and axis decision against the real panda safety."""
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.mazda.values import CAR
from opendbc.safety.tests import test_mazda_gen2_aol as panda_car
from opendbc.safety.tests.test_mazda_gen2_aol import DRIVE, OFF, PARK, READY
from openpilot.starpilot.aol.intent import AolSettings
from openpilot.starpilot.aol.runtime import decide_axes
from openpilot.starpilot.car.mazda.stock_intent import MazdaStockCardIntent
from openpilot.starpilot.car.mazda.tests.test_first_main_edge import FRAME, NOW, PRODUCER, cx30, peers

Gear = structs.CarState.GearShifter


@pytest.mark.parametrize('first_press', [True, False])
@pytest.mark.parametrize('gear, brake', [(PARK, True), (PARK, False), (DRIVE, True), (DRIVE, False)])
@pytest.mark.parametrize('wait_ticks', [0, 25, 50, 500])
@pytest.mark.parametrize('phase', [0, 5])
def test_main_pressed_early_steers_once_driving(first_press, gear, brake, wait_ticks, phase):
  cp = cx30()
  assert cp.carFingerprint == CAR.MAZDA_CX_30
  car = panda_car.TestMazdaGen2Aol()
  car.configure(word=cp.safetyConfigs[0].safetyParam)
  panda = car.safety
  panda.set_aol_test_heartbeat(False)
  intent = MazdaStockCardIntent(cp, AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)))
  native = SimpleNamespace(requestedLateral=False, lateralAllowed=False, requestedLongitudinal=False, longitudinalAllowed=False)
  history = []
  try:
    for tick in range(-40, wait_ticks + 60):
      now, main, waiting = NOW + tick * FRAME, tick >= 0, tick < wait_ticks
      selected, braking = (gear, brake) if waiting else (DRIVE, False)
      car.frame(state=READY if main else OFF, gear=selected, brake=braking, request=None)
      cs = structs.CarState(canValid=True, vEgo=0., standstill=True, brakePressed=braking,
                            gearShifter=Gear.drive if selected == DRIVE else Gear.park)
      cs.cruiseState.available = main
      cs = cs.as_reader()
      sm, status = peers(cp, now, events=(), ack=True, requested=native.requestedLateral)
      intent.observe_startup_readiness(sm, cs, native=status, panda_ready=True, now_ns=now, producer=PRODUCER)
      # Until the first press of a drive is over, card has no healthy reply yet and reports a fault (test_first_main_edge).
      intent.update(cs, fault_active=first_press and tick <= 0, now_ns=now)
      allowed, pause_lateral, pause_longitudinal = intent.output(cs)
      wire = SimpleNamespace(allowedLatch=allowed, pauseLateral=pause_lateral, pauseLongitudinal=pause_longitudinal)
      axis = decide_axes(standard_lateral=False, standard_longitudinal=False, intent=wire, native=native, car_state=cs,
                         initialized=True, model_ready=True, no_entry=False, immediate_disable=False, dm_lockout=False,
                         pause_brake_mps=0.)
      if tick % 10 == phase:  # pandad: request, heartbeat, then read back
        car.time += 100
        panda.set_timer(car.time)
        panda.aol_set_host_request(int(axis.desired_lateral))
        panda.set_aol_test_heartbeat(bool(axis.desired_lateral or intent.allowed_latch))
        native.requestedLateral = bool(panda.aol_get_request_mask() & 1)
        native.lateralAllowed = bool(panda.aol_get_permission_mask() & 1)
        assert not native.lateralAllowed or main and selected == DRIVE
      history.append(axis.lateral_active)
    assert not any(history[:40])
    assert history[-1]
    assert not panda.get_controls_allowed()
  finally:
    car.tearDown()
