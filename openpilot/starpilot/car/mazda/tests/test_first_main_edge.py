"""The CX-30 boots with MAIN off, so the first MAIN-on edge lands on a frame card still reports as faulted.

Steering must still arm for that first press once the fault clears and the axis is acknowledged. Upstream's startup
path (observe_startup_readiness) does it. These tests drive the frame sequence seen on real drives through the intent.
"""

import pytest
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR
from openpilot.cereal import messaging
from openpilot.starpilot.aol.intent import AolSettings
from openpilot.starpilot.aol.tests.test_gm_held_native import Peers
from openpilot.starpilot.aol.wire import PandaSlot, SafetyState, encode_safety
from openpilot.starpilot.car.mazda.stock_intent import MazdaStockCardIntent

NOW = 10_000_000_000
FRAME = 10_000_000
PRODUCER = 'mazda-card'
SESSION = 'mazda-axis'
MAIN_OFF = (('wrongCarMode', 'user'), ('pcmDisable', 'user'))


def cx30():
  cp = CarInterface.get_params(CAR.MAZDA_CX_30, gen_empty_fingerprint(), [], False, False, False)
  cp.alternativeExperience = 32
  return cp


def car_state(available, *, brake=False):
  cs = structs.CarState(canValid=True, canTimeout=False, vEgo=10.0, brakePressed=brake,
                        gearShifter=structs.CarState.GearShifter.drive)
  cs.cruiseState.available = available
  return cs.as_reader()


def peers(cp, now, *, events=MAIN_OFF, ack=False, mode='off', producer=PRODUCER, requested=False):
  """What card holds at a MAIN edge: the MAIN-off axis reply, its events, and a healthy idle panda."""
  cfg = cp.safetyConfigs[0]
  observed = now - 30_000_000
  slot = PandaSlot(0, 'mazda-panda', cfg.safetyModel.raw, cfg.safetyParam, 32, False)
  native = SafetyState(1, True, observed, observed + 200_000_000, cfg.safetyModel.raw, cfg.safetyParam,
                       False, False, requested, False, 'mazda-panda', SESSION,
                       sourcePandaStatesMonoTime=observed, pandaInventory=(slot,))
  wire = messaging.new_message('aolSafetyWire', 0, valid=True, logMonoTime=observed)
  wire.aolSafetyWire = encode_safety(native)
  stamp = now - 5_000_000
  axis = messaging.new_message('aolAxisState', valid=True, logMonoTime=stamp)
  a = axis.aolAxisState
  a.sessionId = a.faultSessionId = SESSION
  a.sequence, a.qualified, a.faultReason, a.mode = 7, True, 'none', mode
  a.observedMonoTime, a.sourceCarStateMonoTime, a.validUntilMonoTime = stamp, now - 10_000_000, stamp + 30_000_000
  a.intentProducerSessionId, a.intentIntegrityEpoch = producer, 1
  a.faultEventMonoTime = now - 50_000_000
  a.nativeAcknowledged = ack
  panda = messaging.new_message('pandaStates', 1, valid=True, logMonoTime=observed)
  panda.pandaStates[0].safetyModel, panda.pandaStates[0].safetyParam = cfg.safetyModel, cfg.safetyParam
  panda.pandaStates[0].alternativeExperience = 32
  onroad = messaging.new_message('onroadEvents', len(events), valid=True, logMonoTime=now - 50_000_000)
  for event, (name, kind) in zip(onroad.onroadEvents, events, strict=True):
    event.name = name
    event.userDisable, event.softDisable, event.immediateDisable = kind == 'user', kind == 'soft', kind == 'immediate'
  return Peers([wire.as_reader(), axis.as_reader(), panda.as_reader(), onroad.as_reader()]), native


def frame(intent, cp, now, available, fault_active, **kwargs):
  brake = kwargs.pop('brake', False)
  cs = car_state(available, brake=brake)
  sm, native = peers(cp, now, **kwargs)
  intent.observe_startup_readiness(sm, cs, native=native, panda_ready=True, now_ns=now, producer=PRODUCER)
  intent.update(cs, fault_active=fault_active, now_ns=now)
  return intent.allowed_latch


def booted_with_main_off(cp):
  intent = MazdaStockCardIntent(cp, AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)))
  # Transport feedback has no baseline yet, so every MAIN-off frame before the first edge is faulted.
  for tick in range(5, 0, -1):
    assert not frame(intent, cp, NOW - tick * FRAME, False, True)
  return intent


def test_first_main_edge_arms_once_the_fault_clears_and_the_axis_is_acknowledged():
  cp = cx30()
  intent = booted_with_main_off(cp)
  assert not frame(intent, cp, NOW, True, True)  # the edge frame itself: still the MAIN-off reply
  assert not frame(intent, cp, NOW + FRAME, True, False)
  # MAIN-off events may linger in the next axis replies; nothing arms before an acknowledged one
  latched = [frame(intent, cp, NOW + tick * FRAME, True, False, ack=True, events=()) for tick in range(2, 8)]
  assert latched[-1] and not latched[0]


def test_main_edge_on_a_clean_frame_still_arms_on_that_frame():
  cp = cx30()
  intent = MazdaStockCardIntent(cp, AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)))
  for tick in range(5, 0, -1):
    frame(intent, cp, NOW - tick * FRAME, False, None)
  assert frame(intent, cp, NOW, True, None)


@pytest.mark.parametrize('bad', ['immediate', 'soft', 'no_ack', 'producer', 'native_request', 'brake', 'main_off'])
def test_first_main_edge_never_arms_without_a_healthy_acknowledged_axis(bad):
  cp = cx30()
  intent = booted_with_main_off(cp)
  kwargs = {'ack': True, 'events': ()} | {
    'immediate': {'events': (('controlsMismatch', 'immediate'),)},
    'soft': {'events': (('commIssue', 'soft'),)},
    'no_ack': {'ack': False},
    'producer': {'producer': 'other-card'},
    'native_request': {'requested': True},
    'brake': {'brake': True},
    'main_off': {},
  }[bad]
  assert not frame(intent, cp, NOW, True, True)
  for tick in range(1, 12):
    assert not frame(intent, cp, NOW + tick * FRAME, bad != 'main_off', False, **kwargs)
