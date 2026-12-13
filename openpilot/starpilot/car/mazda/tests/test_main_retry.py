"""MAIN on is a level (as in mazda-frogpilot): a MAIN edge that was dropped is offered again while MAIN stays on."""
import pytest
from opendbc.car import structs
from openpilot.starpilot.aol.intent import AOL_TOGGLE, AolSettings
from openpilot.starpilot.car.mazda.stock_intent import MazdaStockCardIntent, MAIN_EDGE_HOLD_NS, MAIN_RETRY_AFTER_REJECTION_NS, MAIN_RETRY_NS
from openpilot.starpilot.car.mazda.tests.test_first_main_edge import FRAME, NOW, PRODUCER, booted_with_main_off, cx30, peers

GearShifter = structs.CarState.GearShifter


def step(intent, cp, now, available, fault_active, *, gear=GearShifter.drive, cancel=None, rejection_ns=0, enabled=False):
  cs = structs.CarState(canValid=True, canTimeout=False, vEgo=10.0, gearShifter=gear)
  cs.cruiseState.available = available
  cs.cruiseState.enabled = enabled
  if cancel is not None:
    cs.buttonEvents = [structs.CarState.ButtonEvent(type=structs.CarState.ButtonEvent.Type.cancel, pressed=cancel)]
  cs = cs.as_reader()
  sm, native = peers(cp, now)
  intent.observe_startup_readiness(sm, cs, native=native, panda_ready=True, now_ns=now, producer=PRODUCER)
  intent.update(cs, fault_active=fault_active, now_ns=now, native_rejection_ns=rejection_ns)
  return intent.allowed_latch


def missed_edge(cp, intent, **kw):
  """MAIN comes on while the MAIN-off fault outlasts the held edge: the original one-shot arm is lost."""
  now = NOW
  step(intent, cp, now, True, True, **kw)
  while now <= NOW + MAIN_EDGE_HOLD_NS + 5 * FRAME:
    now += FRAME
    assert not step(intent, cp, now, True, True, **kw)
  return now


def run_until(intent, cp, start, end, **kw):
  now, armed_at = start, None
  while now < end:
    now += FRAME
    if step(intent, cp, now, True, False, **kw) and armed_at is None:
      armed_at = now
  return now, armed_at


def test_a_dropped_main_edge_arms_on_the_next_offer():
  cp = cx30()
  intent = booted_with_main_off(cp)
  now = missed_edge(cp, intent)
  now, armed_at = run_until(intent, cp, now, NOW + 3 * MAIN_RETRY_NS)
  assert armed_at is not None and armed_at <= NOW + 2 * MAIN_RETRY_NS + 3 * FRAME
  assert intent.allowed_latch  # and it stays on: an offer never toggles an armed AOL off


def test_armed_aol_is_never_toggled_off_by_an_offer():
  cp = cx30()
  intent = MazdaStockCardIntent(cp, AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)))
  for tick in range(5, 0, -1):
    step(intent, cp, NOW - tick * FRAME, False, False)
  assert step(intent, cp, NOW, True, False)  # a clean edge arms at once
  now, _ = run_until(intent, cp, NOW, NOW + 5 * MAIN_RETRY_NS)
  assert intent.allowed_latch and not intent.pause_lateral


def test_a_mapped_cancel_keeps_it_off_until_main_cycles():
  cp = cx30()
  intent = MazdaStockCardIntent(cp, AolSettings(True, 0., 0, 0, (0, 0, 0), (AOL_TOGGLE, 0, 0)))
  for tick in range(5, 0, -1):
    step(intent, cp, NOW - tick * FRAME, False, False)
  assert step(intent, cp, NOW, True, False)
  step(intent, cp, NOW + FRAME, True, False, cancel=True)
  assert not step(intent, cp, NOW + 2 * FRAME, True, False, cancel=False)  # a tap: AOL off by the driver
  now, armed_at = run_until(intent, cp, NOW + 2 * FRAME, NOW + 5 * MAIN_RETRY_NS)
  assert armed_at is None
  step(intent, cp, now + FRAME, False, False)  # MRCC off and on again: a new session
  now, armed_at = run_until(intent, cp, now + FRAME, now + 3 * MAIN_RETRY_NS)
  assert armed_at is not None


def test_an_unmapped_cancel_does_not_stop_it():
  cp = cx30()
  intent = booted_with_main_off(cp)
  now = missed_edge(cp, intent)
  step(intent, cp, now + FRAME, True, False, cancel=True)
  step(intent, cp, now + 2 * FRAME, True, False, cancel=False)
  _, armed_at = run_until(intent, cp, now + 2 * FRAME, NOW + 3 * MAIN_RETRY_NS)
  assert armed_at is not None


@pytest.mark.parametrize("gear", [GearShifter.park, GearShifter.reverse, GearShifter.neutral])
def test_not_offered_outside_drive_then_arms_in_drive(gear):
  cp = cx30()
  intent = booted_with_main_off(cp)
  now = missed_edge(cp, intent, gear=gear)
  now, armed_at = run_until(intent, cp, now, NOW + 4 * MAIN_RETRY_NS, gear=gear)
  assert armed_at is None
  _, armed_at = run_until(intent, cp, now, now + 2 * MAIN_RETRY_NS)
  assert armed_at is not None


def test_not_offered_while_cruise_is_engaged():
  cp = cx30()
  intent = booted_with_main_off(cp)
  now = missed_edge(cp, intent)
  pulses = 0
  for _ in range(int(3 * MAIN_RETRY_NS / FRAME)):
    now += FRAME
    step(intent, cp, now, True, False, enabled=True)
    pulses += intent.main_pulse
  assert pulses == 0


def test_a_panda_refusal_backs_off():
  cp = cx30()
  intent = booted_with_main_off(cp)
  now = missed_edge(cp, intent)
  step(intent, cp, now + FRAME, True, False, rejection_ns=now)
  assert intent.main_retry_ns >= now + FRAME + MAIN_RETRY_AFTER_REJECTION_NS
