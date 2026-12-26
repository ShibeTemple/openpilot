"""CX-30: cruise-off may reach selfdrived and Card through Panda before the parsed cruise state."""
from contextlib import ExitStack
from dataclasses import replace

import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR
from openpilot.cereal import log, messaging
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.starpilot.aol.intent import read_settings
from openpilot.starpilot.aol.runtime import current_native
from openpilot.starpilot.aol.tests import test_ioniq_availability as fixture
from openpilot.starpilot.aol.transport_pause import TransportPauseFeedback
from openpilot.starpilot.aol.wire import encode_safety
from openpilot.starpilot.car.mazda.aol import early_native_long_withdrawal_supported

BASE = 10_000_000_000
EventName = log.OnroadEvent.EventName


def params(identity=CAR.MAZDA_CX_30):
  return CarInterface.get_params(identity, gen_empty_fingerprint(), [], True, False, False)


def setup_callers(cleanup):
  cleanup.enter_context(OpenpilotPrefix())
  case = fixture.IoniqAvailabilityTests(methodName='runTest')
  cleanup.callback(case.doCleanups)
  sd, _, drive = case._authority_callers(True, cp=params(), genuine_events=True)
  sd.aol_settings = read_settings(sd.params)
  return sd, drive


def car_state(*, cruise=True, cancel=None, brake=False, steering=False):
  state = fixture.car_state(brake=brake)
  state.vEgoRaw = state.vEgo
  state.cruiseState.available, state.cruiseState.enabled = True, cruise
  state.steeringPressed = steering
  if cancel is not None:
    state.buttonEvents = [{'type': 'cancel', 'pressed': cancel}]
  return state


def wire(sd, now, *, requested_long, long_allowed, controls, lateral=True, **slot):
  prior = current_native(sd.sm, sd.CP, now_ns=int(sd.sm.logMonoTime['aolSafetyWire']), axis_session_id=sd.aol_session_id)
  assert prior is not None
  native = replace(prior, observedMonoTime=now, validUntilMonoTime=now + 200_000_000,
                   requestedLateral=True, lateralAllowed=lateral,
                   requestedLongitudinal=requested_long, longitudinalAllowed=long_allowed, sourcePandaStatesMonoTime=now,
                   pandaInventory=tuple(replace(p, controlsAllowed=controls, **slot) for p in prior.pandaInventory))
  message = messaging.new_message('aolSafetyWire', 0, valid=True, logMonoTime=now)
  message.aolSafetyWire = encode_safety(native)
  return message


def panda_states(cp, now, controls):
  message = messaging.new_message('pandaStates', 1, valid=True, logMonoTime=now)
  panda, config = message.pandaStates[0], cp.safetyConfigs[0]
  panda.safetyModel, panda.safetyParam = config.safetyModel, config.safetyParam
  panda.alternativeExperience, panda.controlsAllowed = cp.alternativeExperience, controls
  return message.as_reader()


@pytest.mark.parametrize('brake', [False, True])
@pytest.mark.parametrize('button', [False, True])
@pytest.mark.parametrize('steering', [False, True])
@pytest.mark.parametrize('order', ['host_first', 'permission_first', 'permission_between_reads', 'health_first'])
def test_cruise_off_keeps_lateral_without_mismatch(order, steering, button, brake):
  # Panda publishes at ticks 10, 20 and 30. The parsed cruise-off arrives at off_at.
  off_at = 13 if order == 'host_first' else 11
  with ExitStack() as cleanup:
    sd, drive = setup_callers(cleanup)
    card = TransportPauseFeedback(sd.CP)
    sm = messaging.SubMaster(['aolAxisState', 'onroadEvents', 'aolSafetyWire', 'pandaStates'])
    native, controls = None, True
    for tick in range(34):
      now = BASE + tick * 10_000_000
      cancel = {off_at: True, off_at + 8: False}.get(tick) if button else None
      state = car_state(cruise=tick < off_at, cancel=cancel, brake=brake and off_at <= tick < off_at + 12, steering=steering)
      native_due, health_due = tick == 1 or tick % 10 == 0, tick == 1 or tick % 10 == 0
      if tick == 10:
        denied = order in ('permission_first', 'permission_between_reads')
        controls = order in ('host_first', 'permission_between_reads')
        if order == 'health_first':
          native_due = False
        else:
          native = wire(sd, now, requested_long=True, long_allowed=not denied, controls=controls)
      elif tick == 11 and order == 'health_first':
        native_due = True
        native = wire(sd, now, requested_long=True, long_allowed=False, controls=False)
      elif tick in (20, 30):
        controls = False
        native = wire(sd, now, requested_long=False, long_allowed=False, controls=False)

      # Card evaluates this frame with selfdrived's previous output, then selfdrived runs.
      if tick > 0:
        messages = [sd.pm.messages['aolAxisState'], sd.pm.messages['onroadEvents']]
        if native_due:
          current = native if native is not None else wire(sd, now, requested_long=True, long_allowed=True, controls=True)
          messages.append(current.as_reader())
        if health_due:
          messages.append(panda_states(sd.CP, now, controls))
        sm.update_msgs(now / 1e9, messages)
        assert not card.observe(sm, sd.CP, state, now, latched=True, intent_producer_session='authority-card'), tick
      axis, host, command = drive(tick, observed_state=state, steering=steering, panda_controls_allowed=controls,
                                  safety_message=native)
      assert EventName.controlsMismatch not in sd.events.names, tick
      assert not sd.aol_authority_lost
      assert axis.lateralActive and command.latActive, tick
      if tick < 10:
        assert host.enabled and axis.longitudinalActive and command.longActive
      if tick >= off_at:
        assert not host.enabled and not axis.longitudinalActive and not command.longActive
      elif tick >= 10 and order.startswith('permission'):
        # Longitudinal is withdrawn as soon as Panda denies it.
        assert not axis.longitudinalActive and not command.longActive


@pytest.mark.parametrize('steering', [False, True])
@pytest.mark.parametrize('fault', ['rx', 'heartbeat', 'hardware_fault', 'inventory'])
def test_real_faults_remain_immediate(fault, steering):
  slot = {'rx': {'safetyRxChecksInvalid': True}, 'heartbeat': {'heartbeatLost': True},
          'hardware_fault': {'faults': 1}, 'inventory': {'safetyParam': 0}}.get(fault, {})
  with ExitStack() as cleanup:
    sd, drive = setup_callers(cleanup)
    for tick in range(10):
      axis, _, command = drive(tick, observed_state=car_state(steering=steering), steering=steering)
      assert axis.lateralActive and command.longActive
    native = wire(sd, BASE + 100_000_000, requested_long=True, long_allowed=False, controls=False, lateral=False, **slot)
    axis, host, command = drive(10, observed_state=car_state(steering=steering), steering=steering,
                                panda_controls_allowed=False, safety_message=native)
    assert EventName.controlsMismatch in sd.events.names
    assert not host.enabled and not axis.lateralActive and not axis.longitudinalActive
    assert not command.latActive and not command.longActive


def deny_both(sd, drive, *, steering, controls=False):
  for tick in range(10):
    axis, _, command = drive(tick, observed_state=car_state(steering=steering), steering=steering)
    assert axis.lateralActive and command.latActive and command.longActive
  return wire(sd, BASE + 100_000_000, requested_long=True, long_allowed=False, controls=controls, lateral=False)


@pytest.mark.parametrize('controls', [False, True])
@pytest.mark.parametrize('steering', [False, True])
@pytest.mark.parametrize('latched', [False, True])
@pytest.mark.parametrize('lag', [1, 2, 4])
def test_main_off_before_parsed_state_is_not_a_mismatch(lag, latched, steering, controls):
  with ExitStack() as cleanup:
    sd, drive = setup_callers(cleanup)
    native = deny_both(sd, drive, steering=steering, controls=controls)
    for tick in range(10, 20):
      main = tick < 10 + lag
      state = car_state(cruise=main, steering=steering)
      state.cruiseState.available = main
      axis, host, command = drive(tick, observed_state=state, steering=steering, latched=latched and main,
                                  panda_controls_allowed=False, safety_message=native)
      assert EventName.controlsMismatch not in sd.events.names, tick
      assert not sd.aol_authority_lost
      # Only the alert waits. Neither axis is commanded after Panda's denial.
      assert not axis.lateralActive and not axis.longitudinalActive
      assert not command.latActive and not command.longActive
      assert main or not host.enabled


@pytest.mark.parametrize('steering', [False, True])
def test_unexplained_denial_of_both_axes_is_reported_within_50ms(steering):
  with ExitStack() as cleanup:
    sd, drive = setup_callers(cleanup)
    native = deny_both(sd, drive, steering=steering)
    for tick in range(10, 16):
      axis, host, command = drive(tick, observed_state=car_state(steering=steering), steering=steering,
                                  panda_controls_allowed=False, safety_message=native)
      assert not axis.lateralActive and not axis.longitudinalActive
      assert not command.latActive and not command.longActive
      assert (EventName.controlsMismatch in sd.events.names) == (tick == 15), tick
    assert sd.aol_authority_lost and not host.enabled


@pytest.mark.parametrize('fault', ['rx', 'heartbeat', 'eps', 'can'])
def test_fault_during_main_off_wait_is_reported_immediately(fault):
  with ExitStack() as cleanup:
    sd, drive = setup_callers(cleanup)
    native = deny_both(sd, drive, steering=False)
    drive(10, observed_state=car_state(), panda_controls_allowed=False, safety_message=native)
    assert EventName.controlsMismatch not in sd.events.names
    state = car_state()
    if fault in ('rx', 'heartbeat'):
      slot = {'rx': 'safetyRxChecksInvalid', 'heartbeat': 'heartbeatLost'}[fault]
      native = wire(sd, BASE + 110_000_000, requested_long=True, long_allowed=False, controls=False, lateral=False, **{slot: True})
    elif fault == 'eps':
      state.steerFaultPermanent = True
    else:
      state.canTimeout = True
    _, host, command = drive(11, observed_state=state, panda_controls_allowed=False, safety_message=native)
    assert EventName.controlsMismatch in sd.events.names
    assert not host.enabled and not command.latActive and not command.longActive


def test_lateral_only_denial_is_not_deferred():
  with ExitStack() as cleanup:
    sd, drive = setup_callers(cleanup)
    deny_both(sd, drive, steering=False)
    native = wire(sd, BASE + 100_000_000, requested_long=True, long_allowed=True, controls=True, lateral=False)
    drive(10, observed_state=car_state(), safety_message=native)
    assert EventName.controlsMismatch in sd.events.names


def test_persistent_denial_keeps_mismatch_counter():
  with ExitStack() as cleanup:
    sd, drive = setup_callers(cleanup)
    for tick in range(10):
      drive(tick, observed_state=car_state())
    for tick in range(10, 230):
      # The car keeps reporting cruise on while Panda denies controls.
      axis, _, command = drive(tick, observed_state=car_state(), native_request_lat=True, native_request_long=True,
                               long_allowed=False, panda_controls_allowed=False)
      assert not axis.longitudinalActive and not command.longActive
      if EventName.controlsMismatch in sd.events.names:
        break
    assert sd.mismatch_counter >= 200
    assert EventName.controlsMismatch in sd.events.names


def test_only_cx30_is_admitted():
  cp = params()
  cp.alternativeExperience = 32
  assert early_native_long_withdrawal_supported(cp)
  cp.alternativeExperience = 0
  assert not early_native_long_withdrawal_supported(cp)
  for identity in (CAR.MAZDA_3_2019, CAR.MAZDA_CX_50, CAR.MAZDA_CX_30_2023, CAR.MAZDA_CX5):
    other = params(identity)
    other.alternativeExperience = 32
    assert not early_native_long_withdrawal_supported(other)
