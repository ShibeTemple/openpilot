"""Bradley's menu: stock MRCC by gesture (MRCC button, then Cancel twice) and the car's distance bars."""
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.mazda import bradley
from opendbc.car.mazda.bradley import STOCK_GESTURE_WINDOW_S, StockCruiseGesture, personality_for_distance
from opendbc.car.mazda.tests.test_gen2_crawl_zone import Drive, op

LongCtrlState = structs.CarControl.Actuators.LongControlState
FRAMES_PER_S = 100


def run(g, frames, available=True, enabled=False, cancel=False, healthy=True):
  for _ in range(frames):
    active = g.update(available, enabled, cancel, healthy)
  return active


def tap(g):
  run(g, 10, cancel=True)
  return run(g, 10)


def mrcc_on(g):
  run(g, 5, available=False)
  return run(g, 1)


def test_mrcc_then_cancel_twice_turns_stock_on_until_mrcc_goes_off():
  g = StockCruiseGesture()
  mrcc_on(g)
  assert not tap(g)
  assert tap(g)
  assert run(g, 3000, enabled=True)  # set a speed and drive: still stock
  assert not run(g, 1, available=False)  # MRCC button: off
  mrcc_on(g)
  assert not run(g, 1000, enabled=True)  # the next time is openpilot's


def test_taps_too_late_or_after_setting_a_speed_do_nothing():
  g = StockCruiseGesture()
  mrcc_on(g)
  run(g, round(STOCK_GESTURE_WINDOW_S * FRAMES_PER_S))
  tap(g)
  assert not tap(g)
  g = StockCruiseGesture()
  mrcc_on(g)
  run(g, 5, enabled=True)
  tap(g)
  assert not tap(g)


def test_cancel_taps_mid_drive_never_start_it():
  g = StockCruiseGesture()
  run(g, 10)  # cruise was already on when the comma started: no MRCC press seen
  for _ in range(5):
    assert not tap(g)


def test_a_can_glitch_neither_ends_nor_starts_it():
  g = StockCruiseGesture()
  mrcc_on(g)
  tap(g)
  tap(g)
  assert run(g, 20, available=False, healthy=False)
  assert run(g, 10)


def test_held_cancel_counts_once():
  g = StockCruiseGesture()
  mrcc_on(g)
  assert not run(g, 150, cancel=True)
  assert not run(g, 5)


@pytest.mark.parametrize("setting, personality", [(4, 0), (3, 1), (2, 2), (1, 2), (0, None), (7, None), (None, None)])
def test_distance_bars_map_to_personalities(setting, personality):
  assert personality_for_distance(setting) == personality


def _cs(stock_cruise, accel_cmd, hold=1, resume=0, standstill=False):
  return SimpleNamespace(
    out=SimpleNamespace(vEgo=0. if standstill else 10., standstill=standstill, steeringTorque=0., steeringPressed=False,
                        gasPressed=False, brakePressed=False),
    lkas_allowed_speed=True, acc={"ACCEL_CMD": accel_cmd, "ACC_ENABLED": 1, "RESUME": resume, "HOLD": hold},
    op_crawl=standstill, distance_setting=3, cam_lkas=0, stock_cruise=stock_cruise,
    openpilot_lead_status=True, openpilot_lead_d_rel=5., openpilot_lead_v_rel=-3., openpilot_experimental_mode=False)


@pytest.fixture
def sent(monkeypatch):
  from opendbc.car.mazda import interceptor_can as mazdacan
  msgs = []
  real = mazdacan.create_acc_cmd

  def record(packer, values, hold, resume):
    msgs.append((values["ACCEL_CMD"], bool(hold), bool(resume)))
    return real(packer, values, hold, resume)
  monkeypatch.setattr(mazdacan, "create_acc_cmd", record)
  return msgs


@pytest.mark.parametrize("standstill, hold, resume", [(False, 0, 0), (True, 1, 0), (True, 0, 1)])
def test_stock_mode_sends_the_radars_message_untouched(sent, standstill, hold, resume):
  d = Drive()
  stock = op(0.3)
  for _ in range(400):  # openpilot asks to brake hard for a close, closing lead; MRCC wants gentle gas
    CC = structs.CarControl(longActive=True)
    CC.actuators.accel = -2.0
    CC.actuators.longControlState = LongCtrlState.stopping if standstill else LongCtrlState.pid
    actuators, _ = d.cc.update(CC.as_reader(), _cs(True, stock, hold, resume, standstill), 0)
  assert sent and all(m == (stock, bool(hold), bool(resume)) for m in sent)
  assert actuators.accel == pytest.approx(0.3, abs=1e-3)
  assert d.cc.blend_coeff == 0.


def test_without_the_gesture_openpilot_still_brakes(sent):
  d = Drive()
  for _ in range(400):
    CC = structs.CarControl(longActive=True)
    CC.actuators.accel = -2.0
    CC.actuators.longControlState = LongCtrlState.pid
    d.cc.update(CC.as_reader(), _cs(False, op(0.3)), 0)
  assert sent[-1][0] < op(-1.0)


def test_carstate_hook_needs_the_cx30_openpilot_long_and_the_toggle(monkeypatch):
  monkeypatch.setattr(bradley, "_stock_gesture_enabled", lambda: True)
  monkeypatch.setattr(bradley, "_write_stock_cruise", lambda active: None)
  cp = SimpleNamespace(carFingerprint=bradley.CAR.MAZDA_CX_30, openpilotLongitudinalControl=True)
  cs = SimpleNamespace()

  def frame(available, cancel, enabled=False):
    out = SimpleNamespace(cruiseState=SimpleNamespace(available=available, enabled=enabled))
    return bradley.stock_cruise_update(cp, cs, out, cancel, True)
  frame(False, 0)
  for cancel in (0, 1, 0, 1):
    active = frame(True, cancel)
  assert active
  cp.openpilotLongitudinalControl = False
  assert not frame(True, 0)


def test_stock_mode_hides_cruise_from_openpilot(monkeypatch):
  # openpilot sees cruise off, so it neither engages nor arms always-on lateral; the gesture still reads the real state
  monkeypatch.setattr(bradley, "_stock_gesture_enabled", lambda: True)
  monkeypatch.setattr(bradley, "_write_stock_cruise", lambda active: None)
  cp = SimpleNamespace(carFingerprint=bradley.CAR.MAZDA_CX_30, openpilotLongitudinalControl=True)
  cs = SimpleNamespace()

  def frame(available, cancel, enabled=False):
    out = SimpleNamespace(cruiseState=SimpleNamespace(available=available, enabled=enabled))
    return bradley.stock_cruise_update(cp, cs, out, cancel, True), out
  frame(False, 0)
  _, out = frame(True, 0)
  assert out.cruiseState.available  # ordinary cruise on: untouched
  for cancel in (1, 0, 1, 0):
    active, out = frame(True, cancel)
  assert active and not out.cruiseState.available and not out.cruiseState.enabled
  active, out = frame(True, 0, enabled=True)  # a speed set on MRCC: still the car alone
  assert active and not out.cruiseState.enabled and not out.cruiseState.available
  active, out = frame(False, 0)  # MRCC off: the mode ends
  assert not active


@pytest.fixture
def steering(monkeypatch):
  from opendbc.car.mazda import interceptor_can as mazdacan
  torques = []
  real = mazdacan.create_steering_control

  def record(packer, CP, frame, apply_torque, *a, **k):
    torques.append(apply_torque)
    return real(packer, CP, frame, apply_torque, *a, **k)
  monkeypatch.setattr(mazdacan, "create_steering_control", record)
  return torques


@pytest.mark.parametrize("stock_cruise", [True, False])
def test_stock_mode_sends_no_steering_torque(sent, steering, stock_cruise):
  d = Drive()
  for _ in range(200):  # even if openpilot were somehow steering, stock mode sends none
    CC = structs.CarControl(longActive=True, latActive=True)
    CC.actuators.torque = 0.5
    CC.actuators.longControlState = LongCtrlState.pid
    actuators, _ = d.cc.update(CC.as_reader(), _cs(stock_cruise, op(0.3)), 0)
  if stock_cruise:
    assert steering and all(t == 0 for t in steering) and actuators.torque == 0
  else:
    assert max(steering) > 0


def test_four_bars_is_just_the_farthest_gap_with_the_toggle_off(monkeypatch):
  monkeypatch.setattr(bradley, "stalk_experimental_enabled", lambda: False)
  d = Drive()
  for _ in range(300):
    d.step(20., LongCtrlState.pid, 0.2, stock=op(0.2), distance_setting=1)
  assert d.cc.blend_coeff == 0.
  monkeypatch.setattr(bradley, "stalk_experimental_enabled", lambda: True)
  for _ in range(300):
    d.step(20., LongCtrlState.pid, 0.2, stock=op(0.2), distance_setting=1)
  assert d.cc.blend_coeff == 1.


def test_new_defaults():
  assert bradley.DEFAULTS[bradley.CLOSE_FOLLOW] is False
  assert bradley.DEFAULTS[bradley.STALK_EXPERIMENTAL] is False


@pytest.mark.parametrize("blended, bleeds", [(True, True), (False, False)])
def test_the_integrator_bleeds_only_where_mrcc_can_share_the_pedals(monkeypatch, blended, bleeds):
  from opendbc.car.mazda.tests.test_gen2_longitudinal import make_cp
  monkeypatch.setattr(bradley, "_blended_acc", lambda: blended)
  monkeypatch.setattr(bradley, "load", lambda: dict(bradley.DEFAULTS))
  cp = make_cp()
  cp.carFingerprint = bradley.CAR.MAZDA_CX_30
  policy = bradley.gen2_long_policy_for(cp)
  pid = SimpleNamespace(i=0.2)
  frozen = policy.prepare_pid(pid, 0.2, 0.0, 10.0, 0.2, (-3.5, 2.0), sent_accel=0.5)  # the launch floor, not MRCC
  assert frozen and (pid.i < 0.2) is bleeds
