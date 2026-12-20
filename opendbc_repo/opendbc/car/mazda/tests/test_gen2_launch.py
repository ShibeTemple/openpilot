"""CX-30 (GEN2) openpilot long: a launch from a standstill carries a real accel request beside RESUME.

Reported: in openpilot mode the car chimed at a resume but did not move, at any stop length, while MRCC S&G (stock
ACCEL_CMD + the comma's RESUME) pulled away. openpilot's first request out of a stop is near zero.
"""
import pytest

from opendbc.car import structs
from opendbc.car.mazda.interceptor_controller import (ACCEL_CMD_SCALE, LAUNCH_END_SPEED, LAUNCH_GIVE_UP_S, LAUNCH_MAX_ACCEL,
                                             LAUNCH_MIN_ACCEL, RESUME_GAP_S, RESUME_PRESS_S)
from opendbc.car.mazda.tests.test_gen2_crawl_zone import STOCK_HOLD, Drive, op
from openpilot.common.realtime import DT_CTRL

LongCtrlState = structs.CarControl.Actuators.LongControlState


def accel(command):
  return (command - 2000) / ACCEL_CMD_SCALE


def stopped(blended=True):
  d = Drive()
  d.cc.blended_acc = blended
  for _ in range(300):  # 3 s held at a stop
    d.step(0., LongCtrlState.stopping, -0.5)
  return d


@pytest.mark.parametrize("blended", [False, True])
def test_go_from_a_stop_asks_for_real_acceleration(blended):
  d = stopped(blended)
  sent = [accel(d.step(0., LongCtrlState.pid, 0.1)) for _ in range(20)]
  assert d.cc.resume_last
  assert min(sent[3:]) >= LAUNCH_MIN_ACCEL - 1e-6


def test_mrccs_pull_away_is_used_when_stronger_and_capped():
  d = stopped(False)
  sent = [accel(d.step(0., LongCtrlState.pid, 0.1, stock=op(1.0))) for _ in range(20)]
  assert sent[-1] == pytest.approx(1.0)
  d = stopped(False)
  sent = [accel(d.step(0., LongCtrlState.pid, 0.1, stock=op(3.0))) for _ in range(20)]
  assert sent[-1] == pytest.approx(LAUNCH_MAX_ACCEL)


def test_openpilots_own_stronger_request_is_kept():
  d = stopped(False)
  sent = [accel(d.step(0., LongCtrlState.pid, 1.2)) for _ in range(100)]
  assert min(sent[3:]) >= 0.5 - 1e-6 and sent[-1] == pytest.approx(1.2, abs=0.01)


def test_floor_ends_once_rolling_or_stopping_again():
  d = stopped(False)
  for _ in range(20):
    d.step(0., LongCtrlState.pid, 0.1)
  assert accel(d.step(LAUNCH_END_SPEED + 0.1, LongCtrlState.pid, 0.1)) == pytest.approx(0.1, abs=0.01)
  d = stopped(False)
  for _ in range(20):
    d.step(0., LongCtrlState.pid, 0.1)
  assert accel(d.step(0., LongCtrlState.stopping, -0.5)) == pytest.approx(-0.5, abs=0.01)


def test_floor_keeps_pressing_until_it_gives_up_if_the_car_never_rolls():
  d = stopped(False)
  sent = [accel(d.step(0., LongCtrlState.pid, 0.1)) for _ in range(int(LAUNCH_GIVE_UP_S / DT_CTRL) + 50)]
  assert min(sent[5:int(LAUNCH_GIVE_UP_S / DT_CTRL) - 5]) >= LAUNCH_MIN_ACCEL - 1e-6
  assert sent[-1] == pytest.approx(0.1, abs=0.01)


def test_holding_at_a_stop_is_unchanged():
  d = stopped(False)
  assert accel(d.step(0., LongCtrlState.stopping, -0.5, stock=STOCK_HOLD)) == pytest.approx(-0.5, abs=0.01)
  assert not d.cc.resume_last


# ---- long stops (Bradley's menu, holds_whole_stop) ----------------------------------------------------------------
# Reported: short stops pull away, long ones chime and stay put. The car's MRCC resumes by itself only within ~3 s;
# after that the comma's RESUME stands in for the RES button.

@pytest.fixture
def sent_bits(monkeypatch):
  """(HOLD, RESUME, ACCEL_CMD) of every ACC message the controller sends."""
  from opendbc.car.mazda import interceptor_controller as carcontroller
  bits = []
  real = carcontroller.mazdacan.create_acc_cmd

  def record(packer, values, hold, resume):
    bits.append((bool(hold), bool(resume), values["ACCEL_CMD"]))
    return real(packer, values, hold, resume)
  monkeypatch.setattr(carcontroller.mazdacan, "create_acc_cmd", record)
  return bits


def held_for(seconds, blended=False, whole_stop=True):
  d = Drive()
  d.cc.blended_acc = blended
  d.cc.hold_whole_stop = whole_stop
  for _ in range(int(seconds / DT_CTRL)):
    d.step(0., LongCtrlState.stopping, -0.5)
  return d


def presses(bits):
  return sum(1 for a, b in zip(bits, bits[1:], strict=False) if b[1] and not a[1])


@pytest.mark.parametrize("blended", [False, True])
def test_a_long_stop_is_held_the_whole_time(sent_bits, blended):
  held_for(20., blended)
  assert all(hold for hold, _, _ in sent_bits[50:])  # after the 0.5 s hold delay, to the end


def test_mrcc_sng_keeps_the_6_s_hold(sent_bits):
  held_for(20., whole_stop=False)
  assert sent_bits[-1][0] is False and any(hold for hold, _, _ in sent_bits)


@pytest.mark.parametrize("blended", [False, True])
def test_every_press_after_a_long_stop_carries_a_real_request(sent_bits, blended):
  d = held_for(20., blended)
  sent_bits.clear()
  for _ in range(int(6. / DT_CTRL)):
    d.step(0., LongCtrlState.pid, 0.1)
  pressed = [cmd for _, resume, cmd in sent_bits if resume]
  assert pressed and min(accel(c) for c in pressed) >= LAUNCH_MIN_ACCEL - 1e-6
  assert not sent_bits[0][1]  # the first message of the go is the floor alone
  assert not any(hold for hold, _, _ in sent_bits)


def test_a_go_that_doesnt_move_the_car_presses_again(sent_bits):
  d = held_for(20.)
  sent_bits.clear()
  seconds = 3 * (RESUME_PRESS_S + RESUME_GAP_S)
  for _ in range(int(seconds / DT_CTRL)):
    d.step(0., LongCtrlState.pid, 0.1)
  assert presses([(False, False, 0)] + sent_bits) == 3
  released = [resume for _, resume, _ in sent_bits].count(False)
  assert released >= 2 * RESUME_GAP_S * 50  # each release lasts long enough to read as letting go


def test_pressing_stops_after_the_give_up_time(sent_bits):
  d = held_for(20.)
  sent_bits.clear()
  for _ in range(int((LAUNCH_GIVE_UP_S + 1.) / DT_CTRL)):
    sent = d.step(0., LongCtrlState.pid, 0.1)
  assert not any(resume for _, resume, _ in sent_bits[-40:])
  assert accel(sent) == pytest.approx(0.1, abs=0.01)


def test_once_rolling_one_press_carries_the_launch(sent_bits):
  d = held_for(20.)
  for _ in range(20):
    d.step(0., LongCtrlState.pid, 0.1)
  sent_bits.clear()
  for _ in range(100):
    d.step(0.5, LongCtrlState.pid, 0.1)
  assert all(accel(cmd) >= LAUNCH_MIN_ACCEL - 1e-6 for _, _, cmd in sent_bits)
  assert not any(hold for hold, _, _ in sent_bits)


def test_the_driver_is_never_held_back(sent_bits):
  from types import SimpleNamespace
  from opendbc.car import structs as s
  d = held_for(20.)
  sent_bits.clear()
  CC = s.CarControl(longActive=True)
  CC.actuators.accel = -0.5
  CC.actuators.longControlState = LongCtrlState.stopping
  CS = SimpleNamespace(
    out=SimpleNamespace(vEgo=0., standstill=True, steeringTorque=0., gasPressed=True),
    acc={"ACCEL_CMD": STOCK_HOLD, "ACC_ENABLED": 1, "RESUME": 0, "HOLD": 1}, op_crawl=True, distance_setting=3,
    cam_lkas=0, openpilot_lead_status=True, openpilot_lead_d_rel=60., openpilot_lead_v_rel=1., openpilot_experimental_mode=False)
  for _ in range(2):
    d.cc.update(CC.as_reader(), CS, 0)
  assert sent_bits and sent_bits[-1][1] and not sent_bits[-1][0]


def test_a_stuck_go_is_logged_once(caplog):
  import logging
  from opendbc.car.carlog import carlog
  carlog.propagate = True
  try:
    d = held_for(20.)
    with caplog.at_level(logging.WARNING, logger="carlog"):
      for _ in range(int(5. / DT_CTRL)):
        d.step(0., LongCtrlState.pid, 0.1)
  finally:
    carlog.propagate = False
  stuck = {id(r) for r in caplog.records if "hasn't moved the car" in r.getMessage()}  # pytest may list a record twice
  assert len(stuck) == 1


# ---- Blended stop & go as mazda-frogpilot's Blended does it (Bradley's menu, BLENDED_FROGPILOT_STOP) ---------------
# Reported 2026-12-09: Blended chimed at a long stop and stayed put while mazda-frogpilot pulls away.

def frogpilot_held(seconds, stock):
  d = Drive()
  d.cc.blended_acc = True
  d.cc.frogpilot_stop = True
  d.cc.hold_whole_stop = False
  for _ in range(int(seconds / DT_CTRL)):
    d.step(0., LongCtrlState.stopping, -0.5, stock=stock)
  return d


def test_frogpilot_stop_holds_6_s_then_lets_the_car_hold(sent_bits):
  frogpilot_held(20., STOCK_HOLD)
  assert any(hold for hold, _, _ in sent_bits[:300]) and not any(hold for hold, _, _ in sent_bits[-500:])


def test_frogpilot_stop_sends_mrccs_standstill_request_unless_openpilot_brakes_harder(sent_bits):
  frogpilot_held(10., STOCK_HOLD)  # MRCC holds harder (-1.0) than openpilot's stop (-0.5)
  assert accel(sent_bits[-1][2]) == pytest.approx(-1.0, abs=0.01)
  sent_bits.clear()
  frogpilot_held(10., op(0.4))  # a red light MRCC never stopped for: MRCC would go, openpilot keeps holding
  assert accel(sent_bits[-1][2]) == pytest.approx(-0.5, abs=0.01)


def test_frogpilot_go_holds_resume_and_uses_mrccs_pull_away(sent_bits):
  d = frogpilot_held(20., STOCK_HOLD)
  sent_bits.clear()
  for _ in range(int(4. / DT_CTRL)):
    d.step(0., LongCtrlState.pid, 0.1, stock=op(0.9))
  assert all(resume for _, resume, _ in sent_bits[1:])  # held, no timed presses
  assert not any(hold for hold, _, _ in sent_bits)
  assert accel(sent_bits[-1][2]) == pytest.approx(0.9, abs=0.01)


def test_frogpilot_go_without_mrcc_wanting_to_go_keeps_the_launch_floor(sent_bits):
  d = frogpilot_held(20., STOCK_HOLD)
  sent_bits.clear()
  for _ in range(int(2. / DT_CTRL)):
    d.step(0., LongCtrlState.pid, 0.1, stock=STOCK_HOLD)
  assert min(accel(c) for _, _, c in sent_bits[3:]) >= LAUNCH_MIN_ACCEL - 1e-6


def test_frogpilot_go_never_sends_less_than_the_floor_for_a_creep_level_mrcc(sent_bits):
  d = frogpilot_held(20., STOCK_HOLD)
  sent_bits.clear()
  for _ in range(int(2. / DT_CTRL)):
    d.step(0., LongCtrlState.pid, 0.1, stock=op(0.05))
  assert min(accel(c) for _, _, c in sent_bits[3:]) >= LAUNCH_MIN_ACCEL - 1e-6


def test_a_crawl_that_stops_again_gets_a_fresh_launch(sent_bits):
  from opendbc.car.mazda.interceptor_controller import LAUNCH_MAX_S
  d = stopped(False)
  for _ in range(int((LAUNCH_MAX_S + 1) / DT_CTRL)):  # creeping below LAUNCH_END_SPEED past the rolling cap
    d.step(0.5, LongCtrlState.pid, 0.1)
  sent_bits.clear()
  for _ in range(20):  # stopped again, still in pid, then asked to go
    d.step(0., LongCtrlState.pid, 0.1)
  assert min(accel(c) for _, _, c in sent_bits[3:]) >= LAUNCH_MIN_ACCEL - 1e-6


def test_a_launch_never_carries_across_a_disengage():
  d = stopped(False)
  for _ in range(20):
    d.step(0., LongCtrlState.pid, 0.1)
  assert d.cc.launch_frames > 0
  from types import SimpleNamespace
  CC = structs.CarControl(longActive=False)
  CS = SimpleNamespace(out=SimpleNamespace(vEgo=0.5, standstill=False, steeringTorque=0., gasPressed=False),
                       acc={"ACCEL_CMD": 2000, "ACC_ENABLED": 1, "RESUME": 0, "HOLD": 0}, op_crawl=True,
                       distance_setting=3, cam_lkas=0, openpilot_lead_status=False, openpilot_experimental_mode=False)
  d.cc.update(CC.as_reader(), CS, 0)
  assert d.cc.launch_frames == 0 and d.cc.rolling_frames == 0
