"""CX-30 (GEN2) openpilot long: a launch from a standstill carries a real accel request beside RESUME.

Reported: in openpilot mode the car chimed at a resume but did not move, at any stop length, while MRCC S&G (stock
ACCEL_CMD + the comma's RESUME) pulled away. openpilot's first request out of a stop is near zero.
"""
import pytest

from opendbc.car import structs
from opendbc.car.mazda.carcontroller import ACCEL_CMD_SCALE, LAUNCH_END_SPEED, LAUNCH_MAX_ACCEL, LAUNCH_MAX_S, LAUNCH_MIN_ACCEL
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


def test_floor_gives_up_if_the_car_never_rolls():
  d = stopped(False)
  sent = [accel(d.step(0., LongCtrlState.pid, 0.1)) for _ in range(int(LAUNCH_MAX_S / DT_CTRL) + 50)]
  assert sent[-1] == pytest.approx(0.1, abs=0.01)


def test_holding_at_a_stop_is_unchanged():
  d = stopped(False)
  assert accel(d.step(0., LongCtrlState.stopping, -0.5, stock=STOCK_HOLD)) == pytest.approx(-0.5, abs=0.01)
  assert not d.cc.resume_last
