"""CX-30 (GEN2): the accel request is rate-limited against jitter, never against real braking."""
import numpy as np
import pytest

from opendbc.car import structs
from opendbc.car.mazda.gen2_accel_smoothing import BRAKE_BYPASS, JERK_DOWN, JERK_UP, URGENT_DROP, AccelSmoother
from openpilot.common.realtime import DT_CTRL

PID = structs.CarControl.Actuators.LongControlState.pid
STOPPING = structs.CarControl.Actuators.LongControlState.stopping


def run(requests, state=PID):
  s = AccelSmoother(DT_CTRL)
  return np.array([s.update(r, state) for r in requests])


def test_jitter_while_accelerating_is_flattened():
  # a 20 Hz staircase wobbling +-0.15 around +0.4, as a noisy plan would
  t = np.arange(300) * DT_CTRL
  steps = np.floor(t / 0.05)
  requests = 0.4 + 0.15 * np.where(steps % 2 == 0, 1.0, -1.0)
  out = run(requests)
  settled = out[100:]
  assert np.ptp(settled) < 0.5 * np.ptp(requests[100:])
  assert np.max(np.abs(np.diff(out))) <= JERK_DOWN * DT_CTRL + 1e-9


def test_rise_is_rate_limited():
  out = run([0.0] + [1.5] * 200)
  assert out[1] == pytest.approx(JERK_UP * DT_CTRL)
  assert out[-1] == pytest.approx(1.5)


def test_hard_braking_is_never_delayed():
  out = run([0.5] * 10 + [BRAKE_BYPASS - 0.5])
  assert out[-1] == BRAKE_BYPASS - 0.5


def test_a_sudden_braking_demand_goes_straight_through():
  out = run([0.5] * 10 + [0.5 - URGENT_DROP - 0.01])
  assert out[-1] == pytest.approx(0.5 - URGENT_DROP - 0.01)


def test_stopping_state_passes_through():
  s = AccelSmoother(DT_CTRL)
  s.update(0.5, PID)
  assert s.update(-0.5, STOPPING) == -0.5


def test_first_sample_and_reset_pass_through():
  s = AccelSmoother(DT_CTRL)
  assert s.update(0.8, PID) == 0.8
  s.reset()
  assert s.update(-0.3, PID) == -0.3


def test_coming_off_the_brake_to_go_is_not_held_back():
  out = run([-0.5] * 10 + [1.0] * 100)
  assert out[10] == pytest.approx(JERK_UP * DT_CTRL)  # straight to zero, then the rise limit
  assert out[10 + int(1.0 / (JERK_UP * DT_CTRL))] == pytest.approx(1.0)


def test_easing_off_the_brake_while_moving_is_eased_not_stepped():
  from opendbc.car.mazda.gen2_accel_smoothing import JERK_RELEASE, AccelSmoother, LongCtrlState
  s = AccelSmoother(0.01)
  s.update(-0.6, LongCtrlState.pid, 15.0)
  out = s.update(0.2, LongCtrlState.pid, 15.0)
  assert out == pytest.approx(-0.6 + JERK_RELEASE * 0.01)
  for _ in range(29):
    out = s.update(0.2, LongCtrlState.pid, 15.0)
  assert out == pytest.approx(0.0, abs=1e-6)  # 0.3 s to come off a -0.6 brake


def test_pulling_away_still_releases_at_once():
  from opendbc.car.mazda.gen2_accel_smoothing import AccelSmoother, LongCtrlState
  s = AccelSmoother(0.01)
  s.update(-0.6, LongCtrlState.pid, 0.5)
  assert s.update(0.2, LongCtrlState.pid, 0.5) >= 0.0
