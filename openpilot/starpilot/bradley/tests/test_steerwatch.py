"""Bradley's menu: SteerWatch counts openpilot's steering mistakes, and only those."""
import math
import random

from openpilot.starpilot.bradley.steerwatch import SteerWatch

SPEED = 25.0


def bump(t, start, length, size):
  """A smooth curve: 0 -> size -> 0 over `length` seconds."""
  if t < start or t > start + length:
    return 0.0
  return size * math.sin(math.pi * (t - start) / length) ** 2


def run(watch, seconds, request, actual=None, speed=SPEED, active=True, pressed=lambda t: False, command=None):
  events = []
  start = watch.t
  for i in range(int(seconds / watch.dt)):
    t = start + i * watch.dt
    sp = request(t)
    ac = sp if actual is None else actual(t, sp)
    cmd, sent = command(t) if command else (None, None)
    events += watch.update(active, speed, sp, ac, pressed(t), cmd, sent)
  return [e.kind for e in events]


def test_a_well_tracked_curve_is_clean():
  w = SteerWatch()
  noise = random.Random(1)
  kinds = run(w, 12, lambda t: bump(t, 2, 6, 1.5), lambda t, sp: sp + noise.uniform(-0.05, 0.05))
  w._flush_curves(force=True)
  assert kinds == []
  assert (w.summary.curves, w.summary.clean_curves, w.summary.clean_pct) == (1, 1, 100.0)


def test_turning_in_late_then_catching_up():
  """Late into the curve, then a sudden catch-up: the pattern Bradley's drives showed."""
  w = SteerWatch()

  def actual(t, sp):
    if 2.0 <= t < 3.5:
      return sp * 0.4  # behind the request
    if 3.5 <= t < 3.7:
      return sp + 0.8  # yanks the wheel to catch up
    return sp

  kinds = run(w, 10, lambda t: bump(t, 1.5, 5, 1.6), actual)
  w._flush_curves(force=True)
  assert kinds[0] == "late"
  assert "sharp" in kinds
  assert w.summary.counts["late"] == 1
  assert (w.summary.curves, w.summary.clean_curves) == (1, 0)


def test_overshoot():
  w = SteerWatch()
  kinds = run(w, 10, lambda t: bump(t, 1, 6, 1.0), lambda t, sp: sp + (0.6 if 3 <= t < 4.5 else 0.0))
  assert "overshoot" in kinds and "late" not in kinds[:1]
  assert w.summary.counts["overshoot"] == 1


def test_a_long_episode_counts_once():
  w = SteerWatch()
  run(w, 20, lambda t: 1.2, lambda t, sp: 0.5)  # behind for 20 s straight
  assert w.summary.counts["late"] == 1


def test_small_errors_never_count():
  w = SteerWatch()
  noise = random.Random(7)
  kinds = run(w, 60, lambda t: 0.8 * math.sin(t / 3), lambda t, sp: sp * 0.85 + noise.uniform(-0.1, 0.1))
  assert kinds == []


def test_driver_takeover():
  w = SteerWatch()
  kinds = run(w, 6, lambda t: 0.3, pressed=lambda t: 2.0 <= t < 2.4 or 2.6 <= t < 2.8 or 4.5 <= t < 5.0)
  assert kinds == ["override", "override"]  # the second push within a second is the same takeover


def test_slow_or_disengaged_driving_is_ignored():
  w = SteerWatch()
  assert run(w, 5, lambda t: 1.5, lambda t, sp: 0.0, speed=5.0) == []
  assert run(w, 5, lambda t: 1.5, lambda t, sp: 0.0, active=False) == []
  assert w.summary.steer_s == 0.0


def test_torque_limit_share():
  w = SteerWatch()
  run(w, 10, lambda t: 0.2, command=lambda t: (0.5, 0.3 if int(t * 10) % 2 else 0.5))
  assert 45.0 <= w.summary.limited_pct <= 55.0
