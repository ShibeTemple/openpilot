"""Bradley's menu, Claude profile: StarPilot's torque controller with a calmer friction term.

From Bradley's 2026-12-03 drives: above 1 Hz most of the steering command was the friction term, flipping sign
160-280 times a minute on straight road. The angle sensor reports 0.1 degree steps (0.02-0.04 m/s² of lateral
accel at highway speed), about the size of the tracking error itself, so sensor steps alone kept toggling friction.
Replayed over the same segments, the two changes below cut friction chatter by ~40% versus MoreTore while keeping
~75% of its slow (<0.5 Hz) friction help:
  - friction threshold 0.3 (StarPilot 0.2, mazda-frogpilot 0.3): a gentler slope through zero
  - a 0.05 s low-pass on the friction input (error + jerk term), only on friction: P, I and feedforward are untouched
Everything else (delay compensation, live torque params, KP/KI, limits) is StarPilot's. The CarParams side of the
profile (delay, friction, steer ratio...) is in opendbc/car/mazda/bradley.py.
"""
FRICTION_THRESHOLD = 0.3
FRICTION_INPUT_TAU = 0.05  # s


class FrictionShaper:
  def __init__(self, dt: float):
    self.alpha = dt / (FRICTION_INPUT_TAU + dt)
    self.x = 0.0

  def update(self, friction_input: float, threshold: float, active: bool) -> tuple[float, float]:
    """Returns the friction input and threshold the controller should use this frame."""
    if not active:
      self.x = friction_input  # start from the live value on engagement, not from a stale one
    else:
      self.x += self.alpha * (friction_input - self.x)
    return self.x, max(threshold, FRICTION_THRESHOLD)


def active(CP) -> bool:
  from opendbc.car.mazda.bradley import claude_active
  return claude_active(CP)


def create(CP, dt: float):
  return FrictionShaper(dt) if active(CP) else None
