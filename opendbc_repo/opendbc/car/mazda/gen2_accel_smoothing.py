"""CX-30 (GEN2) openpilot long: limit how fast the accel request moves, never how fast it can brake hard.

openpilot's request arrives as a 20 Hz staircase from the planner (the most cautious of several plans, which can
trade places frame to frame, fed by a camera-only lead estimate) plus the PI's reaction to aEgo noise. On the CX-30
those small back-and-forths come out as throttle tip-in and lift-off, felt as a stutter while accelerating.

So the command may rise by at most JERK_UP and fall by at most JERK_DOWN per second. Coming up from braking it
eases off at JERK_RELEASE while moving; pulling away (below LAUNCH_SPEED) it may jump straight to zero first. Braking is never held back:
a request at or below BRAKE_BYPASS, or one URGENT_DROP or more below what was last sent, goes straight through,
and so does anything in openpilot's stopping state (the stop ramp has its own rate). The planner already plans
within comfortable jerk; this only removes the jitter on top of it.
"""
from opendbc.car.structs import CarControl

LongCtrlState = CarControl.Actuators.LongControlState

JERK_UP = 1.5  # m/s^3 toward more acceleration, once already accelerating
JERK_DOWN = 2.5  # m/s^3 toward less acceleration / light braking
# Coming up out of light braking while moving: eased, not stepped. Snapping -0.5 to 0 in one frame was felt as a
# small surge each time the planner wavered across zero in traffic. Below LAUNCH_SPEED (pulling away) it still steps.
JERK_RELEASE = 2.0  # m/s^3
LAUNCH_SPEED = 2.0  # m/s
BRAKE_BYPASS = -1.0  # m/s^2: requests this hard or harder are never smoothed
URGENT_DROP = 0.6  # m/s^2 below the last command: a real braking demand, not jitter


class AccelSmoother:
  def __init__(self, dt: float):
    self.dt = dt
    self.last: float | None = None

  def reset(self) -> None:
    self.last = None

  def update(self, request: float, state, v_ego: float | None = None) -> float:
    if (self.last is None or state != LongCtrlState.pid or request <= BRAKE_BYPASS or
        request <= self.last - URGENT_DROP):
      self.last = request
      return request
    if self.last < 0.0 and v_ego is not None and v_ego >= LAUNCH_SPEED:
      ceiling = self.last + JERK_RELEASE * self.dt  # easing off the brake while moving
    else:
      ceiling = max(self.last, 0.0) + JERK_UP * self.dt
    out = min(max(request, self.last - JERK_DOWN * self.dt), ceiling)
    self.last = out
    return out
