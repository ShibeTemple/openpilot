"""Bradley's menu: counts the times openpilot's steering had to fix its own mistakes.

Fed one frame at a time (controlsState, 100 Hz) with what the torque controller asks for (desired lateral
acceleration, from the model's curvature) and what the car does (actual lateral acceleration, from the steering angle),
both smoothed at 2 Hz so sensor steps and road texture don't count:
  late       behind the request in a curve: under-steering, turning in late
  overshoot  turning more than asked: past the line, then it has to come back
  sharp      the car's lateral jerk differs from the plan's: a sudden correction nobody planned
  override   the driver pushed the wheel while openpilot steered
A curve is a request over 0.5 m/s² held for 1.5 s; it is clean when none of the above happens from 1 s before it to 1 s
after. Torque limit is the share of steering frames where the torque the car received trails openpilot's command by
more than 0.05 (the Mazda steering rate limit holding it back).
Thresholds were set on Bradley's 2026-12-03 drives (9.4 min of steering above 20 mph) so that only the worst ~1% of
moments count: late 0.3 m/s² for 0.3 s (p97 of the error), overshoot 0.2 m/s² for 0.2 s (p99), sharp 1.5 m/s³ (p99.8).
Those drives scored 6 late, 2 overshoot, 4 sharp; 5 of 9 curves clean. An ordinary small tracking error never counts.

Pure Python and stateful: the onroad daemon (steerwatchd.py) and the Bradley Connect server run the same code.
"""
import math
from dataclasses import dataclass, field

DT = 0.01
SMOOTH_HZ = 2.0
MIN_SPEED = 9.0  # m/s (20 mph): below this lateral accel errors say little
LATE_ERROR = 0.30  # m/s² behind the request...
LATE_TIME = 0.30  # ...for this long
OVER_ERROR = 0.20  # m/s² past the request...
OVER_TIME = 0.20
MIN_LAT_ACCEL = 0.30  # only when the request (late) or the car (overshoot) is turning at least this much
SHARP_JERK = 1.5  # m/s³ between the car's lateral jerk and the plan's...
SHARP_TIME = 0.05
EPISODE_END = 0.5  # an episode ends after its condition has been false this long
SHARP_REFRACTORY = 1.0
OVERRIDE_REFRACTORY = 1.0
CURVE_ACCEL = 0.5
CURVE_TIME = 1.5
CURVE_MARGIN = 1.0
TORQUE_GAP = 0.05
KINDS = ("late", "overshoot", "sharp", "override")


def _alpha(hz: float, dt: float) -> float:
  return dt / (dt + 1.0 / (2.0 * math.pi * hz))


@dataclass
class Event:
  kind: str
  t: float  # detector time (s) when it was counted
  speed: float
  request: float  # m/s², smoothed, at the time it was counted
  actual: float
  peak: float = 0.0  # worst error (m/s²) or jerk gap (m/s³) over the episode
  duration: float = 0.0
  mono_ns: int | None = None  # log time, for lining it up with the video

  def as_dict(self) -> dict:
    return {k: (round(v, 3) if isinstance(v, float) else v) for k, v in self.__dict__.items()}


class _Episode:
  def __init__(self, hold: float):
    self.hold = hold
    self.on_t = None  # condition true since
    self.off_t = None  # condition false since (while in an episode)
    self.counted = False
    self.peak = 0.0
    self.start = 0.0

  def update(self, t: float, cond: bool, size: float) -> bool:
    """True once per episode, when the condition has held long enough."""
    if cond:
      self.off_t = None
      if self.on_t is None:
        self.on_t = t
        if not self.counted:
          self.peak, self.start = 0.0, t
      self.peak = max(self.peak, size)
      if not self.counted and t - self.on_t >= self.hold - 1e-9:
        self.counted = True
        return True
    else:
      self.on_t = None
      if self.counted:
        if self.off_t is None:
          self.off_t = t
        elif t - self.off_t >= EPISODE_END:
          self.counted = False
    return False

  def reset(self) -> None:
    self.on_t = self.off_t = None
    self.counted = False


@dataclass
class Summary:
  counts: dict = field(default_factory=lambda: dict.fromkeys(KINDS, 0))
  curves: int = 0
  clean_curves: int = 0
  steer_s: float = 0.0  # time openpilot steered above MIN_SPEED
  limited_s: float = 0.0  # ...of which the torque rate limit held the command back

  @property
  def clean_pct(self) -> float | None:
    return 100.0 * self.clean_curves / self.curves if self.curves else None

  @property
  def limited_pct(self) -> float | None:
    return 100.0 * self.limited_s / self.steer_s if self.steer_s > 1.0 else None

  def as_dict(self) -> dict:
    return {"counts": dict(self.counts), "curves": self.curves, "clean_curves": self.clean_curves,
            "steer_s": round(self.steer_s, 1), "limited_s": round(self.limited_s, 1)}


class SteerWatch:
  def __init__(self, dt: float = DT, keep_events: int = 2000):
    self.dt = dt
    self.a = _alpha(SMOOTH_HZ, dt)
    self.t = 0.0
    self.summary = Summary()
    self.events: list[Event] = []
    self.keep_events = keep_events
    self._reset_signal()
    self._late = _Episode(LATE_TIME)
    self._over = _Episode(OVER_TIME)
    self._sharp = _Episode(SHARP_TIME)
    self._last_sharp = -1e9
    self._last_override = -1e9
    self._pressed_prev = False
    self._curve_on = None
    self._curve_dirty_until = -1e9  # an event taints curves until this time
    self._curve_events = 0
    self._pending_curves: list[tuple[float, int, bool]] = []  # waiting out the trailing margin

  def _reset_signal(self) -> None:
    self.sp = self.ac = None
    self.jsp = self.jac = 0.0

  def _count(self, kind: str, speed: float, peak: float, duration: float, mono_ns) -> Event:
    ev = Event(kind, self.t, speed, self.sp or 0.0, self.ac or 0.0, peak, duration, mono_ns)
    self.summary.counts[kind] += 1
    if kind != "override":
      self._curve_dirty_until = self.t + CURVE_MARGIN
      self._curve_events += 1
    self.events.append(ev)
    if len(self.events) > self.keep_events:
      del self.events[: len(self.events) - self.keep_events]
    return ev

  def update(self, active: bool, speed: float, request: float, actual: float, pressed: bool = False,
             command: float | None = None, sent: float | None = None, mono_ns: int | None = None) -> list[Event]:
    """One controlsState frame. active: openpilot is steering. request / actual: lateral accel (m/s²).
    command / sent: openpilot's torque and what the car got (carControl vs carOutput), for the rate-limit share."""
    self.t += self.dt
    out: list[Event] = []
    steering = active and speed >= MIN_SPEED

    if active and pressed and not self._pressed_prev and self.t - self._last_override >= OVERRIDE_REFRACTORY:
      out.append(self._count("override", speed, 0.0, 0.0, mono_ns))
      self._last_override = self.t
    self._pressed_prev = active and pressed

    if not steering or pressed:
      self._reset_signal()
      self._late.reset()
      self._over.reset()
      self._sharp.reset()
      self._end_curve()
      self._flush_curves(force=not active)
      return out

    self.summary.steer_s += self.dt
    if command is not None and sent is not None and abs(command - sent) > TORQUE_GAP:
      self.summary.limited_s += self.dt

    if self.sp is None:
      self.sp, self.ac = request, actual
      return out
    sp_prev, ac_prev = self.sp, self.ac
    self.sp += self.a * (request - self.sp)
    self.ac += self.a * (actual - self.ac)
    self.jsp += self.a * ((self.sp - sp_prev) / self.dt - self.jsp)
    self.jac += self.a * ((self.ac - ac_prev) / self.dt - self.jac)
    sp, ac = self.sp, self.ac

    behind = (sp - ac) * math.copysign(1.0, sp)
    if self._late.update(self.t, abs(sp) >= MIN_LAT_ACCEL and behind > LATE_ERROR, behind):
      out.append(self._count("late", speed, self._late.peak, self.t - self._late.start, mono_ns))
    past = (ac - sp) * math.copysign(1.0, ac)
    if self._over.update(self.t, abs(ac) >= MIN_LAT_ACCEL and past > OVER_ERROR, past):
      out.append(self._count("overshoot", speed, self._over.peak, self.t - self._over.start, mono_ns))
    gap = abs(self.jac - self.jsp)
    if self._sharp.update(self.t, gap > SHARP_JERK, gap) and self.t - self._last_sharp >= SHARP_REFRACTORY:
      out.append(self._count("sharp", speed, self._sharp.peak, self.t - self._sharp.start, mono_ns))
      self._last_sharp = self.t

    if abs(sp) >= CURVE_ACCEL:
      if self._curve_on is None:
        self._curve_on = (self.t, self._curve_events, self._curve_dirty_until > self.t)
    else:
      self._end_curve()
    self._flush_curves()
    return out

  def _end_curve(self) -> None:
    if self._curve_on is None:
      return
    start, events_at_start, dirty_at_start = self._curve_on
    self._curve_on = None
    if self.t - start >= CURVE_TIME:
      self._pending_curves.append((self.t, events_at_start, dirty_at_start))

  def _flush_curves(self, force: bool = False) -> None:
    """Settle curves once their trailing margin has passed: clean if nothing happened from 1 s before to 1 s after."""
    keep = []
    for end, events_at_start, dirty_at_start in self._pending_curves:
      if force or self.t - end >= CURVE_MARGIN:
        self.summary.curves += 1
        if not dirty_at_start and self._curve_events == events_at_start:
          self.summary.clean_curves += 1
      else:
        keep.append((end, events_at_start, dirty_at_start))
    self._pending_curves = keep
