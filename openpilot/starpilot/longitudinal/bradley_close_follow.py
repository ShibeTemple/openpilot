"""Bradley's menu, Low-Speed Close Follow (default off): a car-length gap in slow traffic, and stops that land on target.

Stock openpilot aims for STOP_DISTANCE (6 m) + follow time x speed behind a car it is matching speed with. At 8 mph with
standard's 1.45 s that is ~11 m, two-plus car lengths, where a driver creeping in traffic keeps about one. (dRel is
measured from the camera, ~1.5-2 m behind the front bumper, so the 6 m standstill target is about a car length of
bumper-to-bumper room.)

1. Matching speed below ~28 mph, the follow time shrinks with speed (to a 0.5 s floor), so the gap closes toward the 6 m
   standstill target: about 7 m at 5 mph, 8 m at 8 mph, 16 m at 20 mph, stock from 28 mph up. The full follow time comes
   straight back (no ramp) whenever the car ahead is braking or we are closing on it, so the braking margin for a
   slowing car is never the short one. The short gap returns gradually (DT / RELAX_S), which keeps the move smooth.
2. Stops land on the target. The planner's gap cost is soft and the car responds with a lag, so stock stops end 2-2.5 m
   short of 6 m behind a braking car (offline MPC runs of 10-40 mph stops, standard: 3.2-4.4 m). While the car ahead is
   braking, its obstacle moves back by STOP_LANDING_M; the same runs land at 5.6-6.4 m. Rolling up to a car that is
   already stopped lands on target without it (5.6 m), and a steady crawl keeps (1).
3. Experimental mode (longitudinal_planner.py): following a moving car, below CLOSE_FOLLOW_MAX_SPEED, further back than
   the planner's gap, with the model asking for no real braking, the model's own (slower) acceleration doesn't hold the
   gap open; the planner's does. The model still owns stops, lights and any braking it asks for.
"""
import numpy as np

from openpilot.common.realtime import DT_MDL

# speed (max of ours and the lead's) -> share of the follow time kept while matching speed
CLOSE_FOLLOW_BP = [0.0, 4.5, 8.9, 12.5]  # m/s: 0, 10, 20, 28 mph
CLOSE_FOLLOW_SCALE = [0.35, 0.45, 0.8, 1.0]
CLOSE_FOLLOW_MIN_T = 0.5  # s; the planner's own valid range starts here
CLOSE_FOLLOW_MAX_SPEED = 12.5
# full follow time back when closing on the lead or when it brakes
CLOSING_BP, CLOSING_V = [1.0, 3.0], [1.0, 0.0]  # m/s of closing speed -> close-follow weight
LEAD_BRAKE_BP, LEAD_BRAKE_V = [-1.0, -0.4], [0.0, 1.0]  # lead accel -> close-follow weight
RELAX_S = 4.0  # seconds for the short gap to come back fully

STOP_LANDING_M = 2.5
# landing weight: the lead braking. Not for a car already stopped: the planner lands on target rolling up to one
LANDING_BRAKE_BP, LANDING_BRAKE_V = [-1.0, -0.3], [1.0, 0.0]
LANDING_RISE_S, LANDING_FALL_S = 1.5, 3.0  # seconds for the full shift to come and go


def _rate(prev: float, target: float, up_s: float, down_s: float, dt: float) -> float:
  if target > prev:
    return min(target, prev + dt / up_s) if up_s > 0 else target
  return max(target, prev - dt / down_s) if down_s > 0 else target


class CloseFollow:
  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.weight = 0.0  # 1 = the short gap, 0 = the full follow time
    self.landing = 0.0  # 0..1 of STOP_LANDING_M

  def reset(self) -> None:
    self.weight = 0.0
    self.landing = 0.0

  def update(self, lead, v_ego: float, t_follow: float) -> tuple[float, float]:
    """(follow time to plan with, metres to move the lead's obstacle back) for this planner cycle."""
    if lead is None or not getattr(lead, "present", False):
      self.weight = _rate(self.weight, 1.0, RELAX_S, 0.0, self.dt)  # nothing ahead: the gap is moot; ready when one appears
      self.landing = 0.0
      return t_follow, 0.0
    v_lead, a_lead = max(float(lead.vLead), 0.0), float(lead.aLeadK)
    target = min(float(np.interp(v_ego - v_lead, CLOSING_BP, CLOSING_V)), float(np.interp(a_lead, LEAD_BRAKE_BP, LEAD_BRAKE_V)))
    self.weight = _rate(self.weight, target, RELAX_S, 0.0, self.dt)  # back to the full follow time at once
    landing = float(np.interp(a_lead, LANDING_BRAKE_BP, LANDING_BRAKE_V))
    self.landing = _rate(self.landing, landing, LANDING_RISE_S, LANDING_FALL_S, self.dt)

    short = max(CLOSE_FOLLOW_MIN_T, t_follow * float(np.interp(max(v_ego, v_lead), CLOSE_FOLLOW_BP, CLOSE_FOLLOW_SCALE)))
    t_plan = t_follow if short >= t_follow else t_follow - self.weight * (t_follow - short)
    return t_plan, self.landing * STOP_LANDING_M


def holds_gap_open(lead, v_ego: float, t_follow: float, model_accel: float, model_stop: bool, mpc_accel: float,
                   stop_distance: float) -> bool:
  """Experimental mode: whether the model's slower acceleration is only holding a gap open behind a moving car."""
  if lead is None or not getattr(lead, "present", False) or model_stop:
    return False
  v_lead = float(lead.vLead)
  desired = stop_distance + t_follow * v_ego
  return (v_ego < CLOSE_FOLLOW_MAX_SPEED and v_lead > 1.0 and float(lead.aLeadK) > -0.5 and
          float(lead.dRel) > desired + 1.5 and model_accel >= 0.0 and mpc_accel > model_accel)


def close_follow_for(CP, dt: float = DT_MDL) -> CloseFollow | None:
  """The planner's CloseFollow on a CX-30 with the setting on (read once, when the planner starts), else None."""
  try:
    from opendbc.car.mazda import bradley
    if CP.carFingerprint != bradley.CAR.MAZDA_CX_30 or not bradley.load()[bradley.CLOSE_FOLLOW]:
      return None
  except Exception:
    return None
  return CloseFollow(dt)
