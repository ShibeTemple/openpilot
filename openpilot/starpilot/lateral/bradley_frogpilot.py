"""Bradley's menu, Advanced FrogPilot: mazda-frogpilot's lateral pipeline (ShibeTemple/MoreTore f0526a2) on StarPilot.

Ported line for line from mazda-frogpilot so the CX-30 steers the way it did there:
  - TorqueController: selfdrive/controls/lib/latcontrol_torque.py and pid.py (kp 1.0, ki 0.3, friction threshold 0.3,
    error toward the future lateral accel, low-speed factor, integrator kept across disengagements)
  - model_action / LAT_SMOOTH_SECONDS: frogpilot/tinygrad_modeld (action time = delay + 0.1 s + one model frame,
    0.1 s curvature smoothing, no reset of the previous action while disengaged)
  - published_delay: selfdrive/locationd/lagd.py (the all-speed learned delay once estimated, else steerActuatorDelay
    + 0.2; no speed bins), learning from 15 m/s
  - controlsd: the model's curvature, limited only by clip_curvature (no lane-change smoother, turn assist, lane
    centering or curvature rate shaping)

The car side (Mazda carcontroller torque limits, panda safety) is unchanged, so every limit that guards the steering
command still applies. Each hook in StarPilot is a single line tagged "Bradley's menu".
"""
import math
from collections import deque

import numpy as np

from openpilot.cereal import log

# frogpilot/tinygrad_modeld/tinygrad_modeld.py
LAT_SMOOTH_SECONDS = 0.1
MIN_LAT_CONTROL_SPEED = 0.3
# selfdrive/locationd/lagd.py
LAGD_MIN_VEGO = 15.0
# selfdrive/car/interfaces.py configure_torque_tune / FRICTION_THRESHOLD
KP, KI, KD = 1.0, 0.3, 0.0
FRICTION_THRESHOLD = 0.3
# selfdrive/controls/lib/latcontrol_torque.py
LOW_SPEED_X = [0, 10, 20, 30]
LOW_SPEED_Y = [15, 13, 10, 5]
MAX_LAT_JERK_UP = 2.5  # m/s^3
MIN_SPEED = 1.0
ACCELERATION_DUE_TO_GRAVITY = 9.81
VERSION = 1


def smooth_value(val, prev_val, tau, dt):
  alpha = 1 - np.exp(-dt / tau) if tau > 0 else 1
  return alpha * val + (1 - alpha) * prev_val


def model_action(action, previous, v_ego: float, dt: float) -> None:
  """FrogPilot's curvature smoothing, applied to the action StarPilot built with no smoothing (LAT_SMOOTH_SECONDS 0)."""
  if v_ego > MIN_LAT_CONTROL_SPEED:
    action.desiredCurvature = float(smooth_value(action.desiredCurvature, previous.desiredCurvature, LAT_SMOOTH_SECONDS, dt))
  else:
    action.desiredCurvature = float(previous.desiredCurvature)


def active(CP) -> bool:
  from opendbc.car.mazda.bradley import advanced_frogpilot_active
  return advanced_frogpilot_active(CP)


modeld_active = active


def lagd_kwargs(CP) -> dict:
  return {"min_vego": LAGD_MIN_VEGO} if active(CP) else {}


def lagd_publish(CP, learner, msg) -> None:
  """mazda-frogpilot lagd.get_msg: the all-speed learned delay once estimated, else steerActuatorDelay + 0.2.

  A tune with a fixed delay (Scarab) publishes that instead. Only the published lateralDelay changes: the learner and
  what it saves (lateralDelayEstimate, speed bins) carry on as they were.

  The manual "Actuator delay" lock (applied after this) still wins, like FrogPilot's SteerDelay toggle.
  """
  from opendbc.car.mazda.bradley import fixed_lateral_delay
  if (fixed := fixed_lateral_delay(CP)) is not None:
    msg.lateralDelay.lateralDelay = float(fixed)
    return
  openpilot10 = _openpilot10(CP)
  if not (active(CP) or openpilot10):
    return
  valid_mean_lag = learner.block_avg.get()[0]
  estimated = learner.get_status(learner.block_avg) == log.LateralDelay.Status.estimated
  if openpilot10 and estimated:  # upstream lagd.get_msg: the same, within its MIN_LAG..MAX_LAG
    valid_mean_lag = min(max(valid_mean_lag, 0.15), 0.65)
  msg.lateralDelay.lateralDelay = float(valid_mean_lag) if estimated else float(learner.initial_lag)


def controller_constants(CP, friction_threshold: float, jerk_gain: float, jerk_cutoff_hz: float) -> tuple[float, float, float]:
  """StarPilot's own torque controller: its constants, or the calm ones when the selected tune brings them (Scarab)."""
  from opendbc.car.mazda.bradley import profile_calm_tune
  if not profile_calm_tune(CP):
    return friction_threshold, jerk_gain, jerk_cutoff_hz
  from openpilot.starpilot.bradley.openpilot10 import latcontrol_torque as op10
  return op10.CALM_FRICTION_THRESHOLD, op10.CALM_JERK_GAIN, op10.CALM_LP_FILTER_CUTOFF_HZ


def apply_center_deadzone(error, deadzone):
  if (error > -deadzone) and (error < deadzone):
    error = 0.
  return error


def get_friction(lateral_accel_error, lateral_accel_deadzone, friction_threshold, torque_params) -> float:
  friction_interp = np.interp(
    apply_center_deadzone(lateral_accel_error, lateral_accel_deadzone),
    [-friction_threshold, friction_threshold],
    [-torque_params.friction * torque_params.latAccelFactor, torque_params.friction * torque_params.latAccelFactor]
  )
  return float(friction_interp)


class PIDController:
  """mazda-frogpilot selfdrive/controls/lib/pid.py with constant gains."""
  def __init__(self, k_p, k_i, k_f=1., k_d=0., pos_limit=1e308, neg_limit=-1e308, rate=100):
    self.k_p, self.k_i, self.k_d, self.k_f = k_p, k_i, k_d, k_f
    self.set_limits(pos_limit, neg_limit)
    self.i_dt = 1.0 / rate
    self.speed = 0.0
    self.reset()

  def reset(self):
    self.p = 0.0
    self.i = 0.0
    self.d = 0.0
    self.f = 0.0
    self.control = 0

  def set_limits(self, pos_limit, neg_limit):
    self.pos_limit = pos_limit
    self.neg_limit = neg_limit

  def update(self, error, error_rate=0.0, speed=0.0, feedforward=0., freeze_integrator=False):
    self.speed = speed
    self.p = self.k_p * float(error)
    self.d = self.k_d * error_rate
    self.f = self.k_f * feedforward

    i_candidate = self.i if freeze_integrator else self.i + self.k_i * self.i_dt * error
    u = self.p + i_candidate + self.d + self.f
    u_sat = np.clip(u, self.neg_limit, self.pos_limit)

    if u == u_sat:
      self.i = i_candidate
    else:
      if u > self.pos_limit and error < 0:
        self.i = i_candidate
      elif u < self.neg_limit and error > 0:
        self.i = i_candidate

    control = self.p + self.i + self.d + self.f
    self.control = np.clip(control, self.neg_limit, self.pos_limit)
    return self.control


class FirstOrderFilter:
  def __init__(self, x0, rc, dt):
    self.x = x0
    self.alpha = dt / (rc + dt)

  def update(self, x):
    self.x = (1. - self.alpha) * self.x + self.alpha * x
    return self.x


class TorqueController:
  """mazda-frogpilot LatControlTorque.update. `owner` is StarPilot's LatControlTorque: torque map, steer_max, saturation.

  Uses its own copy of the offline torque params (CarParams after Bradley's profile): mazda-frogpilot only takes live
  torque params for toyota/hyundai, so the CX-30 always ran on the offline values there.
  """
  def __init__(self, owner, CP, dt):
    self.owner = owner
    self.dt = dt
    self.torque_params = CP.lateralTuning.torque.as_builder()
    self.torque_params.latAccelOffset = 0.0
    self.pid = PIDController(KP, KI, k_d=KD, rate=1 / dt)
    self.pid.set_limits(owner.lateral_accel_from_torque(owner.steer_max, self.torque_params),
                        owner.lateral_accel_from_torque(-owner.steer_max, self.torque_params))
    self.steering_angle_deadzone_deg = self.torque_params.steeringAngleDeadzoneDeg
    self.buffer_frames = int(1 / dt)
    self.requested_lateral_accel_buffer = deque([0.] * self.buffer_frames, maxlen=self.buffer_frames)
    self.previous_measurement = 0.0
    self.measurement_rate_filter = FirstOrderFilter(0.0, 1 / (2 * np.pi * (MAX_LAT_JERK_UP - 0.5)), dt)

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, curvature_limited, lat_delay):
    """lat_delay is StarPilot's (learned delay only); FrogPilot's controlsd added its 0.1 s smoothing time."""
    lat_delay = lat_delay + LAT_SMOOTH_SECONDS
    pid_log = log.ControlsState.LateralTorqueState.new_message()
    pid_log.version = VERSION
    if not active:
      output_torque = 0.0
      pid_log.active = False
    else:
      measured_curvature = -VM.calc_curvature(math.radians(CS.steeringAngleDeg - params.angleOffsetDeg), CS.vEgo, params.roll)
      roll_compensation = params.roll * ACCELERATION_DUE_TO_GRAVITY
      curvature_deadzone = abs(VM.calc_curvature(math.radians(self.steering_angle_deadzone_deg), CS.vEgo, 0.0))
      lateral_accel_deadzone = curvature_deadzone * CS.vEgo ** 2

      delay_frames = int(np.clip(lat_delay / self.dt, 1, self.buffer_frames))
      expected_lateral_accel = self.requested_lateral_accel_buffer[-delay_frames]
      future_desired_lateral_accel = desired_curvature * CS.vEgo ** 2
      self.requested_lateral_accel_buffer.append(future_desired_lateral_accel)
      gravity_adjusted_future_lateral_accel = future_desired_lateral_accel - roll_compensation
      desired_lateral_jerk = (future_desired_lateral_accel - expected_lateral_accel) / lat_delay

      measurement = measured_curvature * CS.vEgo ** 2
      measurement_rate = self.measurement_rate_filter.update((measurement - self.previous_measurement) / self.dt)
      self.previous_measurement = measurement

      low_speed_factor = (np.interp(CS.vEgo, LOW_SPEED_X, LOW_SPEED_Y) / max(CS.vEgo, MIN_SPEED)) ** 2
      setpoint = lat_delay * desired_lateral_jerk + expected_lateral_accel
      error = setpoint - measurement
      error_lsf = error + low_speed_factor / KP * error

      pid_log.error = float(error_lsf)
      ff = gravity_adjusted_future_lateral_accel
      ff -= self.torque_params.latAccelOffset
      ff += get_friction(error, lateral_accel_deadzone, FRICTION_THRESHOLD, self.torque_params)

      freeze_integrator = steer_limited_by_safety or CS.steeringPressed or CS.vEgo < 5
      output_lataccel = self.pid.update(pid_log.error, -measurement_rate, feedforward=ff, speed=CS.vEgo,
                                        freeze_integrator=freeze_integrator)
      output_torque = float(self.owner.torque_from_lateral_accel(output_lataccel, self.torque_params))

      pid_log.active = True
      pid_log.p = float(self.pid.p)
      pid_log.i = float(self.pid.i)
      pid_log.d = float(self.pid.d)
      pid_log.f = float(self.pid.f)
      pid_log.output = float(-output_torque)
      pid_log.actualLateralAccel = float(measurement)
      pid_log.desiredLateralAccel = float(setpoint)
      pid_log.saturated = bool(self.owner._check_saturation(self.owner.steer_max - abs(output_torque) < 1e-3, CS,
                                                            steer_limited_by_safety, curvature_limited))

    return -output_torque, 0.0, pid_log


def controlsd_curvature(controls, CS, CC, model_v2, lp, previous_curvature: float, curvature_limited: bool):
  """mazda-frogpilot controlsd: the model's curvature (or the measured one while disengaged), clip_curvature only.

  Returns StarPilot's own result untouched unless Advanced FrogPilot is active.
  """
  if not active(controls.CP):
    return controls.desired_curvature, curvature_limited
  from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
  controls.lane_centering_applied = 0.0
  new_desired_curvature = model_v2.action.desiredCurvature if CC.latActive else controls.curvature
  return clip_curvature(CS.vEgo, previous_curvature, new_desired_curvature, lp.roll)


def _openpilot10(CP) -> bool:  # lagd only: the profile runs upstream's own controlsd (openpilot10/controlsd.py)
  from opendbc.car.mazda.bradley import openpilot10_active
  return openpilot10_active(CP)


def create(owner, CP, dt):
  return TorqueController(owner, CP, dt) if active(CP) else None
