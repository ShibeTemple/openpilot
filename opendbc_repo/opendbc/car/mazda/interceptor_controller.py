import math
import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.mazda import interceptor_can as mazdacan
from opendbc.car.mazda.gen2_accel_smoothing import AccelSmoother
from opendbc.car.mazda.values import InterceptorControllerParams, Buttons, MazdaFlags
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState

# Crossfade duration between stock MRCC and openpilot long, ramped linearly with speed.
TRANSITION_TIME_MIN = 0.5  # s at standstill, floor once lead penalty is applied
TRANSITION_TIME_SLOPE = (3.0 - TRANSITION_TIME_MIN) / (55.0 * CV.MPH_TO_MS)
LEAD_PENALTY_HEADWAY = [0.5, 2.0]  # s of headway to the lead
LEAD_PENALTY = [3.0, 0.0]  # s off the crossfade
LEAD_ENGAGE_HEADWAY = 0.9  # s of headway
LEAD_ENGAGE_TTC = 12.0  # s to impact
LEAD_RELEASE_HEADWAY = 1.2  # s of headway
LEAD_RELEASE_TTC = 18.0  # s to impact
LEAD_HOLD_S = 2.0
LEAD_TTC_TRANSITION_SCALE = 0.5
LEAD_HEADWAY_TRANSITION_SCALE = 1.5
BLEND_JERK_MAX = 1.2  # m/s^3
MRCC_BRAKING_MIN = 0.1  # m/s^2
LEAD_CLOSING_MIN = 0.3  # m/s

# Launch from standstill under openpilot long (GEN2).
LAUNCH_MIN_ACCEL = 0.5  # m/s^2
LAUNCH_MAX_ACCEL = 1.5  # m/s^2
LAUNCH_END_SPEED = 1.0  # m/s
LAUNCH_MAX_S = 2.0  # s rolling below LAUNCH_END_SPEED
ACCEL_CMD_SCALE = 200  # ACCEL_CMD counts per m/s^2
RESUME_PRESS_S = 1.5
RESUME_GAP_S = 0.25
LAUNCH_ARM_FRAMES = 3  # 100 Hz frames of floor before RESUME (ACC sends at 50 Hz)
LAUNCH_GIVE_UP_S = 10.0  # s of pressing at a standstill before yielding to driver
LAUNCH_STUCK_LOG_S = 2.0


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_torque_last = 0
    self.ti_apply_torque_last = 0
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.brake_counter = 0
    self.ccp = InterceptorControllerParams(CP)
    self.hold_timer_frame = 0
    self.hold_delay_frame = 0
    self.resume_timer_frame = -50
    self.resume_last = False
    self.launch_frames = 0
    self.accel_smoother = AccelSmoother(DT_CTRL)
    self.rolling_frames = 0
    self.openpilot_launch = False
    self.driver_go = False
    from opendbc.car.mazda.bradley import holds_whole_stop, openpilot10_active, blended_frogpilot_stop_enabled
    self.hold_whole_stop = holds_whole_stop(CP)
    self.go_frames = 0
    self.stuck_logged = False
    self.stop_log_frames = 0
    self.acc_filter = FirstOrderFilter(0.0, .1, DT_CTRL, initialized=False)
    self.blend_source = None
    self.stop_handoff = False
    self.experimental_mode = False
    self.params = Params()
    self.blended_acc = (CP.openpilotLongitudinalControl and self.params.get_bool("BlendedACC") and
                        not openpilot10_active(CP))
    self.frogpilot_stop = bool(self.blended_acc and blended_frogpilot_stop_enabled())
    if self.frogpilot_stop:
      self.hold_whole_stop = False
    self.frogpilot_stop_setting = self.frogpilot_stop
    self.acc_command = float(mazdacan.ACC_NEUTRAL)  # last GEN2 ACCEL_CMD, as sent
    self.lead_d_filter = FirstOrderFilter(0.0, .075, DT_CTRL, initialized=False)
    self.lead_v_filter = FirstOrderFilter(0.0, .075, DT_CTRL, initialized=False)
    self.lead_distance = 0.0
    self.lead_velocity = 0.0
    self.blend_coeff = 0.0
    self.lead_hold_frames = 0
    self.transition_time = TRANSITION_TIME_MIN

  def _accel_command(self, CC, stock, requested, neutral):
    if not CC.longActive or not self.params.get_bool("BlendedACC"):
      self.blend_source = None
      self.stop_handoff = False
      return requested if CC.longActive else neutral

    stopping = CC.actuators.longControlState == LongCtrlState.stopping
    if self.blend_source != self.experimental_mode:
      # Seed the filter from the new source, never the previous controller.
      self.acc_filter.initialized = False
      self.stop_handoff = self.blend_source is True and not self.experimental_mode
      self.blend_source = self.experimental_mode

    # Stock ACC may still request acceleration when the stop detector clears.
    # Keep the more restrictive request until the plan allows acceleration.
    if not stopping and requested > neutral:
      self.stop_handoff = False
    target = requested if self.experimental_mode else stock
    if stopping or self.stop_handoff:
      target = min(target, requested, neutral)
    output = self.acc_filter.update(target)
    if target <= neutral < output:
      self.acc_filter.x = output = target
    return output

  def _refresh_stop_style(self) -> None:
    """Blended's stop style is synced live. Change it only between engagements, never during a stop in progress."""
    from opendbc.car.mazda.bradley import holds_whole_stop, blended_frogpilot_stop_enabled
    setting = bool(self.blended_acc and blended_frogpilot_stop_enabled())
    if setting != self.frogpilot_stop_setting:
      self.frogpilot_stop_setting = self.frogpilot_stop = setting
      self.hold_whole_stop = holds_whole_stop(self.CP) and not setting

  def press_waits_for_floor(self) -> bool:
    if not self.hold_whole_stop or self.driver_go or not self.openpilot_launch:
      return False
    if self.launch_frames < LAUNCH_ARM_FRAMES or self.launch_frames >= LAUNCH_GIVE_UP_S / DT_CTRL:
      return True
    period = round((RESUME_PRESS_S + RESUME_GAP_S) * 50)
    return self.go_frames % period >= round(RESUME_PRESS_S * 50)

  def _trace_standstill(self, CC, CS, acc, hold, resume) -> None:
    try:
      stopped = bool(CS.out.standstill and CC.longActive)
      if stopped:
        self.stop_log_frames += 1
      due = stopped and self.stop_log_frames >= 150 and (self.stop_log_frames - 150) % 500 == 0
      ended = not stopped and self.stop_log_frames >= 150
      if due or ended:
        stock = getattr(getattr(CS, "cp", None), "vl", {}).get("ACC", {})
        carlog.warning(" ".join(("mazda gen2 standstill %s: stopped_s=%.1f state=%s accel=%.2f resume_req=%s go_frames=%d",
                                 "launch_frames=%d blend=%.2f crawl=%s sent: accel_cmd=%s hold=%s resume=%s acc_enabled=%s |",
                                 "radar: accel_cmd=%s hold=%s resume=%s acc_enabled=%s | gas=%s brake=%s v=%.2f long_active=%s")),
                       "ended" if ended else "holding", self.stop_log_frames / 50, CC.actuators.longControlState,
                       CC.actuators.accel, CC.cruiseControl.resume, self.go_frames, self.launch_frames,
                       self.blend_coeff, getattr(CS, "op_crawl", None), acc.get("ACCEL_CMD"), hold, resume,
                       acc.get("ACC_ENABLED"), stock.get("ACCEL_CMD"), stock.get("HOLD"), stock.get("RESUME"),
                       stock.get("ACC_ENABLED"), CS.out.gasPressed, getattr(CS.out, "brakePressed", None),
                       CS.out.vEgo, CC.longActive)
      if not stopped:
        self.stop_log_frames = 0
    except Exception:
      self.stop_log_frames = 0

  def update(self, CC, CS, now_nanos):
    _projection = self.learning_projection_observer
    if _projection is not None:
      _projection.begin(CC.actuators.torque, self.frame)
    sent_accel = None
    experimental_mode = bool(getattr(CS, "openpilot_experimental_mode", self.experimental_mode))
    lead_status = bool(getattr(CS, "openpilot_lead_status", False))
    if lead_status:
      self.lead_distance = self.lead_d_filter.update(float(getattr(CS, "openpilot_lead_d_rel", 0.0)))
      self.lead_velocity = self.lead_v_filter.update(float(getattr(CS, "openpilot_lead_v_rel", 0.0)))

    can_sends = []
    apply_torque = 0
    ti_apply_torque = 0

    if CC.latActive and CS.lkas_allowed_speed:
      # calculate steer and also set limits due to driver torque
      new_torque = int(round(CC.actuators.torque * self.ccp.STEER_MAX))
      driver_torque = CS.out.steeringTorque
      if self.CP.flags & (MazdaFlags.GEN2 | MazdaFlags.GEN3) and CS.out.steeringPressed and new_torque * driver_torque < 0:
        # Ramp down opposing assist through the usual TI2 rate limiter (MoreTore a2289adc2).
        new_torque = 0
      if _projection is not None:
        _projection.input(new_torque, self.ccp.STEER_MAX, self.apply_torque_last, driver_torque, self.ccp, limiter='driver')
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, driver_torque, self.ccp)
      if self.CP.flags & MazdaFlags.TORQUE_INTERCEPTOR:
        apply_torque = 0
        if CS.ti_lkas_allowed:
          ti_limits = self.ccp.ti_limits
          ti_new_torque = int(round(CC.actuators.torque * ti_limits.STEER_MAX))
          ti_apply_torque = apply_driver_steer_torque_limits(
            ti_new_torque, self.ti_apply_torque_last, CS.out.steeringTorque, ti_limits)

    if getattr(CS, "stock_cruise", False):  # Bradley's menu: stock MRCC is the car alone
      apply_torque = ti_apply_torque = 0

    self.apply_torque_last = apply_torque
    self.ti_apply_torque_last = ti_apply_torque

    if self.CP.flags & MazdaFlags.GEN1:
      if CC.cruiseControl.cancel:
        self.brake_counter = self.brake_counter + 1
        if self.frame % 10 == 0 and not (CS.out.brakePressed and self.brake_counter < 7):
          can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
      else:
        self.brake_counter = 0
        if CC.cruiseControl.resume and self.frame % 5 == 0:
          can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.RESUME))

      if self.frame % 50 == 0 and not self.CP.flags & MazdaFlags.NO_FSC:
        ldw = CC.hudControl.visualAlert == VisualAlert.ldw
        steer_required = CC.hudControl.visualAlert == VisualAlert.steerRequired
        steer_required = steer_required and CS.lkas_allowed_speed
        can_sends.append(mazdacan.create_alert_command(self.packer, CS.cam_laneinfo, ldw, steer_required))

      if self.CP.openpilotLongitudinalControl:
        hold = False
        if CS.out.standstill:
          hold = (self.frame - self.hold_timer_frame) < 600
        else:
          self.hold_timer_frame = self.frame

        op_acc = np.clip(CC.actuators.accel * 1150, -1000, 1000)
        command = self._accel_command(CC, CS.crz_info["ACCEL_CMD"], op_acc, 0)
        if self.frame % 2 == 0:
          command = np.clip(command, -1000, 0 if CS.out.standstill else 1000)
          can_sends.extend(mazdacan.create_radar_command(self.packer, self.frame, CC.longActive, CS, hold, command))

    elif self.CP.flags & MazdaFlags.GEN2 and getattr(CS, "stock_cruise", False):  # Bradley's menu: stock MRCC
      from opendbc.car.mazda.bradley import stock_cruise_send, report_long_owner
      acc_sends, sent_accel = stock_cruise_send(self, self.packer, CS, self.frame % 2 == 0)
      can_sends.extend(acc_sends)
      report_long_owner(self.CP, CS, CC, 0.0, self.blended_acc)

    elif self.CP.flags & MazdaFlags.GEN2:
      from opendbc.car.mazda.bradley import stalk_experimental_enabled, mrcc_passthrough, mrcc_only, report_long_owner
      blended_acc = self.blended_acc
      # Every path below starts from a command the panda accepts: its message is the only ACC message the car gets.
      stock_acc = mazdacan.stock_acc_command(CS.acc)
      acc = {**CS.acc, "ACCEL_CMD": stock_acc}
      acc_gap = None

      if not CC.longActive:
        self._refresh_stop_style()
        self.accel_smoother.reset()
        self.launch_frames = self.rolling_frames = 0
        self.resume_timer_frame = -50
      if self.blend_source is not None and self.blend_source != experimental_mode and not blended_acc:
        # Reset smoother on experimental mode transitions when not using continuous crossfade.
        self.accel_smoother.reset()
      self.blend_source = experimental_mode

      if self.CP.openpilotLongitudinalControl and CC.longActive:
        op_accel = self.accel_smoother.update(float(CC.actuators.accel), CC.actuators.longControlState, CS.out.vEgo)
        op_acc = float(np.clip((op_accel * ACCEL_CMD_SCALE) + 2000, 1300, 2400))
        if CS.acc["ACC_ENABLED"]:
          acc_gap = abs(op_acc - stock_acc) / ACCEL_CMD_SCALE

        if blended_acc:
          if self.blend_coeff > 0:
            blended_cmd = (self.blend_coeff * op_acc) + ((1 - self.blend_coeff) * stock_acc)
            # Never brake less than MRCC for a closing lead (except in crawl zone or 4-bar stalk experimental).
            if (CS.acc["ACC_ENABLED"] and lead_status and self.lead_velocity < -LEAD_CLOSING_MIN and
                stock_acc < 2000 - MRCC_BRAKING_MIN * ACCEL_CMD_SCALE and not getattr(CS, "op_crawl", False) and
                not (getattr(CS, "distance_setting", 0) == 1 and stalk_experimental_enabled())):
              blended_cmd = min(blended_cmd, stock_acc)
            acc["ACCEL_CMD"] = float(np.clip(blended_cmd, 1300, 2400))
        else:
          acc["ACCEL_CMD"] = op_acc

        openpilot_owns = not blended_acc or self.blend_coeff > 0
        going = CC.actuators.longControlState in (LongCtrlState.pid, LongCtrlState.starting)
        if CS.out.standstill and self.rolling_frames > 0:
          self.launch_frames = self.rolling_frames = 0
        launching = (openpilot_owns and going and CS.out.vEgo < LAUNCH_END_SPEED and
                     (CS.out.standstill or self.launch_frames > 0))
        self.openpilot_launch = launching
        if (launching and self.launch_frames < LAUNCH_GIVE_UP_S / DT_CTRL and
            self.rolling_frames < LAUNCH_MAX_S / DT_CTRL):
          self.launch_frames += 1
          self.rolling_frames += 0 if CS.out.standstill else 1
          floor = 2000 + LAUNCH_MIN_ACCEL * ACCEL_CMD_SCALE
          if CS.acc["ACC_ENABLED"]:
            floor = max(floor, min(stock_acc, 2000 + LAUNCH_MAX_ACCEL * ACCEL_CMD_SCALE))
          acc["ACCEL_CMD"] = float(np.clip(max(acc["ACCEL_CMD"], floor), 1300, 2400))
          if self.frogpilot_stop and CS.acc["ACC_ENABLED"]:
            acc["ACCEL_CMD"] = float(np.clip(max(acc["ACCEL_CMD"], stock_acc), 1300, 2400))
        elif not launching:
          self.launch_frames = self.rolling_frames = 0
        if (self.frogpilot_stop and not launching and CS.out.standstill and CS.acc["ACC_ENABLED"] and
            CC.actuators.longControlState == LongCtrlState.stopping):
          acc["ACCEL_CMD"] = float(np.clip(min(acc["ACCEL_CMD"], stock_acc), 1300, 2400))

        if CS.acc["ACC_ENABLED"]:
          sent_accel = (acc["ACCEL_CMD"] - 2000) / ACCEL_CMD_SCALE

      if blended_acc and self.CP.openpilotLongitudinalControl:
        lead_headway = self.lead_distance / max(CS.out.vEgo, 0.1) if lead_status else math.inf
        lead_ttc = self.lead_distance / -self.lead_velocity if lead_status and self.lead_velocity < 0 else math.inf

        crawl_to_op = bool(getattr(CS, "op_crawl", False))
        manual_to_op = getattr(CS, "distance_setting", 0) == 1 and stalk_experimental_enabled()
        cem_to_op = experimental_mode
        ttc_to_op = lead_ttc < LEAD_ENGAGE_TTC
        headway_to_op = lead_headway < LEAD_ENGAGE_HEADWAY
        if ttc_to_op or headway_to_op or (self.lead_hold_frames > 0 and lead_status and
                                          (lead_headway < LEAD_RELEASE_HEADWAY or lead_ttc < LEAD_RELEASE_TTC)):
          self.lead_hold_frames = round(LEAD_HOLD_S / DT_CTRL)
        elif self.lead_hold_frames > 0:
          self.lead_hold_frames -= 1
        lead_held = self.lead_hold_frames > 0
        blend_to_op = crawl_to_op or manual_to_op or cem_to_op or ttc_to_op or headway_to_op or lead_held

        transition_time = self.transition_time
        if ttc_to_op:
          transition_time *= LEAD_TTC_TRANSITION_SCALE
        elif headway_to_op and not (crawl_to_op or manual_to_op or cem_to_op):
          transition_time *= LEAD_HEADWAY_TRANSITION_SCALE

        blend_step = DT_CTRL / transition_time
        if acc_gap and not ttc_to_op:
          blend_step = min(blend_step, BLEND_JERK_MAX * DT_CTRL / acc_gap)

        if blend_to_op and self.blend_coeff < 1:
          self.blend_coeff += min(blend_step, 1 - self.blend_coeff)
        elif not blend_to_op and self.blend_coeff > 0:
          self.blend_coeff -= min(blend_step, self.blend_coeff)

        self.transition_time = max(TRANSITION_TIME_MIN + (TRANSITION_TIME_SLOPE * CS.out.vEgo) -
                                   float(np.interp(lead_headway, LEAD_PENALTY_HEADWAY, LEAD_PENALTY)),
                                   TRANSITION_TIME_MIN)

      if mrcc_passthrough(self.CP):  # MRCC and MRCC + S&G: the radar's request, not openpilot's
        acc["ACCEL_CMD"] = stock_acc
        sent_accel = (stock_acc - mazdacan.ACC_NEUTRAL) / ACCEL_CMD_SCALE if CS.acc["ACC_ENABLED"] else None
      # The panda accepts anything but neutral only while openpilot's longitudinal permission is active.
      stock_allowed = bool(CS.acc["ACC_ENABLED"] and not CS.out.gasPressed and not getattr(CS.out, "brakePressed", False))
      if not (CC.longActive if self.CP.openpilotLongitudinalControl else stock_allowed):
        acc["ACCEL_CMD"] = float(mazdacan.ACC_NEUTRAL)
        sent_accel = None
      self.acc_command = acc["ACCEL_CMD"]
      report_long_owner(self.CP, CS, CC, self.blend_coeff, blended_acc)

      if not CC.longActive or getattr(CS.out, "brakePressed", False):
        self.resume_timer_frame = -50

      if self.frame % 2 == 0:  # ACC is sent at 50 Hz.
        hold = False
        if not CS.out.standstill:
          self.hold_timer_frame = self.hold_delay_frame = self.frame
          self.go_frames = 0
          self.driver_go = False
        elif self.frame - self.hold_delay_frame >= 50:
          # Wait until the car has stopped before applying the electric brake.
          if (CC.longActive and not getattr(CS.out, "brakePressed", False) and
              ((CC.cruiseControl.resume and CC.actuators.longControlState != LongCtrlState.stopping) or
               CC.cruiseControl.override or CS.out.gasPressed or
               CC.actuators.longControlState in (LongCtrlState.starting, LongCtrlState.pid) or
               CS.acc["RESUME"])):
            self.go_frames += 1
            self.driver_go = bool(CC.cruiseControl.override or CS.out.gasPressed or CS.acc["RESUME"])
            if not self.press_waits_for_floor():
              self.resume_timer_frame = self.frame
          else:
            self.go_frames = 0
            self.driver_go = False
            self.resume_timer_frame = -50
            hold = True if (self.hold_whole_stop and CC.longActive) else (self.frame - self.hold_timer_frame < 600)

        resume = (self.frame - self.resume_timer_frame < 50)
        if self.hold_whole_stop and CS.out.standstill and self.go_frames > 0 and self.press_waits_for_floor():
          resume = False
        if self.go_frames >= LAUNCH_STUCK_LOG_S * 50 and not self.stuck_logged:
          self.stuck_logged = True
          try:
            stock = getattr(getattr(CS, "cp", None), "vl", {}).get("ACC", {})
            carlog.warning("mazda gen2: go at a standstill hasn't moved the car: state=%s accel_cmd=%s stock_accel_cmd=%s "
                           "acc_enabled=%s stock_hold=%s stock_resume=%s resume=%s hold_whole_stop=%s long_active=%s",
                           CC.actuators.longControlState, acc["ACCEL_CMD"], stock.get("ACCEL_CMD"), acc["ACC_ENABLED"],
                           stock.get("HOLD"), stock.get("RESUME"), resume, self.hold_whole_stop, CC.longActive)
          except Exception:
            pass
        elif self.go_frames == 0:
          self.stuck_logged = False
        self.resume_last = resume
        self._trace_standstill(CC, CS, acc, hold, resume)
        if not self.CP.openpilotLongitudinalControl or mrcc_only(self.CP):
          allowed = CC.longActive if self.CP.openpilotLongitudinalControl else stock_allowed
          hold, resume = bool(CS.acc["HOLD"]) and allowed, bool(CS.acc["RESUME"]) and allowed
          can_sends.append(mazdacan.create_acc_cmd(self.packer, acc, hold, resume))
        else:
          can_sends.append(mazdacan.create_acc_cmd(self.packer, acc, hold and CC.longActive, resume and CC.longActive))

    # send steering command
    steering_msgs = mazdacan.create_steering_control(
      self.packer, self.CP, self.frame, apply_torque, CS.cam_lkas,
      ti_apply_torque if self.CP.flags & MazdaFlags.TORQUE_INTERCEPTOR else None)
    can_sends.extend(steering_msgs)
    if _projection is not None and steering_msgs:
      if int(self.CP.flags) == int(MazdaFlags.GEN1):
        _projection.emit('mazda.CAM_LKAS', apply_torque, CC.latActive, steering_msgs[0])
      elif int(self.CP.flags) == int(MazdaFlags.GEN2):
        _projection.emit('mazda.EPS_LKAS', apply_torque, CC.latActive, steering_msgs[0])

    new_actuators = CC.actuators.as_builder()
    if self.CP.flags & MazdaFlags.TORQUE_INTERCEPTOR:
      new_actuators.torque = ti_apply_torque / self.ccp.ti_limits.STEER_MAX
      new_actuators.torqueOutputCan = ti_apply_torque
    else:
      new_actuators.torque = apply_torque / self.ccp.STEER_MAX
      new_actuators.torqueOutputCan = apply_torque
    if sent_accel is not None:
      new_actuators.accel = sent_accel

    self.frame += 1
    if _projection is not None:
      _projection.finish(new_actuators.torque)
    return new_actuators, can_sends
