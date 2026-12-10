import math
import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.gen2_accel_smoothing import AccelSmoother
from opendbc.car.mazda.values import CarControllerParams, Buttons, MazdaSafetyFlags
from openpilot.common.realtime import ControlsTimer as Timer, DT_CTRL
from opendbc.car.mazda.bradley import stalk_experimental_enabled  # Bradley's menu
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState

# crossfade duration between stock MRCC and openpilot long, ramped linearly with speed
TRANSITION_TIME_MIN = 0.5  # s at standstill, and the floor once the lead penalty is applied
TRANSITION_TIME_SLOPE = (3.0 - TRANSITION_TIME_MIN) / (55.0 * CV.MPH_TO_MS)  # s per m/s, so 3s at 55mph
# the crossfade shortens as the lead closes in: nothing at a 2s gap, 3s off at 0.5s or less
LEAD_PENALTY_HEADWAY = [0.5, 2.0]  # s of headway to the lead
LEAD_PENALTY = [3.0, 0.0]  # s off the crossfade
# an approaching lead hands over inside either threshold.
LEAD_ENGAGE_HEADWAY = 0.9  # s of headway
LEAD_ENGAGE_TTC = 12.0  # s to impact
# Bradley's menu: and stays handed over until the lead is clearly clear of both, for LEAD_HOLD_S. Without this,
# following at ~0.9 s (MRCC's own closest gap) or a lead track flickering across a threshold walked the crossfade
# up and down between two commands that disagree, which the driver feels as a restless, bumpy pedal.
LEAD_RELEASE_HEADWAY = 1.2  # s of headway
LEAD_RELEASE_TTC = 18.0  # s to impact
LEAD_HOLD_S = 2.0
# a closing lead is urgent and crossfades in at half the time; one that is merely close, with
# nothing else asking for openpilot, takes half again as long
LEAD_TTC_TRANSITION_SCALE = 0.5
LEAD_HEADWAY_TRANSITION_SCALE = 1.5
# the most jerk the crossfade itself may add to the command, so two controllers that disagree
# hand over slowly while two that agree still swap at transition_time
BLEND_JERK_MAX = 1.2  # m/s^3
# MRCC brake floor: MRCC counts as braking past this, and a lead as closing past this
MRCC_BRAKING_MIN = 0.1  # m/s^2
LEAD_CLOSING_MIN = 0.3  # m/s
# Launch from a standstill under openpilot long. The car takes RESUME as "go" only with a real accel request
# beside it: MRCC S&G (stock ACCEL_CMD + the comma's RESUME) pulls away, while openpilot's first request out of a
# stop (still easing up from its stopping command, and a gentle first plan) got a chime and no movement. From the
# frame openpilot says go until the car is rolling, the command is at least LAUNCH_MIN_ACCEL, or MRCC's own
# pull-away when that is stronger (capped), whichever openpilot's own request doesn't already exceed.
LAUNCH_MIN_ACCEL = 0.5  # m/s^2
LAUNCH_MAX_ACCEL = 1.5  # m/s^2, cap on taking MRCC's pull-away
LAUNCH_END_SPEED = 1.0  # m/s: rolling, openpilot's own request carries on
LAUNCH_MAX_S = 2.0  # s of rolling below LAUNCH_END_SPEED before openpilot's own request carries on alone
# ACCEL_CMD counts per m/s^2
ACCEL_CMD_SCALE = 200
# Long stops under openpilot long. The car's own MRCC resumes by itself only within ~3 s of stopping; after that it
# waits for RES (the comma's RESUME bit stands in for the button) or the accelerator. Reported: short stops pull away,
# long ones chime and stay put, while MRCC S&G (the same RESUME, beside MRCC's own pull-away) goes. Three differences:
#  - the first ACC message with RESUME carried openpilot's request from before the launch floor (~0): the floor keyed
#    off the RESUME already sent, one message late. A press now goes out only once the floor has been in an ACC
#    message (LAUNCH_ARM_FRAMES), so every press carries a real request;
#  - RESUME then stayed set for as long as openpilot said go: one long press. A go that hasn't moved the car after
#    RESUME_PRESS_S lets go for RESUME_GAP_S and presses again, for up to LAUNCH_GIVE_UP_S;
#  - HOLD stopped after 6 s, handing the stop to the car's own stop hold. Under openpilot long it lasts the whole stop.
# Blended / openpilot only (holds_whole_stop); MRCC S&G and MRCC are unchanged.
RESUME_PRESS_S = 1.5
RESUME_GAP_S = 0.25
LAUNCH_ARM_FRAMES = 3  # 100 Hz frames of floor before RESUME: the ACC message goes out at 50 Hz
LAUNCH_GIVE_UP_S = 10.0  # s of pressing at a standstill; then it's the driver's (gas or RES)
LAUNCH_STUCK_LOG_S = 2.0  # one log line per go that hasn't moved the car by then, for the drive log

class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_torque_last = 0
    self.ti_apply_torque_last = 0
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.brake_counter = 0
    self.ccp = CarControllerParams(CP)
    self.hold_timer = Timer(6.0)
    self.hold_delay = Timer(.5) # delay before we start holding as to not hit the brakes too hard
    self.resume_timer = Timer(0.5)
    self.resume_last = False  # the RESUME bit last sent (the ACC message goes out at 50 Hz)
    self.launch_frames = 0
    self.accel_smoother = AccelSmoother(DT_CTRL)
    self.rolling_frames = 0  # frames of this launch spent rolling below LAUNCH_END_SPEED
    self.openpilot_launch = False  # openpilot has the pedals for this go (the launch floor applies)
    self.driver_go = False  # this go at a standstill is the driver's (gas, RES, override): never delayed
    from opendbc.car.mazda.bradley import holds_whole_stop  # Bradley's menu
    self.hold_whole_stop = holds_whole_stop(CP)  # Bradley's menu: HOLD for the whole stop under openpilot long
    self.go_frames = 0  # 50 Hz frames of "go" at a standstill
    self.stuck_logged = False
    self.stop_log_frames = 0  # Bradley: 50 Hz frames stopped under openpilot long, for the standstill trace
    self.cancel_delay = Timer(0.07) # 70ms delay to try to avoid a race condition with stock system
    self.acc_filter = FirstOrderFilter(0.0, .1, DT_CTRL, initialized=False)
    self.long_active_last = False
    # the toggle restarts openpilot, so it is read once here
    self.blended_acc = CP.openpilotLongitudinalControl and Params().get_bool("BlendedACC")
    # Bradley's menu: Blended stops and pull-aways as mazda-frogpilot's Blended does them (BLENDED_FROGPILOT_STOP).
    # 2026-12-09: Blended chimed at a long stop and stayed put, with the comma and the car both asking to go, while
    # mazda-frogpilot pulls away. Its Blended sends MRCC's own ACCEL_CMD at a standstill, HOLD for the first 6 s
    # only, and RESUME for as long as the go lasts; this tree sent openpilot's command, HOLD for the whole stop, and
    # RESUME in timed presses.
    from opendbc.car.mazda.bradley import blended_frogpilot_stop_enabled  # Bradley's menu
    self.frogpilot_stop = bool(self.blended_acc and blended_frogpilot_stop_enabled())  # Bradley's menu
    if self.frogpilot_stop:  # Bradley's menu
      self.hold_whole_stop = False  # Bradley's menu
    self.lead_d_filter = FirstOrderFilter(0.0, .075, DT_CTRL, initialized=False)
    self.lead_v_filter = FirstOrderFilter(0.0, .075, DT_CTRL, initialized=False)
    self.lead_distance = 0.0
    self.lead_velocity = 0.0
    # factor for blending stock MRCC and openpilot long. 0 is fully stock, 1 is fully openpilot
    self.blend_coeff = 0.0
    self.lead_hold_frames = 0  # Bradley's menu: a lead handover holds until the lead is clear for LEAD_HOLD_S
    # seconds for a full crossfade in either direction; recomputed every cycle
    self.transition_time = TRANSITION_TIME_MIN


  def press_waits_for_floor(self) -> bool:
    """Bradley's menu, openpilot's go at a standstill: whether RESUME is up right now. Down until the launch floor has
    gone out in an ACC message, then pressed for RESUME_PRESS_S, released for RESUME_GAP_S, pressed again..., and left
    up after LAUNCH_GIVE_UP_S. Always False outside holds_whole_stop: the original one long press."""
    if not self.hold_whole_stop or self.driver_go or not self.openpilot_launch:
      return False
    if self.launch_frames < LAUNCH_ARM_FRAMES or self.launch_frames >= LAUNCH_GIVE_UP_S / DT_CTRL:
      return True
    period = round((RESUME_PRESS_S + RESUME_GAP_S) * 50)
    return self.go_frames % period >= round(RESUME_PRESS_S * 50)

  def _trace_standstill(self, CC, CS, hold, resume) -> None:
    """Bradley: a drive-log line 3 s into every stop under openpilot long, then every 10 s, and one as it ends. It
    shows whether openpilot is asking to go and what the radar and the comma are each sending, which is what tells a
    planner that never says go from a car that won't answer it. 50 Hz (called from the ACC block)."""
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
                       self.blend_coeff, getattr(CS, "op_crawl", None), CS.acc.get("ACCEL_CMD"), hold, resume,
                       CS.acc.get("ACC_ENABLED"), stock.get("ACCEL_CMD"), stock.get("HOLD"), stock.get("RESUME"),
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
    # card surfaces radarState's leadOne and the resolved experimental mode (after conditional
    # experimental/chill arbitration) on CS, so opendbc stays free of messaging
    experimental_mode = bool(getattr(CS, "openpilot_experimental_mode", False))
    lead_status = bool(getattr(CS, "openpilot_lead_status", False))  # whether lead is valid
    if lead_status:
      self.lead_distance = self.lead_d_filter.update(float(getattr(CS, "openpilot_lead_d_rel", 0.0)))  # relative distance in meters
      self.lead_velocity = self.lead_v_filter.update(float(getattr(CS, "openpilot_lead_v_rel", 0.0)))  # relative velocity in m/s

    can_sends = []

    apply_torque = 0
    ti_apply_torque = 0

    if CC.latActive:
      # calculate steer and also set limits due to driver torque
      new_torque = int(round(CC.actuators.torque * self.ccp.STEER_MAX))
      if _projection is not None:
        _projection.input(new_torque, self.ccp.STEER_MAX, self.apply_torque_last, CS.out.steeringTorque, self.ccp, limiter='driver')
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last,
                                                      CS.out.steeringTorque, self.ccp)
      if self.CP.flags & MazdaSafetyFlags.TORQUE_INTERCEPTOR:
        if CS.ti_lkas_allowed:
          ti_new_torque = int(round(CC.actuators.steer * self.ccp.STEER_MAX))
          ti_apply_torque = apply_driver_steer_torque_limits(ti_new_torque, self.ti_apply_steer_last,
                                                    CS.out.steeringTorque, self.ccp)

    if getattr(CS, "stock_cruise", False):  # Bradley's menu: stock MRCC is the car alone, openpilot doesn't steer
      apply_torque = ti_apply_torque = 0
    self.apply_torque_last = apply_torque
    self.ti_apply_torque_last = ti_apply_torque

    if self.CP.flags & MazdaSafetyFlags.GEN1:
      if CC.cruiseControl.cancel:
        # If brake is pressed, let us wait >70ms before trying to disable crz to avoid
        # a race condition with the stock system, where the second cancel from openpilot
        # will disable the crz 'main on'. crz ctrl msg runs at 50hz. 70ms allows us to
        # read 3 messages and most likely sync state before we attempt cancel.
        self.brake_counter = self.brake_counter + 1
        if self.frame % 10 == 0 and not (CS.out.brakePressed and self.brake_counter < 7):
          # Cancel Stock ACC if it's enabled while OP is disengaged
          # Send at a rate of 10hz until we sync with stock ACC state
          can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
      else:
        self.brake_counter = 0
        if CC.cruiseControl.resume and self.frame % 5 == 0:
          # Mazda Stop and Go requires a RES button (or gas) press if the car stops more than 3 seconds
          # Send Resume button when planner wants car to move
          can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.RESUME))

      # send HUD alerts
      if self.frame % 50 == 0:
        ldw = CC.hudControl.visualAlert == VisualAlert.ldw
        steer_required = CC.hudControl.visualAlert == VisualAlert.steerRequired
        # TODO: find a way to silence audible warnings so we can add more hud alerts
        steer_required = steer_required and CS.lkas_allowed_speed
        can_sends.append(mazdacan.create_alert_command(self.packer, CS.cam_laneinfo, ldw, steer_required))

      if self.CP.openpilotLongitudinalControl:
        hold = False
        if CS.out.standstill:
          hold = self.hold_timer.active()
        else:
          self.hold_timer.reset()

          stock_acc = CS.crz_info["ACCEL_CMD"]
          op_acc = CC.actuators.accel * 1150
          op_acc = max(-1000, min(op_acc, 1000))

          if self.blended_acc:
            if CC.longActive:
              if not self.long_active_last:
                self.acc_filter.initialized = False
              # Hand longitudinal to openpilot only while experimental mode is actually
              # resolved on; otherwise let the stock radar ACC command through.
              target_acc = op_acc if experimental_mode else stock_acc
              raw_acc_output = self.acc_filter.update(target_acc)
            else:
              raw_acc_output = stock_acc
          else:
            raw_acc_output = op_acc

          raw_acc_output = max(-1000, min(raw_acc_output, 1000))
          CS.crz_info["ACCEL_CMD"] = raw_acc_output

        if self.frame % 2 == 0:
          can_sends.extend(mazdacan.create_radar_command(self.packer, self.frame, CC.longActive, CS, hold))

    elif self.CP.flags & MazdaSafetyFlags.GEN2 and getattr(CS, "stock_cruise", False):  # Bradley's menu: stock MRCC
      from opendbc.car.mazda.bradley import stock_cruise_send, report_long_owner  # Bradley's menu
      acc_sends, sent_accel = stock_cruise_send(self, self.packer, CS, Timer.interval(2))  # Bradley's menu
      can_sends.extend(acc_sends)  # Bradley's menu
      report_long_owner(self.CP, CS, CC, 0.0, self.blended_acc)  # Bradley's menu

    elif self.CP.flags & MazdaSafetyFlags.GEN2:
      blended_acc = self.blended_acc

      # how far apart the two commands are, in m/s^2, while there is a command to write
      acc_gap = None

      if not CC.longActive:
        self.accel_smoother.reset()
        self.launch_frames = self.rolling_frames = 0  # a launch never carries across a disengage
      if self.CP.openpilotLongitudinalControl and CC.longActive:
        stock_acc = CS.acc["ACCEL_CMD"]
        op_accel = self.accel_smoother.update(float(CC.actuators.accel), CC.actuators.longControlState, CS.out.vEgo)
        op_acc = (op_accel * ACCEL_CMD_SCALE) + 2000
        # stock reads a 4000 sentinel until MRCC engages, which is no request to measure against
        if CS.acc["ACC_ENABLED"]:
          acc_gap = abs(op_acc - stock_acc) / ACCEL_CMD_SCALE

        if blended_acc:
          # Built from last cycle's coefficient, so a status change lands on the next
          # cycle instead of stepping the command partway through this one.
          if self.blend_coeff > 0:
            CS.acc["ACCEL_CMD"] = (self.blend_coeff * op_acc) + ((1 - self.blend_coeff) * stock_acc)
            # While MRCC is braking for a lead that is closing, taking over must never brake less than MRCC
            # does: openpilot's shorter gap could read the same moment as room to spare and ease off, which
            # the driver feels as a surge toward a stopping car. Not in the crawl zone (openpilot owns the
            # stops) and not on the 4-bar stalk setting (the driver asking for openpilot outright).
            if (CS.acc["ACC_ENABLED"] and lead_status and self.lead_velocity < -LEAD_CLOSING_MIN and
                stock_acc < 2000 - MRCC_BRAKING_MIN * ACCEL_CMD_SCALE and not CS.op_crawl and
                not (CS.distance_setting == 1 and stalk_experimental_enabled())):  # Bradley's menu: STALK_EXPERIMENTAL
              CS.acc["ACCEL_CMD"] = min(CS.acc["ACCEL_CMD"], stock_acc)

        else:
          CS.acc["ACCEL_CMD"] = op_acc

        # Launch: openpilot says go at a standstill, until the car is rolling. The floor comes first; RESUME follows
        # once it has gone out (the hold/resume block below), so the car never sees a press without a real request.
        openpilot_owns = not blended_acc or self.blend_coeff > 0
        going = CC.actuators.longControlState in (LongCtrlState.pid, LongCtrlState.starting)
        if CS.out.standstill and self.rolling_frames > 0:
          self.launch_frames = self.rolling_frames = 0  # stopped again after rolling: the next go is a new launch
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
          CS.acc["ACCEL_CMD"] = max(CS.acc["ACCEL_CMD"], floor)
          if self.frogpilot_stop and CS.acc["ACC_ENABLED"]:  # Bradley's menu
            # MRCC's own pull-away whenever it asks for more than the floor or openpilot (uncapped, as mazda-frogpilot
            # sends it); never less, so a creep-level MRCC request can't undo the floor
            CS.acc["ACCEL_CMD"] = max(CS.acc["ACCEL_CMD"], stock_acc)
        elif not launching:
          self.launch_frames = self.rolling_frames = 0
        if (self.frogpilot_stop and not launching and CS.out.standstill and CS.acc["ACC_ENABLED"] and  # Bradley's menu
            CC.actuators.longControlState == LongCtrlState.stopping):
          # holding at a stop: MRCC's own standstill request, unless openpilot is braking harder (a red light MRCC
          # never stopped for, where MRCC itself would want to go)
          CS.acc["ACCEL_CMD"] = min(CS.acc["ACCEL_CMD"], stock_acc)

        # report the command the car actually gets, stock share included, so carOutput is what
        # longlagd learns from; the 4000 sentinel before MRCC engages is no command at all
        if CS.acc["ACC_ENABLED"]:
          sent_accel = (CS.acc["ACCEL_CMD"] - 2000) / ACCEL_CMD_SCALE

      if blended_acc and self.CP.openpilotLongitudinalControl:
        # Tracked every cycle, engaged or not, so engaging picks up the coefficient the
        # situation calls for rather than whatever was frozen at the last disengage.
        lead_headway = self.lead_distance / max(CS.out.vEgo, 0.1) if lead_status else math.inf

        # An approaching lead is its own reason to hand over, and blends straight to
        # openpilot long rather than switching experimental mode on. Time to impact is
        # infinite while the lead is not closing, which leaves the headway to trigger alone.
        lead_ttc = self.lead_distance / -self.lead_velocity if lead_status and self.lead_velocity < 0 else math.inf

        # The crawl zone (carstate's op_crawl, entered below 6.5 mph) is openpilot's outright: the
        # stops, the standstill and the launches. A launch therefore never changes hands, and the
        # only crawl handover is the one on the way down through the entry speed.
        # The farthest distance setting (4 bars, DISTANCE_SETTING 1) is the driver demanding openpilot long.
        crawl_to_op = CS.op_crawl
        manual_to_op = CS.distance_setting == 1 and stalk_experimental_enabled()  # Bradley's menu: STALK_EXPERIMENTAL
        cem_to_op = experimental_mode
        ttc_to_op = lead_ttc < LEAD_ENGAGE_TTC
        headway_to_op = lead_headway < LEAD_ENGAGE_HEADWAY
        if ttc_to_op or headway_to_op or (self.lead_hold_frames > 0 and lead_status and
                                          (lead_headway < LEAD_RELEASE_HEADWAY or lead_ttc < LEAD_RELEASE_TTC)):
          self.lead_hold_frames = round(LEAD_HOLD_S / DT_CTRL)
        elif self.lead_hold_frames > 0:
          self.lead_hold_frames -= 1
        lead_held = self.lead_hold_frames > 0
        # The driver hasn't answered a red attention alert: openpilot is bringing the car to a stop in its lane (and
        # keeps steering), which only reaches the car if openpilot has the pedals. MRCC would hold the set speed.
        dm_to_op = bool(CC.driverMonitoringEscalation)
        blend_to_op = crawl_to_op or manual_to_op or cem_to_op or ttc_to_op or headway_to_op or lead_held or dm_to_op

        # A closing lead shortens the crossfade whatever else is asking; a close one only
        # lengthens it when it is the sole reason, so it never slows a crawl, manual or CEM handover.
        transition_time = self.transition_time
        if ttc_to_op or dm_to_op:
          transition_time *= LEAD_TTC_TRANSITION_SCALE
        elif headway_to_op and not (crawl_to_op or manual_to_op or cem_to_op):
          transition_time *= LEAD_HEADWAY_TRANSITION_SCALE

        # transition_time sets the fastest crossfade; the jerk cap slows it when the two
        # commands are far apart. A closing lead is urgent and keeps the full rate.
        blend_step = DT_CTRL / transition_time
        if acc_gap and not (ttc_to_op or dm_to_op):
          blend_step = min(blend_step, BLEND_JERK_MAX * DT_CTRL / acc_gap)

        # blend in openpilot long
        if blend_to_op and self.blend_coeff < 1:
          self.blend_coeff += min(blend_step, 1 - self.blend_coeff)

        # blend back out to MRCC. The reason to hand over can drop away in one cycle, but
        # the coefficient still has to decay from wherever it got to.
        elif not blend_to_op and self.blend_coeff > 0:
          self.blend_coeff -= min(blend_step, self.blend_coeff)

        # ramp the crossfade with speed, then shorten it by the lead penalty so a closing
        # gap hands over faster. Never quicker than the floor, however close the lead is,
        # until a closing lead halves it.
        self.transition_time = max(TRANSITION_TIME_MIN + (TRANSITION_TIME_SLOPE * CS.out.vEgo) -
                                   float(np.interp(lead_headway, LEAD_PENALTY_HEADWAY, LEAD_PENALTY)),
                                   TRANSITION_TIME_MIN)

      from opendbc.car.mazda.bradley import mrcc_accel_command  # Bradley's menu
      sent_accel = mrcc_accel_command(self.CP, CS, sent_accel,  # Bradley's menu: MRCC + comma stop-and-go
                                      escalation=bool(CC.driverMonitoringEscalation and CC.longActive))
      from opendbc.car.mazda.bradley import report_long_owner  # Bradley's menu
      report_long_owner(self.CP, CS, CC, self.blend_coeff, blended_acc)  # Bradley's menu: pedal owner for the onroad bar
      resume = False
      hold = False
      if Timer.interval(2): # send ACC command at 50hz
        """
        Without this hold/resum logic, the car will only stop momentarily.
        It will then start creeping forward again. This logic allows the car to
        apply the electric brake to hold the car. The hold delay also fixes a
        bug with the stock ACC where it sometimes will apply the brakes too early
        when coming to a stop.
        """
        if CS.out.standstill: # if we're stopped
          if not self.hold_delay.active(): # and we have been stopped for more than hold_delay duration. This prevents a hard brake if we aren't fully stopped.
            # GEN2 with openpilot long reports no cruise standstill, so cruiseControl.resume never fires,
            # and this tree's LongControl goes straight from stopping to pid (no starting state): the
            # planner leaving stopping is the go signal.
            if ((CC.cruiseControl.resume and CC.actuators.longControlState != LongCtrlState.stopping) or
                CC.cruiseControl.override or CS.out.gasPressed or
                (CC.actuators.longControlState in (LongCtrlState.starting, LongCtrlState.pid)) or CS.acc["RESUME"]): # if we are resuming or overriding, we want to release the brake
              self.go_frames += 1
              self.driver_go = bool(CC.cruiseControl.override or CS.out.gasPressed or CS.acc["RESUME"])
              if not self.press_waits_for_floor():
                self.resume_timer.reset() # reset the resume timer so its active
            else: # otherwise we're holding
              self.go_frames = 0
              self.driver_go = False
              # hold for 6s. This allows the electric brake to hold the car. Bradley's menu: the whole stop
              hold = True if (self.hold_whole_stop and CC.longActive) else self.hold_timer.active()

        else: # if we're moving
          self.hold_timer.reset() # reset the hold timer so its active when we stop
          self.hold_delay.reset() # reset the hold delay
          self.go_frames = 0

        resume = self.resume_timer.active() # stay on for 0.5s to release the brake. This allows the car to move.
        if self.hold_whole_stop and CS.out.standstill and self.go_frames > 0 and self.press_waits_for_floor():
          resume = False  # Bradley's menu: between presses, or the floor isn't out yet
        if self.go_frames >= LAUNCH_STUCK_LOG_S * 50 and not self.stuck_logged:
          self.stuck_logged = True
          try:  # the drive log only: never let it reach the ACC message
            stock = getattr(getattr(CS, "cp", None), "vl", {}).get("ACC", {})
            carlog.warning("mazda gen2: go at a standstill hasn't moved the car: state=%s accel_cmd=%s stock_accel_cmd=%s "
                           "acc_enabled=%s stock_hold=%s stock_resume=%s resume=%s hold_whole_stop=%s long_active=%s",
                           CC.actuators.longControlState, CS.acc["ACCEL_CMD"], stock.get("ACCEL_CMD"), CS.acc["ACC_ENABLED"],
                           stock.get("HOLD"), stock.get("RESUME"), resume, self.hold_whole_stop, CC.longActive)
          except Exception:
            pass
        elif self.go_frames == 0:
          self.stuck_logged = False
        self.resume_last = resume
        self._trace_standstill(CC, CS, hold, resume)  # Bradley: the drive log only
        if not self.CP.openpilotLongitudinalControl:  # Bradley's menu: MRCC-only passes stock HOLD/RESUME through
          hold, resume = bool(CS.acc["HOLD"]), bool(CS.acc["RESUME"])  # Bradley's menu
        can_sends.append(mazdacan.create_acc_cmd(self.packer, CS.acc, hold, resume))


    # send steering command
    steering_msgs = mazdacan.create_steering_control(self.packer, self.CP,
                                                     self.frame, apply_torque, CS.cam_lkas)
    can_sends.extend(steering_msgs)
    # The projection describes one exact torque encoding per configuration: the stock CAM_LKAS on plain GEN1, and the
    # GEN2 EPS_LKAS (LKAS_REQUEST = apply_torque, two's complement) to the CX-30's interceptor. GEN1 interceptor, GEN3
    # and FSC-less configurations send something else and stay unobserved.
    if _projection is not None and steering_msgs:
      if int(self.CP.flags) == int(MazdaSafetyFlags.GEN1):
        _projection.emit('mazda.CAM_LKAS', apply_torque, CC.latActive, steering_msgs[0])
      elif int(self.CP.flags) == int(MazdaSafetyFlags.GEN2):
        _projection.emit('mazda.EPS_LKAS', apply_torque, CC.latActive, steering_msgs[0])

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = apply_torque / self.ccp.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque
    if sent_accel is not None:
      new_actuators.accel = sent_accel

    self.long_active_last = CC.longActive
    self.frame += 1
    Timer.tick()
    if _projection is not None:
      _projection.finish(new_actuators.torque)
    return new_actuators, can_sends
