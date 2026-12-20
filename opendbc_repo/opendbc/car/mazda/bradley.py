"""Bradley's menu: CX-30 (GEN2) settings layered over 27jwong's mazda-starpilot.

Steering profiles: 27jwong / MoreTore StarPilot-dev / mazda-frogpilot / Advanced FrogPilot / Claude /
OP 1.0 / Scarab. Long tune ON = 27jwong, OFF = MoreTore (same in
both MoreTore branches).

Everything lives in this file so merges from 27jwong/openpilot mazda-starpilot touch it as little as
possible. Hooks into his code are single lines tagged "Bradley's menu":
  - opendbc/car/mazda/interface.py, end of _get_params:  return apply_car_params(candidate, ret)
  - opendbc/car/mazda/interface.py, end of the module:   apply_torque_curve(NON_LINEAR_TORQUE_PARAMS)
  - opendbc/car/mazda/carcontroller.py, before the ACC send block: stock ACCEL_CMD in MRCC + stop-and-go mode
  - opendbc/car/mazda/carcontroller.py, before create_acc_cmd: stock HOLD/RESUME in MRCC mode
  - opendbc/car/mazda/carcontroller.py, after the MRCC + S&G hook: who has the pedals, for the onroad bar
  - opendbc/car/mazda/carcontroller.py, __init__ and the GEN2 hold/resume block: HOLD for the whole stop and repeated
    RESUME presses under openpilot long (holds_whole_stop)
  - starpilot/ui/onroad.py, after the large status edge:  the pedal-owner bar along the bottom edge
  Advanced FrogPilot and Claude (advanced_frogpilot_active), FrogPilot's steering pipeline:
  - selfdrive/controls/lib/latcontrol_torque.py, __init__ and top of update: FrogPilot's torque controller
  - selfdrive/controls/controlsd.py, after the desired curvature is final: FrogPilot's plain curvature path
  - selfdrive/modeld/modeld.py, lat delay / action time / action smoothing: FrogPilot's model action
  - selfdrive/locationd/lagd.py, learner speed and published delay: FrogPilot's delay rule; Scarab's fixed delay
  Scarab: selfdrive/controls/lib/latcontrol_torque.py, __init__ (and openpilot10's): the calm constants
  Claude runs the same pipeline (FROGPILOT_PIPELINE), with its own values.
  Learned values per profile and the settings in effect (starpilot/bradley/__init__.py drive_start):
  - selfdrive/car/card.py, before CarParams is written
  Ghost Mode, the status row, the onroad steering column and lookahead bar: hook lists in starpilot/bradley/*.py
  - starpilot/longitudinal/vehicle_policy.py:            mazda_gen2_policy_for is imported from here
  - starpilot/ui/runtime_app.py:                         the menu on the Toggles page
  Follow distance from the car's bars (FOLLOW_FROM_CAR), openpilot/starpilot/bradley/follow_distance.py:
  - selfdrive/car/card.py, after the Mazda companion is composed
  Stock MRCC by gesture (STOCK_CRUISE_GESTURE, StockCruiseGesture below):
  - opendbc/car/mazda/carstate.py, end of update_gen2: the gesture
  - opendbc/car/mazda/carcontroller.py, ahead of the GEN2 block: the radar's ACC message sent on untouched
  - starpilot/ui/onroad.py, beside the pedal-owner bar: the STOCK MRCC label
  Low-Speed Close Follow (CLOSE_FOLLOW), openpilot/starpilot/longitudinal/bradley_close_follow.py:
  - selfdrive/controls/lib/longitudinal_planner.py, __init__, the mpc.update call and the experimental candidate
  - selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py, update: the follow time and the lead obstacle
If a merge drops a hook, the matching setting silently stops working, so re-check them after merging.

Settings live in a JSON file next to the params directory rather than as Params keys: this branch ships
a prebuilt params library, and new keys would need a native rebuild to exist. They are read when the car
interface is built, so a change takes effect on the next onroad start.
"""
import json
import os
import tempfile
import time
from functools import cache

from opendbc.car.mazda.gen2_longitudinal import policy_for as _jwong_gen2_policy_for
from opendbc.car.mazda.values import CAR

# 2285/2179 wheel speed correction for his oversized tires
TIRE_CORRECTION = "JwongTireCorrection"
# steering profile: steer delay, torque curve, torque tune, centerToFront, steer at standstill
LATERAL_PROFILE = "LateralProfile"
JWONG, MORETORE, FROGPILOT = "27jwong", "moretore", "frogpilot"
# FrogPilot's car values plus FrogPilot's steering pipeline (starpilot/lateral/bradley_frogpilot.py)
ADVANCED_FROGPILOT = "advanced_frogpilot"
# mazda-frogpilot's pipeline and values, adjusted from Bradley's own drives (see LATERAL_PROFILE_VALUES[CLAUDE])
CLAUDE = "claude"
# the "openpilot 1.0" profile: Scarab steers and drives the way upstream openpilot 1.0 wires it, with the CX-30's tune.
# Switching it on moves the lateral tune to Scarab and driver monitoring to OP 1.0's; either can then be changed and the
# profile stays on. Switching it off puts back the tune and policy from before, unless they were changed meanwhile.
# While on, load() reports openpilot longitudinal; choosing an MRCC gas/brake mode switches it off.
OPENPILOT_10 = "BradleyOpenpilot10"
# what the switch moved away from, put back when it is switched off; and the version of these rules a file was saved
# under (files saved before it locked the tune to OP 1.0 while on, so they read as OP 1.0 tune and monitoring)
TUNE_BEFORE_OP10, DM_BEFORE_OP10, OP10_RULES = "BradleyTuneBeforeOp10", "BradleyDmBeforeOp10", "BradleyOp10Rules"
OP10_RULES_VERSION = 3  # 2: the tune can be changed while on; 3: the switch selects Scarab instead of OP 1.0
# openpilot 1.0 Learning Mode: upstream's controller applies torqued's learned values on the CX-30 too (upstream does on
# its own torqued brands only). On a Mazda torqued learns friction alone (torqued.FRICTION_ONLY_CARS): the lat-accel
# factor and offset stay the tune's. Steer delay, steer ratio and alignment are learned either way. Read at drive start.
OP10_LEARNING = "BradleyOp10Learning"
# openpilot 1.0 Calm Steering Tune (cx30-steering-handoff.md): raises friction threshold 0.2 -> 0.25,
# lowers JERK_GAIN 0.3 -> 0.2, lowers LP_FILTER_CUTOFF_HZ 1.2 -> 0.6 in OP 1.0 latcontrol_torque only.
# Off by default; shared FRICTION_THRESHOLD and all other cars/profiles are unchanged. Read at drive start.
OP10_CALM_TUNE = "BradleyOp10CalmTune"
# Optional OP 1.0 curve slowdown (cx30-steering-handoff.md): lowers OP 1.0 planner CurveSpeed threshold 2.8 -> 1.6 m/s^2.
OP10_CURVE_SLOWDOWN = "BradleyOp10CurveSlowdown"
OP10 = "openpilot10"  # its lateral profile: the car values, and its own learned-value slot
# Scarab: OP10's values plus everything cx30-steering-handoff.md measured for the Scarab model: the three calm
# constants of OP10_CALM_TUNE and a fixed total steer delay. The openpilot 1.0 switch selects it.
SCARAB = "scarab"
LATERAL_PROFILES = (JWONG, MORETORE, FROGPILOT, ADVANCED_FROGPILOT, CLAUDE, OP10, SCARAB)
PROFILE_LABELS = {JWONG: "27jwong", MORETORE: "MoreTore", FROGPILOT: "FrogPilot", ADVANCED_FROGPILOT: "Adv. FP",
                  CLAUDE: "Claude", OP10: "OP 1.0", SCARAB: "Scarab"}
# gen2_longitudinal.py: PI gains, output shaping and standstill go-delay
GEN2_LONG_TUNE = "JwongGen2LongTune"
# MRCC drives longitudinal alone; openpilot steers only. Blended vs openpilot-only stays on BlendedACC.
MRCC_ONLY = "MrccOnly"
# MRCC's acceleration request goes to the car unmodified, but openpilot longitudinal stays registered so the
# comma's standstill hold / pull-away logic still runs (MoreTore mazda-frogpilot's behaviour with alpha long off)
MRCC_SNG = "MrccStopAndGo"
# planner: a car-length gap in slow traffic, stops that land on target, and experimental mode not holding a gap open
# behind a moving car (openpilot/starpilot/longitudinal/bradley_close_follow.py). Read when the planner starts.
CLOSE_FOLLOW = "BradleyCloseFollow"
# openpilot's driving personality follows the car's distance bars (openpilot/starpilot/bradley/follow_distance.py).
# Read live by card.
FOLLOW_FROM_CAR = "BradleyFollowFromCar"
# Blended: MRCC owns the standstill the way mazda-frogpilot's Blended does (its ACCEL_CMD at the stop and the pull-away,
# HOLD for the first 6 s, RESUME held for as long as the go lasts). Read when card starts.
BLENDED_FROGPILOT_STOP = "BradleyBlendedFrogpilotStop"
# 4 bars on the distance stalk demands experimental mode and blends straight to openpilot long (27jwong's behaviour).
# OFF: 4 bars is just the farthest gap. Read when card starts.
STALK_EXPERIMENTAL = "BradleyStalkExperimental"
# MRCC button, then Cancel twice: stock radar cruise until MRCC is turned off (StockCruiseGesture below). Read live.
STOCK_CRUISE_GESTURE = "BradleyStockCruiseGesture"
# onroad display additions (the pedal-owner bar); OFF draws exactly what StarPilot draws
BRADLEY_DISPLAY = "BradleyDisplay"
# Network > Advanced: the device contacts no comma.ai server (starpilot/bradley/ghost.py). Read at boot.
GHOST_MODE = "GhostMode"
# onroad: a column beside the developer sidebar with learned values and steering-correction counts. Read live.
STEER_COLUMN = "BradleySteerColumn"
# onroad: the car's distance bars beside openpilot's following-distance bars (bottom left). Read live.
CAR_BARS = "BradleyCarBars"
# onroad: one small line at the top of the screen with the tune, gas/brake mode and following settings. Read live.
INFO_LINE = "BradleyInfoLine"
# onroad: a white bar across the path where the steering controller looks ahead to (the model's action time). Read live.
LOOKAHEAD_BAR = "BradleyLookaheadBar"

# driver monitoring policy (read by dmonitoringd when a drive starts):
#   starpilot: this branch's upstream policy. Camera alerts at 5 / 8 / 13 s of distraction, wheel-touch at 5 / 15 / 25 s;
#              2 red alerts (or one unanswered) lock openpilot out for 1, 5, 15, then 30 minutes, kept across drives.
#   frogpilot: mazda-frogpilot's older policy. Camera alerts at 3 / 5 / 11 s, wheel-touch at 15 / 24 / 30 s; no alerts at
#              a standstill (not below 10 km/h); 3 red alerts or 30 s of red lock out for the rest of that drive only.
#   relaxed:   camera alerts at 8 / 13 / 20 s, wheel-touch at 30 / 45 / 60 s, lockout as frogpilot.
# Every policy keeps the camera, the red "disengage" alert and the slowdown when red goes unanswered.
DRIVER_MONITORING = "BradleyDriverMonitoring"
#   openpilot10: upstream openpilot 1.0's own policy and process (starpilot/bradley/openpilot10/dmonitoringd.py),
#              always-on sleep detection included. The openpilot 1.0 switch selects it; it can be chosen either way.
DM_STARPILOT, DM_FROGPILOT, DM_RELAXED, DM_OP10 = "starpilot", "frogpilot", "relaxed", "openpilot10"
DM_POLICIES = (DM_STARPILOT, DM_FROGPILOT, DM_RELAXED, DM_OP10)
DM_LABELS = {DM_STARPILOT: "StarPilot", DM_FROGPILOT: "FrogPilot", DM_RELAXED: "Relaxed", DM_OP10: "OP 1.0"}

DEFAULTS = {
  DRIVER_MONITORING: DM_FROGPILOT,
  TIRE_CORRECTION: False,
  LATERAL_PROFILE: ADVANCED_FROGPILOT,
  GEN2_LONG_TUNE: True,
  MRCC_ONLY: False,
  MRCC_SNG: False,
  CLOSE_FOLLOW: False,
  STALK_EXPERIMENTAL: False,
  BLENDED_FROGPILOT_STOP: True,
  FOLLOW_FROM_CAR: True,
  STOCK_CRUISE_GESTURE: True,
  BRADLEY_DISPLAY: False,
  GHOST_MODE: True,
  STEER_COLUMN: True,
  LOOKAHEAD_BAR: True,
  INFO_LINE: True,
  CAR_BARS: True,
  OPENPILOT_10: False,
  OP10_LEARNING: False,
  OP10_CALM_TUNE: False,
  OP10_CURVE_SLOWDOWN: False,
}
# on/off lateral toggles used before 2026-12-02 (True = 27jwong, False = MoreTore)
LEGACY_LATERAL_KEYS = ("JwongLateralTune", "JwongSteerDelay")

# CX-30 steering profiles. Both MoreTore branches use the same torque curve with no offset term (a, b, c, d=0).
MORETORE_TORQUE_CURVE = (4.68689, 0.79999, 0.18244, 0.0)
LATERAL_PROFILE_VALUES = {
  # 27jwong mazda-starpilot: his interface.py values, his own curve with its small offset, and override.toml's
  # lat-accel factor and friction. Upstream's CX-30 values differ, so they are listed here rather than inherited.
  JWONG: dict(steer_actuator_delay=0.25, torque_curve=(6.69417, 0.71168, 0.21504, 0.02331), lat_accel_factor=1.45,
              friction=0.33, center_to_front_ratio=0.41, steer_at_standstill=True),
  # MoreTore StarPilot-dev (2026-09-13)
  MORETORE: dict(steer_actuator_delay=0.5, torque_curve=MORETORE_TORQUE_CURVE, lat_accel_factor=1.45, friction=0.238,
                 center_to_front_ratio=0.38, steer_at_standstill=True),
  # MoreTore / ShibeTemple mazda-frogpilot (f0526a2): override.toml [1.45, 3.0, 0.33], steerAtStandstill unset
  FROGPILOT: dict(steer_actuator_delay=0.335, torque_curve=MORETORE_TORQUE_CURVE, lat_accel_factor=1.45, friction=0.33,
                  center_to_front_ratio=0.41, steer_at_standstill=False),
}
LATERAL_PROFILE_VALUES[ADVANCED_FROGPILOT] = LATERAL_PROFILE_VALUES[FROGPILOT]
# Claude: mazda-frogpilot's steering pipeline (the Adv. FP code path) with mazda-frogpilot's values, plus a starting
# steer ratio of 18.5. Revised 2026-12-04 after an 82-minute drive on the first Claude tune (StarPilot's controller,
# delay 0.35, friction 0.20, a filtered friction term). That tune was worse than mazda-frogpilot itself, and the Mazda
# torque rate limit (8000 max, +45 / -80 per 10 ms) is the same on both branches, so the difference is in the software:
#  - mazda-frogpilot's controller drives P, I and friction toward the *future* target (where the car should be one
#    delay from now); StarPilot's corrects toward the *present* one. With a torque ramp that needs 1.8 s to reach full
#    torque, starting earlier matters: the first Claude tune's signature was late into curves, then a sharp catch-up.
#  - kp 1.0 plus a low-speed boost and ki 0.3 (StarPilot 0.8-2.0 and 0.15), friction 0.33 (0.48 m/s^2 of push)
#  - the model's curvature with 0.1 s smoothing and none of StarPilot's lane-change, turn-assist or centering layers
#  - one learned delay for all speeds, learning from 15 m/s
# Steer ratio: paramsd learned 17.3-18.5 on every drive against the 15.5 default, so Claude starts there; it is the
# only value that differs from Adv. FP until a drive on this pipeline says otherwise. The driving model is not a
# difference: Bradley runs Dark Souls v2 on both branches.
LATERAL_PROFILE_VALUES[CLAUDE] = dict(LATERAL_PROFILE_VALUES[FROGPILOT], steer_ratio=18.5)
# OP 1.0: FrogPilot's values, steer delay 0.37 s. From a 31-minute drive on the profile (2026-12-16): torque sent
# turned into lateral acceleration after 0.37-0.39 s, and lagd's partial estimate was 0.569 - 0.2 = 0.369 s. A new
# delay drops only lagd's saved state, which had not finished (2% at the time).
# Friction stays locked at 0.33: upstream's controller applies torqued's learned values only to its own torqued brands
# (openpilot10/controlsd.py UPSTREAM_TORQUED_CARS), never a Mazda, so 0.33 steered that whole drive (torqued's 0.20 was
# logged, not used). Near center it tracked to 0.03 m/s^2 (median) with no oscillation, and small requests already
# reached only 0.8 of what was asked: less friction would take authority away exactly there. The 1.45 lat-accel factor
# fit the curves. Both also form torqued's restore key (get_restore_key), so they keep its saved values.
LATERAL_PROFILE_VALUES[OP10] = dict(LATERAL_PROFILE_VALUES[FROGPILOT], steer_actuator_delay=0.37)
# Scarab (2026-12-19): the same car values, steered with a fixed total delay. 0.36 s is the shortest delay at which the
# car reached its target on time; shorter arrived late, and above 0.5 s it wobbled 35-45% more in curves. lagd still
# learns, but publishes this value to both modeld and the controller (lateral/bradley_frogpilot.py lagd_publish), so
# steer_actuator_delay only sets what the learner starts from. The Developer "Actuator delay" setting still wins.
LATERAL_PROFILE_VALUES[SCARAB] = dict(LATERAL_PROFILE_VALUES[OP10], fixed_delay=0.36, calm=True)
# A tune's learned torque and per-speed delays are dropped once when its revision changes
# (starpilot/lateral/bradley_learned.py); its learned delay (0.36 s by the end of Bradley's last drive) is kept
PROFILE_REVISIONS = {CLAUDE: 2}
# tunes that run mazda-frogpilot's lateral pipeline (starpilot/lateral/bradley_frogpilot.py)
FROGPILOT_PIPELINE = (ADVANCED_FROGPILOT, CLAUDE)
DEFAULT_STEER_RATIO = 15.5  # the CX-30's, for tunes that do not set their own


def profile_baseline(profile: str) -> dict:
  """Offline values a profile starts from: steer delay (before lagd's +0.2), lat-accel factor, friction, steer ratio."""
  values = LATERAL_PROFILE_VALUES.get(profile, LATERAL_PROFILE_VALUES[JWONG])
  return {"steer_actuator_delay": values["steer_actuator_delay"], "lat_accel_factor": values["lat_accel_factor"],
          "friction": values["friction"], "steer_ratio": values.get("steer_ratio", DEFAULT_STEER_RATIO),
          "fixed_delay": values.get("fixed_delay")}


def settings_path() -> str:
  root = os.environ.get("PARAMS_ROOT") or ("/data/params" if os.path.isfile("/AGNOS") else
                                           os.path.join(os.path.expanduser("~"), ".comma", "params"))
  return os.path.join(os.path.dirname(root.rstrip("/")) or root, "bradley_menu.json")


def load() -> dict:
  """The settings in effect."""
  settings = _stored()
  if settings[OPENPILOT_10]:
    settings.update({MRCC_ONLY: False, MRCC_SNG: False, CLOSE_FOLLOW: False, STALK_EXPERIMENTAL: False,
                     GEN2_LONG_TUNE: False})
  return settings


def _stored() -> dict:
  settings = dict(DEFAULTS)
  try:
    with open(settings_path()) as f:
      stored = json.load(f)
    for k in LEGACY_LATERAL_KEYS:
      if k in stored and LATERAL_PROFILE not in stored:
        settings[LATERAL_PROFILE] = JWONG if stored[k] else MORETORE
    for k, v in stored.items():
      if k == LATERAL_PROFILE:
        if v in LATERAL_PROFILES:
          settings[k] = v
      elif k == DRIVER_MONITORING:
        if v in DM_POLICIES:
          settings[k] = v
      elif k == TUNE_BEFORE_OP10:
        if v in LATERAL_PROFILES:
          settings[k] = v
      elif k == DM_BEFORE_OP10:
        if v in DM_POLICIES:
          settings[k] = v
      elif k in DEFAULTS:
        settings[k] = bool(v)
    rules = stored.get(OP10_RULES, 0)
    if settings[OPENPILOT_10] and rules < 2:
      # saved while the switch locked the tune and monitoring: it was driving on both, with their learned values
      # (an early build stored OP10 itself as the tune: then there is no other tune to go back to)
      underneath = settings[LATERAL_PROFILE] if settings[LATERAL_PROFILE] != OP10 else DEFAULTS[LATERAL_PROFILE]
      settings[TUNE_BEFORE_OP10], settings[LATERAL_PROFILE] = underneath, OP10
      settings[DM_BEFORE_OP10], settings[DRIVER_MONITORING] = settings[DRIVER_MONITORING], DM_OP10
    if settings[OPENPILOT_10] and rules < 3 and settings[LATERAL_PROFILE] == OP10:
      settings[LATERAL_PROFILE] = SCARAB  # OP 1.0 was the switch's own choice; Scarab is now
  except (OSError, ValueError, TypeError, AttributeError):
    pass
  return settings


def _switch_openpilot10(settings: dict, on: bool) -> None:
  if on == settings[OPENPILOT_10]:
    return
  settings[OPENPILOT_10] = on
  if on:
    settings[TUNE_BEFORE_OP10], settings[LATERAL_PROFILE] = settings[LATERAL_PROFILE], SCARAB
    settings[DM_BEFORE_OP10], settings[DRIVER_MONITORING] = settings[DRIVER_MONITORING], DM_OP10
  else:  # put back what the switch moved, unless the driver chose something else since
    if settings[LATERAL_PROFILE] in (OP10, SCARAB):
      settings[LATERAL_PROFILE] = settings.get(TUNE_BEFORE_OP10) or DEFAULTS[LATERAL_PROFILE]
    if settings[DRIVER_MONITORING] == DM_OP10:
      settings[DRIVER_MONITORING] = settings.get(DM_BEFORE_OP10) or DEFAULTS[DRIVER_MONITORING]


def save(key: str, value) -> None:
  settings = _stored()
  if key == LATERAL_PROFILE:
    if value not in LATERAL_PROFILES:
      raise ValueError(f"unknown lateral profile {value!r}")
    settings[key] = value  # never switches the openpilot 1.0 profile on or off
  elif key == DRIVER_MONITORING:
    if value not in DM_POLICIES:
      raise ValueError(f"unknown driver monitoring policy {value!r}")
    settings[key] = value
  elif key == OPENPILOT_10:
    _switch_openpilot10(settings, bool(value))
  else:
    settings[key] = bool(value)
    if value and key in (MRCC_ONLY, MRCC_SNG):
      _switch_openpilot10(settings, False)  # the profile is openpilot longitudinal
  settings[OP10_RULES] = OP10_RULES_VERSION
  path = settings_path()
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    json.dump(settings, f)
    f.flush()
    os.fsync(f.fileno())
  os.replace(tmp, path)


def apply_car_params(candidate, ret):
  if candidate != CAR.MAZDA_CX_30:
    return ret
  settings = load()

  if not settings[TIRE_CORRECTION]:
    ret.wheelSpeedFactor = 1.0

  profile = LATERAL_PROFILE_VALUES.get(settings[LATERAL_PROFILE])
  if profile is not None:
    ret.steerActuatorDelay = profile["steer_actuator_delay"]
    ret.centerToFront = ret.wheelbase * profile["center_to_front_ratio"]
    ret.steerAtStandstill = profile["steer_at_standstill"]
    if "steer_ratio" in profile:
      ret.steerRatio = profile["steer_ratio"]
    if ret.lateralTuning.which() == 'torque':
      ret.lateralTuning.torque.latAccelFactor = profile["lat_accel_factor"]
      ret.lateralTuning.torque.friction = profile["friction"]

  # MRCC_ONLY leaves openpilot longitudinal registered: the panda passes the radar's message on only while openpilot
  # holds longitudinal permission (with Always On Lateral it must be requested), so without it MRCC would not drive.
  # The controller sends the radar's own command, HOLD and RESUME (mrcc_passthrough, mrcc_only).
  return ret


def apply_torque_curve(curves: dict) -> None:
  """Runs at interface import in every process: controlsd builds its torque map from this dict, not CarParams."""
  for car, (a, b, c, _) in curves.items():
    curves[car] = (a, b, c, 0.0)  # upstream lists an offset and ignores it; only 27jwong's CX-30 curve uses one
  profile = LATERAL_PROFILE_VALUES.get(load()[LATERAL_PROFILE])
  if CAR.MAZDA_CX_30 in curves and profile is not None:
    curves[CAR.MAZDA_CX_30] = profile["torque_curve"]


@cache
def uses_frogpilot_pipeline(profile: str) -> bool:
  return profile in FROGPILOT_PIPELINE


@cache
def _openpilot10_selected() -> bool:
  return bool(load()[OPENPILOT_10])  # read once per process, like the pipeline choice below: a change restarts openpilot


def openpilot10_active(cp) -> bool:
  return cp.carFingerprint == CAR.MAZDA_CX_30 and _openpilot10_selected()


@cache
def _frogpilot_pipeline_selected() -> bool:
  # read once per process, like the torque controller and modeld choose theirs: controlsd asks every frame (100 Hz),
  # and a mid-drive change must not run a mixed pipeline before the restart lands
  return runs_frogpilot_pipeline(load())


def runs_frogpilot_pipeline(settings: dict) -> bool:
  """Whether these settings run mazda-frogpilot's lateral pipeline: Adv. FP and Claude, except in the openpilot 1.0
  profile, which runs upstream's steering code whatever the tune."""
  return uses_frogpilot_pipeline(settings[LATERAL_PROFILE]) and not settings.get(OPENPILOT_10, False)


def learned_torque_applied(settings: dict) -> bool:
  """Whether the CX-30's steering controller applies torqued's learned friction and lat-accel factor with these
  settings. mazda-frogpilot's pipeline never did on a Mazda, and upstream openpilot 1.0 applies them only to its own
  torqued brands, which leave out Mazda (openpilot10.UPSTREAM_TORQUED_CARS): both steer with the tune's values."""
  if settings.get(OPENPILOT_10, False):
    return bool(settings.get(OP10_LEARNING, False))  # openpilot 1.0 Learning Mode
  return not runs_frogpilot_pipeline(settings)


@cache
def _op10_learning_selected() -> bool:
  return bool(load()[OP10_LEARNING])  # read once per process: a change restarts openpilot


def openpilot10_learning(cp) -> bool:
  """The openpilot 1.0 profile's controller applies torqued's learned values on this car (Learning Mode)."""
  return openpilot10_active(cp) and _op10_learning_selected()


@cache
def _op10_calm_tune_selected() -> bool:
  return bool(load()[OP10_CALM_TUNE])  # read once per process: a change restarts openpilot


@cache
def _selected_tune() -> dict:
  # read once per process, like the pipeline choice: a change restarts openpilot
  return LATERAL_PROFILE_VALUES.get(load()[LATERAL_PROFILE], {})


def profile_calm_tune(cp) -> bool:
  """The selected lateral tune itself brings the calmer friction/jerk/LPF constants (Scarab), whichever controller runs."""
  return cp.carFingerprint == CAR.MAZDA_CX_30 and bool(_selected_tune().get("calm"))


def fixed_lateral_delay(cp) -> float | None:
  """The total steer delay the selected tune fixes (Scarab), or None to use the learned one."""
  return _selected_tune().get("fixed_delay") if cp.carFingerprint == CAR.MAZDA_CX_30 else None


def openpilot10_calm_tune(cp) -> bool:
  """The openpilot 1.0 profile's controller uses the calmer friction/jerk/LPF constants on the CX-30."""
  return openpilot10_active(cp) and (_op10_calm_tune_selected() or profile_calm_tune(cp))


@cache
def _op10_curve_slowdown_selected() -> bool:
  return bool(load()[OP10_CURVE_SLOWDOWN])  # read once per process: a change restarts openpilot


def openpilot10_curve_slowdown(cp) -> bool:
  """The openpilot 1.0 planner uses the gentler 1.6 m/s^2 CurveSpeed threshold on the CX-30."""
  return openpilot10_active(cp) and _op10_curve_slowdown_selected()


def _tune_differences(profile: str) -> str:
  mine, op10 = LATERAL_PROFILE_VALUES.get(profile, {}), LATERAL_PROFILE_VALUES[OP10]
  out = []
  for key, label, fmt in (("steer_actuator_delay", "steer delay", "g"), ("friction", "friction", "g"),
                          ("lat_accel_factor", "lat-accel factor", "g")):
    if key in mine and mine[key] != op10[key]:
      out.append(f"{label} {mine[key]:{fmt}} instead of {op10[key]:{fmt}}")
  if mine.get("torque_curve", op10["torque_curve"]) != op10["torque_curve"]:
    out.append("its own torque curve")
  if mine.get("steer_ratio") is not None:
    out.append(f"steer ratio starting at {mine['steer_ratio']:g}")
  return ", ".join(out)


def openpilot10_notes(settings: dict) -> dict[str, tuple[bool, str]]:
  """With the openpilot 1.0 profile on: for each of Bradley's settings, whether it makes openpilot 1.0 drive differently
  from upstream (shown with an asterisk), and a line saying what it does there. Empty with the profile off."""
  if not settings.get(OPENPILOT_10):
    return {}
  notes: dict[str, tuple[bool, str]] = {}
  profile = settings[LATERAL_PROFILE]
  calm_profile = bool(LATERAL_PROFILE_VALUES.get(profile, {}).get("calm"))
  if profile == SCARAB:
    notes[LATERAL_PROFILE] = (True, "Scarab is the OP 1.0 tune plus what was measured with the Scarab model: steer delay " +
                              f"fixed at {LATERAL_PROFILE_VALUES[SCARAB]['fixed_delay']:g} s, friction threshold 0.25, " +
                              "JERK_GAIN 0.2 and a 0.6 Hz jerk filter. Pick OP 1.0 for upstream's own constants and a " +
                              "learned delay.")
  elif profile != OP10:
    differences = _tune_differences(profile)
    notes[LATERAL_PROFILE] = (True, f"openpilot 1.0 steers with the OP 1.0 tune. {PROFILE_LABELS.get(profile, profile)} " +
                              "gives upstream's steering controller different numbers" +
                              (f" ({differences})" if differences else "") + ", not measured with openpilot 1.0." +
                              (" Its FrogPilot steering code does not run here." if uses_frogpilot_pipeline(profile) else ""))
  else:
    notes[LATERAL_PROFILE] = (False, "OP 1.0 is the tune measured with openpilot 1.0.")
  notes[OP10_LEARNING] = ((True, "the steering controller uses torqued's learned friction instead of the tune's " +
                            f"{LATERAL_PROFILE_VALUES.get(profile, LATERAL_PROFILE_VALUES[OP10])['friction']:g}; upstream " +
                            "locks it on a Mazda.") if settings.get(OP10_LEARNING) else
                           (False, "off: friction is the tune's, as upstream steers a Mazda. Steer delay is learned " +
                            "either way" + (", but the Scarab tune steers with its fixed one." if calm_profile else ".")))
  notes[OP10_CALM_TUNE] = (False, "already part of the Scarab lateral tune; this switch only adds it to the other " +
                           "tunes.") if calm_profile else ((True, "friction threshold 0.25, JERK_GAIN 0.2, LPF cutoff 0.6 Hz in OP 1.0 steering " +
                             "controller; calmer torque output, off by default.") if settings.get(OP10_CALM_TUNE) else
                            (False, "off: upstream OP 1.0 constants (friction threshold 0.2, JERK_GAIN 0.3, LPF 1.2 Hz)."))
  notes[OP10_CURVE_SLOWDOWN] = ((True, "CurveSpeed acts at 1.6 m/s^2 instead of 2.8 m/s^2 in OP 1.0 planner.")
                                if settings.get(OP10_CURVE_SLOWDOWN) else
                                (False, "off: upstream CurveSpeed threshold (2.8 m/s^2)."))
  dm = settings[DRIVER_MONITORING]
  notes[DRIVER_MONITORING] = ((True, f"{DM_LABELS.get(dm, dm)} replaces openpilot 1.0's own driver monitoring " +
                               "(upstream's policy and timings).") if dm != DM_OP10 else
                              (False, "OP 1.0 is upstream openpilot 1.0's own monitoring."))
  notes[TIRE_CORRECTION] = ((True, "every openpilot 1.0 process sees the wheel speed x 1.049; upstream uses the car's " +
                             "speed as it is. Right only on 27jwong's tire size: on stock tires openpilot 1.0 thinks " +
                             "you are going about 5% faster than you are.") if settings[TIRE_CORRECTION] else
                            (False, "off: openpilot 1.0 sees the car's own speed, as upstream does."))
  no_effect = "no effect while the openpilot 1.0 Profile is on"
  notes[GEN2_LONG_TUNE] = (False, f"{no_effect}: upstream's own gas/brake controller runs.")
  notes[CLOSE_FOLLOW] = (False, f"{no_effect}: upstream's planner sets the following gap.")
  notes[STALK_EXPERIMENTAL] = (False, f"{no_effect}: 4 bars is the longest following distance (Relaxed).")
  notes[BLENDED_FROGPILOT_STOP] = (False, f"{no_effect}. Blended mode is off in openpilot 1.0 (openpilot keeps gas " +
                                   "and brake, as upstream does), and this only changes Blended's stops. Safe to " +
                                   "leave on: it applies again when you go back to Blended.")
  notes[STOCK_CRUISE_GESTURE] = (False, "does not change how openpilot 1.0 drives: it acts only when you do the " +
                                 "gesture, and then openpilot, 1.0 included, is out for that stretch.")
  notes[FOLLOW_FROM_CAR] = (False, "works the way upstream does: upstream also sets the personality from a car's " +
                            "distance button. openpilot 1.0 follows at 1.45 s in Standard and Relaxed and 1.25 s in " +
                            "Aggressive (1 bar); the planner takes the lowest of the model's, that follow distance's " +
                            "and the set speed's acceleration.")
  display_only = "display only: does not change how openpilot 1.0 drives."
  for key in (BRADLEY_DISPLAY, CAR_BARS, INFO_LINE):
    notes[key] = (False, display_only)
  notes[STEER_COLUMN] = (False, display_only + " Friction and lat-accel factor show as fixed: openpilot 1.0 steers " +
                         "the CX-30 with the tune's values, not the learned ones.")
  notes[LOOKAHEAD_BAR] = (False, display_only + " Drawn where openpilot 1.0's model action is read (the delay in use " +
                          "+ 0.075 s), for every tune.")
  return notes


def advanced_frogpilot_active(cp) -> bool:
  """Adv. FP and Claude: modeld, lagd, controlsd and the torque controller run mazda-frogpilot's lateral pipeline."""
  return cp.carFingerprint == CAR.MAZDA_CX_30 and _frogpilot_pipeline_selected()


@cache
def _mrcc_sng_enabled() -> bool:
  # read once per process: carcontroller calls this every frame, and a mode change restarts openpilot
  settings = load()
  return settings[MRCC_SNG] and not settings[MRCC_ONLY]


@cache
def _mrcc_only_enabled() -> bool:
  return load()[MRCC_ONLY]  # read once per process, as above


def mrcc_only(cp) -> bool:
  """MRCC mode: the radar's accel, HOLD and RESUME all go to the car; openpilot steers."""
  return cp.carFingerprint == CAR.MAZDA_CX_30 and _mrcc_only_enabled()


def mrcc_passthrough(cp) -> bool:
  """MRCC and MRCC + stop-and-go: the radar's accel request goes to the car in place of openpilot's."""
  return cp.carFingerprint == CAR.MAZDA_CX_30 and (_mrcc_only_enabled() or _mrcc_sng_enabled())


def holds_whole_stop(cp) -> bool:
  """Under openpilot long (Blended / openpilot, not MRCC) the comma asks for HOLD for the whole stop, not 6 s."""
  return cp.carFingerprint == CAR.MAZDA_CX_30 and cp.openpilotLongitudinalControl and not mrcc_passthrough(cp)


def gen2_long_policy_for(cp):
  """Drop-in for gen2_longitudinal.policy_for. None falls back to the stock LongControl PI (MoreTore's gains)."""
  if cp.carFingerprint == CAR.MAZDA_CX_30 and not load()[GEN2_LONG_TUNE]:
    return None
  policy = _jwong_gen2_policy_for(cp)
  if policy is not None and cp.carFingerprint == CAR.MAZDA_CX_30:
    policy.bleeds_for_mrcc = _blended_acc()  # openpilot-only mode has no MRCC share to bleed out
  return policy


def _blended_acc() -> bool:
  try:
    from openpilot.common.params import Params
    return not _openpilot10_selected() and Params().get_bool("BlendedACC")
  except Exception:
    return True  # 27jwong's behaviour


# ---- pedal owner, for the onroad bar -----------------------------------------------------------------------------
# card writes openpilot's share of the pedals (0 = MRCC, 1 = openpilot) to a RAM file; the UI colours the bottom of the
# status edge from it. Display only: nothing here may raise into the control loop, and nothing reads it back for control.
OWNER_PATH = os.path.join("/dev/shm" if os.path.isdir("/dev/shm") else tempfile.gettempdir(), "bradley_long_owner")
OWNER_HEARTBEAT_S = 1.0  # rewritten at least this often, so a dead card process reads as stale
OWNER_STALE_S = 2.0
_owner_last = {"value": "", "t": 0.0}


def openpilot_long_share(cp, cs, cc, blend_coeff: float, blended: bool):
  """openpilot's share of the gas/brake command: 0 = MRCC, 1 = openpilot, None = nobody (cruise off)."""
  if not cc.longActive or getattr(cs, "stock_cruise", False):  # stock MRCC by gesture: the radar's message, untouched
    return 0.0 if cs.acc["ACC_ENABLED"] else None  # stock passthrough: MRCC mode, or engaged without openpilot long
  if _mrcc_only_enabled():
    return 0.0
  if _mrcc_sng_enabled():
    return 1.0 if cs.out.standstill else 0.0  # MRCC drives; the comma owns only the hold and release at a stop
  if blended:
    return min(max(float(blend_coeff), 0.0), 1.0)
  return 1.0


def _display_enabled_at_start() -> bool:
  return bool(live_value(BRADLEY_DISPLAY, _display_default()))


@cache
def _display_default() -> bool:
  return bool(load()[BRADLEY_DISPLAY])


def report_long_owner(cp, cs, cc, blend_coeff: float, blended: bool) -> None:
  try:
    if cp.carFingerprint != CAR.MAZDA_CX_30 or not _display_enabled_at_start():
      return
    share = openpilot_long_share(cp, cs, cc, blend_coeff, blended)
    value = "none" if share is None else f"{round(share * 10) / 10:.1f}"  # 0.1 steps: a crossfade is ~10 writes
    now = time.monotonic()
    if value == _owner_last["value"] and now - _owner_last["t"] < OWNER_HEARTBEAT_S:
      return
    tmp = OWNER_PATH + ".tmp"
    with open(tmp, "w") as f:
      f.write(f"{now:.3f} {value}")
    os.replace(tmp, OWNER_PATH)
    _owner_last["value"], _owner_last["t"] = value, now
  except Exception:  # display only: never let this reach the control loop
    pass


def read_long_owner():
  """openpilot's share of the pedals as last reported by card, or None when cruise is off or the report is stale."""
  try:
    with open(OWNER_PATH) as f:
      stamp, value = f.read().split()
    if time.monotonic() - float(stamp) > OWNER_STALE_S or value == "none":
      return None
    return min(max(float(value), 0.0), 1.0)
  except (OSError, ValueError):
    return None


# ---- the car's distance bars --------------------------------------------------------------------------------------
# CRUZE_STATE DISTANCE_SETTING counts down as the gap grows (the DBC's VAL_ table and the 2017 DBC's comment):
# 4 = 1 bar (closest) .. 1 = 4 bars (farthest), 0 with MRCC off. 4 bars is also the stalk's experimental-mode demand
# (starpilot/car/mazda/dashboard.py) and blends straight to openpilot long (carcontroller.py) when STALK_EXPERIMENTAL
# is on; either way it follows at relaxed.
DISTANCE_PERSONALITY = {4: 0, 3: 1, 2: 2, 1: 2}  # log.LongitudinalPersonality: aggressive 0, standard 1, relaxed 2
DISTANCE_BARS = {4: 1, 3: 2, 2: 3, 1: 4}


def blended_frogpilot_stop_enabled() -> bool:
  """Blended mode's standstill as mazda-frogpilot does it. Supports live sync via bradleysinkd."""
  try:
    return bool(live_value(BLENDED_FROGPILOT_STOP, _blended_frogpilot_stop_default()))
  except Exception:
    return False


@cache
def _blended_frogpilot_stop_default() -> bool:
  try:
    return bool(load()[BLENDED_FROGPILOT_STOP])
  except Exception:
    return False


def stalk_experimental_enabled() -> bool:
  """Whether 4 bars demands experimental mode / openpilot long. Supports live sync via bradleysinkd."""
  try:
    return bool(live_value(STALK_EXPERIMENTAL, _stalk_experimental_default()))
  except Exception:
    return False


@cache
def _stalk_experimental_default() -> bool:
  try:
    return bool(load()[STALK_EXPERIMENTAL])
  except Exception:
    return False


def personality_for_distance(setting) -> int | None:
  try:
    return DISTANCE_PERSONALITY.get(int(setting))
  except (TypeError, ValueError):
    return None


# ---- stock MRCC by gesture ----------------------------------------------------------------------------------------
STOCK_GESTURE_WINDOW_S = 4.0  # from the MRCC button to the second Cancel tap
STOCK_GESTURE_TAPS = 2
STOCK_CRUISE_PATH = os.path.join("/dev/shm" if os.path.isdir("/dev/shm") else tempfile.gettempdir(), "bradley_stock_cruise")


def _stock_gesture_enabled() -> bool:
  try:
    return bool(live_value(STOCK_CRUISE_GESTURE, _stock_gesture_default()))
  except Exception:
    return False


@cache
def _stock_gesture_default() -> bool:
  try:
    return bool(load()[STOCK_CRUISE_GESTURE])
  except Exception:
    return False


class StockCruiseGesture:
  """MRCC button (cruise on), then Cancel twice within STOCK_GESTURE_WINDOW_S and before a speed is set: the comma
  sends the radar's own ACC message on untouched (stock gas, brake, hold and resume) and doesn't steer, until MRCC is
  turned off.

  Cancel with no speed set does nothing to stock MRCC, and the window opens only on the MRCC button, so the taps
  can't happen by accident mid-drive. Leaving the mode is the MRCC button again (cruise off) or the car turning off."""

  def __init__(self, frame_s: float = 0.01):
    self.frame_s = frame_s
    self.active = False
    self.window = 0
    self.taps = 0
    self.available_last = None  # unknown until the first good frame: cruise already on at start is no MRCC press
    self.cancel_last = False

  def update(self, available: bool, enabled: bool, cancel: bool, healthy: bool = True) -> bool:
    available, enabled, cancel = bool(available), bool(enabled), bool(cancel)
    if not healthy:
      return self.active  # a CAN glitch changes nothing: dropping out mid-drive would hand openpilot the pedals
    if not available:
      self.active = False
      self.window = self.taps = 0
    elif self.available_last is None:
      pass
    elif not self.available_last:
      self.window = round(STOCK_GESTURE_WINDOW_S / self.frame_s)  # the MRCC button just turned cruise on
      self.taps = 0
    elif self.window > 0:
      self.window -= 1
      if enabled:
        self.window = 0  # a speed was set first: an ordinary drive
      elif cancel and not self.cancel_last:
        self.taps += 1
        if self.taps >= STOCK_GESTURE_TAPS:
          self.active = True
          self.window = 0
    self.available_last = available
    self.cancel_last = cancel
    return self.active


def stock_cruise_update(cp, cs, out, cancel: bool, healthy: bool) -> bool:
  """carstate, every GEN2 frame: whether the driver has asked for stock MRCC this time cruise is on."""
  try:
    if cp.carFingerprint != CAR.MAZDA_CX_30 or not cp.openpilotLongitudinalControl or not _stock_gesture_enabled():
      return False
    if getattr(cp, "alternativeExperience", 0):
      # Always On Lateral: the panda passes an ACC message on only at openpilot's request, and here openpilot is out.
      # MRCC would show as set while the car got no gas or brake from it, so the gesture is not offered.
      return False
    gesture = getattr(cs, "bradley_stock_gesture", None)
    if gesture is None:
      gesture = cs.bradley_stock_gesture = StockCruiseGesture()
      _write_stock_cruise(False)  # a label left over from before an openpilot restart
    before = gesture.active
    active = gesture.update(out.cruiseState.available, out.cruiseState.enabled, cancel, healthy)
    if active != before:
      _write_stock_cruise(active)
    if active:
      # stock MRCC is the car alone: openpilot sees cruise as off, so it neither engages nor steers (always-on lateral
      # arms on cruiseState.available). The gesture reads the car's real state above, before this.
      out.cruiseState.enabled = False
      out.cruiseState.available = False
    return active
  except Exception:
    return False


def _write_stock_cruise(active: bool) -> None:
  try:
    if active:
      with open(STOCK_CRUISE_PATH, "w") as f:
        f.write(f"{time.monotonic():.3f}")
    elif os.path.exists(STOCK_CRUISE_PATH):
      os.remove(STOCK_CRUISE_PATH)
  except OSError:
    pass


def stock_cruise_shown() -> bool:
  """UI: whether the STOCK MRCC label is up (the mode clears its file when MRCC is turned off)."""
  return os.path.exists(STOCK_CRUISE_PATH)


def stock_cruise_send(cc_self, packer, cs, send_now: bool):
  """carcontroller, GEN2 in stock mode: the radar's ACC message as it came, HOLD and RESUME included. Returns the
  accel the car is getting (for carOutput), or None while MRCC isn't engaged."""
  from opendbc.car.mazda import interceptor_can as mazdacan
  cc_self.accel_smoother.reset()
  cc_self.blend_coeff = 0.0  # leaving the mode starts from MRCC, not from wherever a crossfade had got to
  cc_self.launch_frames = cc_self.rolling_frames = cc_self.go_frames = 0
  cc_self.openpilot_launch = cc_self.driver_go = False
  if hasattr(cc_self, "hold_timer"):
    cc_self.hold_timer.reset()
    cc_self.hold_delay.reset()
  else:
    cc_self.hold_timer_frame = cc_self.hold_delay_frame = cc_self.frame
    cc_self.resume_timer_frame = -50
  stock = {**cs.acc, "ACCEL_CMD": mazdacan.stock_acc_command(cs.acc)}
  allowed = bool(stock["ACC_ENABLED"] and not cs.out.gasPressed and not getattr(cs.out, "brakePressed", False))
  if not allowed:  # the panda accepts only neutral then
    stock["ACCEL_CMD"] = float(mazdacan.ACC_NEUTRAL)
  sends = []
  if send_now:  # 50 Hz, as the ordinary GEN2 path sends it
    sends.append(mazdacan.create_acc_cmd(packer, stock, bool(stock["HOLD"]) and allowed, bool(stock["RESUME"]) and allowed))
  return sends, ((stock["ACCEL_CMD"] - mazdacan.ACC_NEUTRAL) / 200 if allowed else None)


# ---- live safe sync (bradleysinkd) ---------------------------------------------------------------------------------
LIVE_PATH = os.path.join("/dev/shm" if os.path.isdir("/dev/shm") else tempfile.gettempdir(), "bradley_live.json")
# Only settings that can safely take effect while driving (not engaged, safe state).
# MRCC_ONLY, MRCC_SNG, OPENPILOT_10, OP10_LEARNING, TIRE_CORRECTION, DRIVER_MONITORING, and GHOST_MODE require restart/reboot.
# So do the tunes: a lateral tune is also CarParams (steer delay, standstill steering) and the torque curve, and the long
# tune is chosen when the controller is built, so neither can change fully while openpilot runs.
LIVE_SAFE = frozenset({
  CLOSE_FOLLOW,
  STOCK_CRUISE_GESTURE,
  STALK_EXPERIMENTAL,
  BLENDED_FROGPILOT_STOP,
  BRADLEY_DISPLAY,
})
_live_cache = {"mtime_ns": -1, "data": {}}


def can_hot_apply(key: str, old_value, new_value) -> bool:
  """Return whether changing key from old_value to new_value can be safely hot-applied without a restart."""
  return key in LIVE_SAFE


def load_live() -> dict:
  """Read live-applied overrides written by bradleysinkd, cached by mtime_ns."""
  try:
    st = os.stat(LIVE_PATH)
  except OSError:
    _live_cache["mtime_ns"] = -1
    _live_cache["data"] = {}
    return {}
  if st.st_mtime_ns != _live_cache["mtime_ns"]:
    try:
      with open(LIVE_PATH) as f:
        data = json.load(f)
      _live_cache["data"] = data if isinstance(data, dict) else {}
    except (OSError, ValueError):
      _live_cache["data"] = {}
    _live_cache["mtime_ns"] = st.st_mtime_ns
  return _live_cache["data"]


def live_value(key: str, default):
  data = load_live()
  return data.get(key, default)


def apply_live(key: str, value) -> None:
  """Atomically publish a live-safe Bradley setting override for consumer processes."""
  if key not in LIVE_SAFE:
    raise ValueError(f"setting {key!r} is not live-safe")
  data = dict(load_live())
  data[key] = value
  tmp = f"{LIVE_PATH}.{os.getpid()}.tmp"
  with open(tmp, "w") as f:
    json.dump(data, f)
    f.flush()
  os.replace(tmp, LIVE_PATH)
  _live_cache["mtime_ns"] = -1  # force refresh on next read in this process


def clear_live() -> None:
  _live_cache["mtime_ns"] = -1
  _live_cache["data"] = {}
  try:
    if os.path.exists(LIVE_PATH):
      os.remove(LIVE_PATH)
  except OSError:
    pass


def driver_monitoring_policy() -> str:
  """The driver monitoring policy for this drive (dmonitoringd reads it once at start). Unknown or unreadable: starpilot."""
  try:
    return load()[DRIVER_MONITORING]
  except Exception:
    return DM_STARPILOT
