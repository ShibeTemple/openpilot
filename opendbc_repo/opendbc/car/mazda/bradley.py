"""Bradley's menu: CX-30 (GEN2) settings layered over 27jwong's mazda-starpilot.

Steering profiles: 27jwong / MoreTore StarPilot-dev / mazda-frogpilot / Advanced FrogPilot / Claude. Long tune ON = 27jwong, OFF = MoreTore (same in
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
  - selfdrive/locationd/lagd.py, learner speed and published delay: FrogPilot's delay rule
  Claude runs the same pipeline (FROGPILOT_PIPELINE), with its own values.
  Learned values per profile and the settings in effect (starpilot/bradley/__init__.py drive_start):
  - selfdrive/car/card.py, before CarParams is written
  Ghost Mode, the status row, the onroad steering column and lookahead bar: hook lists in starpilot/bradley/*.py
  - starpilot/longitudinal/vehicle_policy.py:            mazda_gen2_policy_for is imported from here
  - starpilot/ui/runtime_app.py:                         the menu on the Toggles page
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
LATERAL_PROFILES = (JWONG, MORETORE, FROGPILOT, ADVANCED_FROGPILOT, CLAUDE)
PROFILE_LABELS = {JWONG: "27jwong", MORETORE: "MoreTore", FROGPILOT: "FrogPilot", ADVANCED_FROGPILOT: "Adv. FP",
                  CLAUDE: "Claude"}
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
# onroad display additions (the pedal-owner bar); OFF draws exactly what StarPilot draws
BRADLEY_DISPLAY = "BradleyDisplay"
# Network > Advanced: the device contacts no comma.ai server (starpilot/bradley/ghost.py). Read at boot.
GHOST_MODE = "GhostMode"
# onroad: a column beside the developer sidebar with learned values and steering-correction counts. Read live.
STEER_COLUMN = "BradleySteerColumn"
# onroad: a white bar across the path where the steering controller looks ahead to (the model's action time). Read live.
LOOKAHEAD_BAR = "BradleyLookaheadBar"

DEFAULTS = {
  TIRE_CORRECTION: False,
  LATERAL_PROFILE: JWONG,
  GEN2_LONG_TUNE: True,
  MRCC_ONLY: False,
  MRCC_SNG: False,
  CLOSE_FOLLOW: True,
  BRADLEY_DISPLAY: False,
  GHOST_MODE: True,
  STEER_COLUMN: True,
  LOOKAHEAD_BAR: True,
}
# on/off lateral toggles used before 2026-12-02 (True = 27jwong, False = MoreTore)
LEGACY_LATERAL_KEYS = ("JwongLateralTune", "JwongSteerDelay")

# CX-30 steering profiles. 27jwong's values are what interface.py already sets, so his profile changes nothing.
# Both MoreTore branches use the same torque curve with no offset term (a, b, c, d=0).
MORETORE_TORQUE_CURVE = (4.68689, 0.79999, 0.18244, 0.0)
LATERAL_PROFILE_VALUES = {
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
# A tune's learned torque and per-speed delays are dropped once when its revision changes
# (starpilot/lateral/bradley_learned.py); its learned delay (0.36 s by the end of Bradley's last drive) is kept
PROFILE_REVISIONS = {CLAUDE: 2}
# tunes that run mazda-frogpilot's lateral pipeline (starpilot/lateral/bradley_frogpilot.py)
FROGPILOT_PIPELINE = (ADVANCED_FROGPILOT, CLAUDE)
# 27jwong's values are interface.py's own (his profile changes nothing); listed for the learned-vs-baseline view
JWONG_BASELINE = dict(steer_actuator_delay=0.25, lat_accel_factor=1.1, friction=0.367, steer_ratio=15.5)


def profile_baseline(profile: str) -> dict:
  """Offline values a profile starts from: steer delay (before lagd's +0.2), lat-accel factor, friction, steer ratio."""
  values = LATERAL_PROFILE_VALUES.get(profile, JWONG_BASELINE)
  return {"steer_actuator_delay": values["steer_actuator_delay"], "lat_accel_factor": values["lat_accel_factor"],
          "friction": values["friction"], "steer_ratio": values.get("steer_ratio", JWONG_BASELINE["steer_ratio"])}


def settings_path() -> str:
  root = os.environ.get("PARAMS_ROOT") or ("/data/params" if os.path.isfile("/AGNOS") else
                                           os.path.join(os.path.expanduser("~"), ".comma", "params"))
  return os.path.join(os.path.dirname(root.rstrip("/")) or root, "bradley_menu.json")


def load() -> dict:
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
      elif k in DEFAULTS:
        settings[k] = bool(v)
  except (OSError, ValueError, AttributeError):
    pass
  return settings


def save(key: str, value) -> None:
  settings = load()
  if key == LATERAL_PROFILE:
    if value not in LATERAL_PROFILES:
      raise ValueError(f"unknown lateral profile {value!r}")
    settings[key] = value
  else:
    settings[key] = bool(value)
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

  if settings[MRCC_ONLY]:
    # stock MRCC owns gas and brake; openpilot keeps steering
    ret.openpilotLongitudinalControl = False
    ret.alphaLongitudinalAvailable = False

  return ret


def apply_torque_curve(curves: dict) -> None:
  """Runs at interface import in every process: controlsd builds its torque map from this dict, not CarParams."""
  profile = LATERAL_PROFILE_VALUES.get(load()[LATERAL_PROFILE])
  if CAR.MAZDA_CX_30 in curves and profile is not None:
    curves[CAR.MAZDA_CX_30] = profile["torque_curve"]


@cache
def uses_frogpilot_pipeline(profile: str) -> bool:
  return profile in FROGPILOT_PIPELINE


def _frogpilot_pipeline_selected() -> bool:
  return uses_frogpilot_pipeline(load()[LATERAL_PROFILE])


def advanced_frogpilot_active(cp) -> bool:
  """Adv. FP and Claude: modeld, lagd, controlsd and the torque controller run mazda-frogpilot's lateral pipeline."""
  return cp.carFingerprint == CAR.MAZDA_CX_30 and _frogpilot_pipeline_selected()


@cache
def _mrcc_sng_enabled() -> bool:
  # read once per process: carcontroller calls this every frame, and a mode change restarts openpilot
  settings = load()
  return settings[MRCC_SNG] and not settings[MRCC_ONLY]


def holds_whole_stop(cp) -> bool:
  """Under openpilot long (Blended / openpilot, not MRCC S&G) the comma asks for HOLD for the whole stop, not 6 s."""
  return cp.carFingerprint == CAR.MAZDA_CX_30 and cp.openpilotLongitudinalControl and not _mrcc_sng_enabled()


def mrcc_accel_command(cp, cs, sent_accel):
  """MRCC + stop-and-go: put the stock ACCEL_CMD back over whatever openpilot/blend wrote, and report it."""
  if cp.carFingerprint != CAR.MAZDA_CX_30 or not cp.openpilotLongitudinalControl or not _mrcc_sng_enabled():
    return sent_accel
  cs.acc["ACCEL_CMD"] = cs.cp.vl["ACC"]["ACCEL_CMD"]
  return (cs.acc["ACCEL_CMD"] - 2000) / 200 if cs.acc["ACC_ENABLED"] else None


def gen2_long_policy_for(cp):
  """Drop-in for gen2_longitudinal.policy_for. None falls back to the stock LongControl PI (MoreTore's gains)."""
  if cp.carFingerprint == CAR.MAZDA_CX_30 and not load()[GEN2_LONG_TUNE]:
    return None
  return _jwong_gen2_policy_for(cp)


# ---- pedal owner, for the onroad bar -----------------------------------------------------------------------------
# card writes openpilot's share of the pedals (0 = MRCC, 1 = openpilot) to a RAM file; the UI colours the bottom of the
# status edge from it. Display only: nothing here may raise into the control loop, and nothing reads it back for control.
OWNER_PATH = os.path.join("/dev/shm" if os.path.isdir("/dev/shm") else tempfile.gettempdir(), "bradley_long_owner")
OWNER_HEARTBEAT_S = 1.0  # rewritten at least this often, so a dead card process reads as stale
OWNER_STALE_S = 2.0
_owner_last = {"value": "", "t": 0.0}


def openpilot_long_share(cp, cs, cc, blend_coeff: float, blended: bool):
  """openpilot's share of the gas/brake command: 0 = MRCC, 1 = openpilot, None = nobody (cruise off)."""
  if not cc.longActive:
    return 0.0 if cs.acc["ACC_ENABLED"] else None  # stock passthrough: MRCC mode, or engaged without openpilot long
  if _mrcc_sng_enabled():
    return 1.0 if cs.out.standstill else 0.0  # MRCC drives; the comma owns only the hold and release at a stop
  if blended:
    return min(max(float(blend_coeff), 0.0), 1.0)
  return 1.0


@cache
def _display_enabled_at_start() -> bool:
  # read once per process like the MRCC S&G mode: changing the toggle restarts openpilot
  return load()[BRADLEY_DISPLAY]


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
