"""Bradley's menu: CX-30 (GEN2) settings layered over 27jwong's mazda-starpilot.

Steering profiles: 27jwong / MoreTore StarPilot-dev / mazda-frogpilot. Long tune ON = 27jwong, OFF = MoreTore (same in
both MoreTore branches).

Everything lives in this file so merges from 27jwong/openpilot mazda-starpilot touch it as little as
possible. Hooks into his code are single lines tagged "Bradley's menu":
  - opendbc/car/mazda/interface.py, end of _get_params:  return apply_car_params(candidate, ret)
  - opendbc/car/mazda/interface.py, end of the module:   apply_torque_curve(NON_LINEAR_TORQUE_PARAMS)
  - opendbc/car/mazda/carcontroller.py, before the ACC send block: stock ACCEL_CMD in MRCC + stop-and-go mode
  - opendbc/car/mazda/carcontroller.py, before create_acc_cmd: stock HOLD/RESUME in MRCC mode
  - starpilot/longitudinal/vehicle_policy.py:            mazda_gen2_policy_for is imported from here
  - starpilot/ui/runtime_app.py:                         the menu on the Toggles page
If a merge drops a hook, the matching setting silently stops working, so re-check them after merging.

Settings live in a JSON file next to the params directory rather than as Params keys: this branch ships
a prebuilt params library, and new keys would need a native rebuild to exist. They are read when the car
interface is built, so a change takes effect on the next onroad start.
"""
import json
import os
from functools import cache

from opendbc.car.mazda.gen2_longitudinal import policy_for as _jwong_gen2_policy_for
from opendbc.car.mazda.values import CAR

# 2285/2179 wheel speed correction for his oversized tires
TIRE_CORRECTION = "JwongTireCorrection"
# steering profile: steer delay, torque curve, torque tune, centerToFront, steer at standstill
LATERAL_PROFILE = "LateralProfile"
JWONG, MORETORE, FROGPILOT = "27jwong", "moretore", "frogpilot"
LATERAL_PROFILES = (JWONG, MORETORE, FROGPILOT)
# gen2_longitudinal.py: PI gains, output shaping and standstill go-delay
GEN2_LONG_TUNE = "JwongGen2LongTune"
# MRCC drives longitudinal alone; openpilot steers only. Blended vs openpilot-only stays on BlendedACC.
MRCC_ONLY = "MrccOnly"
# MRCC's acceleration request goes to the car unmodified, but openpilot longitudinal stays registered so the
# comma's standstill hold / pull-away logic still runs (MoreTore mazda-frogpilot's behaviour with alpha long off)
MRCC_SNG = "MrccStopAndGo"

DEFAULTS = {
  TIRE_CORRECTION: False,
  LATERAL_PROFILE: JWONG,
  GEN2_LONG_TUNE: True,
  MRCC_ONLY: False,
  MRCC_SNG: False,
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
def _mrcc_sng_enabled() -> bool:
  # read once per process: carcontroller calls this every frame, and a mode change restarts openpilot
  settings = load()
  return settings[MRCC_SNG] and not settings[MRCC_ONLY]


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
