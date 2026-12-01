"""Bradley's menu: CX-30 (GEN2) settings layered over 27jwong's mazda-starpilot.

ON = 27jwong's config, OFF = MoreTore's StarPilot-dev baseline (compared 2026-12-01).

Everything lives in this file so merges from 27jwong/openpilot mazda-starpilot touch it as little as
possible. Hooks into his code are single lines tagged "Bradley's menu":
  - opendbc/car/mazda/interface.py, end of _get_params:  return apply_car_params(candidate, ret)
  - opendbc/car/mazda/interface.py, end of the module:   apply_torque_curve(NON_LINEAR_TORQUE_PARAMS)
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

from opendbc.car.mazda.gen2_longitudinal import policy_for as _jwong_gen2_policy_for
from opendbc.car.mazda.values import CAR

# 2285/2179 wheel speed correction for his oversized tires
TIRE_CORRECTION = "JwongTireCorrection"
# steer delay, torque curve, torque tune and centerToFront
LATERAL_TUNE = "JwongLateralTune"
# gen2_longitudinal.py: PI gains, output shaping and standstill go-delay
GEN2_LONG_TUNE = "JwongGen2LongTune"
# MRCC drives longitudinal alone; openpilot steers only. Blended vs openpilot-only stays on BlendedACC.
MRCC_ONLY = "MrccOnly"

DEFAULTS = {
  TIRE_CORRECTION: False,
  LATERAL_TUNE: True,
  GEN2_LONG_TUNE: True,
  MRCC_ONLY: False,
}
# names used before 2026-12-01
LEGACY_KEYS = {"JwongSteerDelay": LATERAL_TUNE}

# MoreTore StarPilot-dev values for the CX-30, used when LATERAL_TUNE is off
MORETORE_STEER_ACTUATOR_DELAY = 0.5
MORETORE_TORQUE_CURVE = (4.68689, 0.79999, 0.18244, 0.0)  # MoreTore's formula has no offset term
MORETORE_LAT_ACCEL_FACTOR = 1.45
MORETORE_FRICTION = 0.238
MORETORE_CENTER_TO_FRONT_RATIO = 0.38


def settings_path() -> str:
  root = os.environ.get("PARAMS_ROOT") or ("/data/params" if os.path.isfile("/AGNOS") else
                                           os.path.join(os.path.expanduser("~"), ".comma", "params"))
  return os.path.join(os.path.dirname(root.rstrip("/")) or root, "bradley_menu.json")


def load() -> dict:
  settings = dict(DEFAULTS)
  try:
    with open(settings_path()) as f:
      stored = json.load(f)
    for k, v in stored.items():
      k = LEGACY_KEYS.get(k, k)
      if k in DEFAULTS:
        settings[k] = bool(v)
  except (OSError, ValueError, AttributeError):
    pass
  return settings


def save(key: str, value: bool) -> None:
  settings = load()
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

  if not settings[LATERAL_TUNE]:
    ret.steerActuatorDelay = MORETORE_STEER_ACTUATOR_DELAY
    ret.centerToFront = ret.wheelbase * MORETORE_CENTER_TO_FRONT_RATIO
    if ret.lateralTuning.which() == 'torque':
      ret.lateralTuning.torque.latAccelFactor = MORETORE_LAT_ACCEL_FACTOR
      ret.lateralTuning.torque.friction = MORETORE_FRICTION

  if settings[MRCC_ONLY]:
    # stock MRCC owns gas and brake; openpilot keeps steering
    ret.openpilotLongitudinalControl = False
    ret.alphaLongitudinalAvailable = False

  return ret


def apply_torque_curve(curves: dict) -> None:
  """Runs at interface import in every process: controlsd builds its torque map from this dict, not CarParams."""
  if CAR.MAZDA_CX_30 in curves and not load()[LATERAL_TUNE]:
    curves[CAR.MAZDA_CX_30] = MORETORE_TORQUE_CURVE


def gen2_long_policy_for(cp):
  """Drop-in for gen2_longitudinal.policy_for. None falls back to the stock LongControl PI (MoreTore's gains)."""
  if cp.carFingerprint == CAR.MAZDA_CX_30 and not load()[GEN2_LONG_TUNE]:
    return None
  return _jwong_gen2_policy_for(cp)
