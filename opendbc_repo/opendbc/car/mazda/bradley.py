"""Bradley's menu: toggles for the CX-30 changes 27jwong tuned for his own car.

Everything lives in this file so merges from 27jwong/openpilot mazda-starpilot touch it as little as
possible. The hooks into his code are one line each (search the tree for "Bradley's menu"):
  - opendbc/car/mazda/interface.py, end of _get_params:  return apply_car_params(candidate, ret)
  - starpilot/longitudinal/vehicle_policy.py:            mazda_gen2_policy_for is imported from here
  - selfdrive/ui/layouts/settings/settings.py:          the "Bradley's Menu" tab
If a merge drops a hook, the matching toggle silently stops working, so re-check them after merging.

The toggles are stored in a JSON file next to the params directory rather than as Params keys: this
branch ships a prebuilt params library, and new keys would need a native rebuild to exist.
They are read when CarParams are built, so a change takes effect on the next onroad start.
"""
import json
import os

from opendbc.car.mazda.gen2_longitudinal import policy_for as _jwong_gen2_policy_for
from opendbc.car.mazda.values import CAR, MazdaSafetyFlags

# 2285/2179 wheel speed correction for his oversized tires (interface.py, MAZDA_CX_30)
TIRE_CORRECTION = "JwongTireCorrection"
# steerActuatorDelay = 0.25 identified from his car's logs (interface.py, GEN2 block)
STEER_DELAY = "JwongSteerDelay"
# PI gains, output shaping and standstill go-delay identified from his car's logs (gen2_longitudinal.py)
GEN2_LONG_TUNE = "JwongGen2LongTune"

DEFAULTS = {
  TIRE_CORRECTION: False,
  STEER_DELAY: True,
  GEN2_LONG_TUNE: True,
}

# what interface.py sets for every Mazda before the GEN2 block overrides it
DEFAULT_STEER_ACTUATOR_DELAY = 0.1


def settings_path() -> str:
  root = os.environ.get("PARAMS_ROOT") or ("/data/params" if os.path.isfile("/AGNOS") else
                                           os.path.join(os.path.expanduser("~"), ".comma", "params"))
  return os.path.join(os.path.dirname(root.rstrip("/")) or root, "bradley_menu.json")


def load() -> dict:
  settings = dict(DEFAULTS)
  try:
    with open(settings_path()) as f:
      stored = json.load(f)
    settings.update({k: bool(v) for k, v in stored.items() if k in DEFAULTS})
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

  if not settings[STEER_DELAY]:
    ret.steerActuatorDelay = DEFAULT_STEER_ACTUATOR_DELAY

  return ret


def gen2_long_policy_for(cp):
  """Drop-in for gen2_longitudinal.policy_for. None falls back to the stock LongControl PI."""
  if cp.carFingerprint == CAR.MAZDA_CX_30 and not load()[GEN2_LONG_TUNE]:
    return None
  return _jwong_gen2_policy_for(cp)
