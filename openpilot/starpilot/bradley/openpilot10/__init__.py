"""The "openpilot 1.0" profile: upstream openpilot 1.0's own code (commit 64dce15d2592, the Scarab commit) for
everything between the camera and the car, with no StarPilot or older rules in between.

While it is on, these processes run upstream's code instead of this tree's: controlsd (controls loop, steering and
gas/brake controllers), plannerd (planner and lead-car MPC), radard (lead detection), dmonitoringd (driver monitoring
policy), and modeld's action timing and lane-change helper. Its model, Scarab, is comma's release name for Crumbly
Cheddar, StarPilot's built-in model (commaai/openpilot #39636, "model rename"), so that is what drives. What stays this tree's is what
upstream has no version of for this car or device: the Mazda CX-30 car code and its tune (upstream does not support
the CX-30), the panda safety firmware, the model runtime, the comma 3 process placement, selfdrived (engagement and
alerts) and the estimators (calibration, locationd, paramsd, lagd). Switched on by opendbc/car/mazda/bradley.py
OPENPILOT_10.
"""


# upstream torqued's ALLOWED_CARS: the brands whose learned friction and lat-accel factor upstream's controller applies.
# Not Mazda, so the CX-30 steers with its tune's values here (opendbc/car/mazda/bradley.py learned_torque_applied).
UPSTREAM_TORQUED_CARS = ('toyota', 'hyundai', 'rivian', 'honda', 'volkswagen')


def selected(params, *, block: bool = True) -> bool:
  """The profile is on and this is the car it is for. block=False (processes that also run with the car off) falls back
  to the last car seen instead of waiting for this drive's CarParams."""
  from opendbc.car.mazda import bradley
  if not bradley.load()[bradley.OPENPILOT_10]:
    return False
  from opendbc.car.structs import car
  from openpilot.cereal import messaging
  raw = params.get("CarParams", block=block)
  if raw is None:
    try:
      from openpilot.starpilot.schema_cache import get_cache
      raw = get_cache(params, "CarParamsPersistent")
    except Exception:
      raw = None
  if raw is None:
    return False
  return messaging.log_from_bytes(raw, car.CarParams).carFingerprint == bradley.CAR.MAZDA_CX_30


def model_selection():
  """The built-in Crumbly Cheddar (Scarab) and nothing else: no saved choice, randomizer, Laboratory or big model."""
  from openpilot.starpilot.models import manager
  path = manager.shipped_default()
  if path is None:
    raise manager.ModelError("Shipped Crumbly Cheddar is missing or corrupt; reinstall the validated model package")
  model = manager.DEFAULT_SMALL
  return manager.RuntimeSelection(model, path, manager.catalog()[model]["version"], "", None, "current", False,
                                  manager.DEFAULT_SMALL_SHA256, None)
