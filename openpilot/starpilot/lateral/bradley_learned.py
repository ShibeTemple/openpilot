"""Bradley's menu: each Lateral Tune keeps its own learned values.

openpilot keeps one set of learned steering values (delay, torque, steer ratio / alignment) in Params. A profile
change drops most of it: lagd forgets its delay when the default delay changes, torqued when friction or the
lat-accel factor changes. Here every profile gets its own copy, so switching back restores what it had learned.

How: the live Params values always belong to one profile, the "owner" in <data>/bradley_learned/state.json. When
card starts a drive (before it writes CarParams, which lagd, torqued and paramsd wait for), sync() files the live
values under the owner and loads the selected profile's copy. Nothing touches Params while those learners run, and
a profile change in the menu writes nothing here: the swap waits for the next drive.

A profile seen for the first time starts its delay and torque fresh (from its own baseline) but keeps the steer
ratio and alignment learned so far, which describe the car, not the tune.

A tune whose revision changes (bradley.PROFILE_REVISIONS) drops its learned torque and per-speed delays once, at the
next start (REVISION_KEYS). Its all-speed learned delay is kept: it describes the car's steering lag more than the
tune, and relearning it took Bradley most of an hour of highway driving.

Reset ("reset this profile's learning") is a request in state.json, also applied by sync() at the next start; if
the profile is not the one whose values are live, its stored copy is cleared right away.
"""
import json
import os
import shutil

from opendbc.car.mazda import bradley

# CarParamsPrevRoute goes with the values: torqued restores only if the previous route's friction and lat-accel
# factor match this one's, so each profile keeps the CarParams its values were learned under
LEARNED_KEYS = ("LiveDelay", "LiveDelaySpeedBins", "LiveTorqueParameters", "LiveParametersV2", "CarParamsPrevRoute")
TUNE_KEYS = ("LiveDelay", "LiveDelaySpeedBins", "LiveTorqueParameters")  # start fresh / reset with the profile
REVISION_KEYS = ("LiveDelaySpeedBins", "LiveTorqueParameters")  # dropped when a tune's revision changes


def store_root() -> str:
  return os.path.join(os.path.dirname(bradley.settings_path()), "bradley_learned")


def _state_path() -> str:
  return os.path.join(store_root(), "state.json")


def read_state() -> dict:
  try:
    with open(_state_path()) as f:
      state = json.load(f)
    if isinstance(state, dict):
      return state
  except (OSError, ValueError):
    pass
  return {}


def _write_json(path: str, value) -> None:
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    json.dump(value, f)
    f.flush()
    os.fsync(f.fileno())
  os.replace(tmp, path)


def _write_state(state: dict) -> None:
  _write_json(_state_path(), state)


def _slot(profile: str) -> str:
  if profile not in bradley.LATERAL_PROFILES:
    raise ValueError(f"unknown lateral profile {profile!r}")
  return os.path.join(store_root(), profile)


def read_slot(profile: str) -> dict | None:
  """A profile's stored values ({key: bytes or JSON value}), or None if it has never been filed."""
  path = _slot(profile)
  if not os.path.isdir(path) and os.path.isdir(path + ".old"):
    path += ".old"  # interrupted while replacing it: the previous copy is complete
  if not os.path.isdir(path):
    return None
  values = {}
  for key in LEARNED_KEYS:
    try:
      with open(os.path.join(path, key + ".bin"), "rb") as f:
        values[key] = f.read()
      continue
    except OSError:
      pass
    try:
      with open(os.path.join(path, key + ".json")) as f:
        values[key] = json.load(f)
    except (OSError, ValueError):
      pass
  return values


def write_slot(profile: str, values: dict) -> None:
  path = _slot(profile)
  new, old = path + ".new", path + ".old"
  shutil.rmtree(new, ignore_errors=True)
  os.makedirs(new)
  for key, value in values.items():
    if isinstance(value, bytes):
      with open(os.path.join(new, key + ".bin"), "wb") as f:
        f.write(value)
        f.flush()
        os.fsync(f.fileno())
    else:
      _write_json(os.path.join(new, key + ".json"), value)
  shutil.rmtree(old, ignore_errors=True)
  if os.path.isdir(path):
    os.replace(path, old)
  os.replace(new, path)
  shutil.rmtree(old, ignore_errors=True)


def live_values(params) -> dict:
  values = {}
  for key in LEARNED_KEYS:
    try:
      value = params.get(key)
    except Exception:
      value = None
    if value is not None:
      values[key] = value
  return values


def _load_into_params(params, values: dict | None) -> None:
  values = values or {}
  for key in LEARNED_KEYS:
    if key in values:
      params.put(key, values[key], block=True)
    elif key in TUNE_KEYS:
      params.remove(key)
    # steer ratio / alignment and the previous CarParams stay: they describe the car


def owner(state: dict | None = None) -> str:
  """The profile the live Params values belong to."""
  state = read_state() if state is None else state
  current = bradley.load()[bradley.LATERAL_PROFILE]
  value = state.get("owner")
  return value if value in bradley.LATERAL_PROFILES else current


def sync(params, candidate) -> None:
  """Called by card before it writes CarParams: put the selected profile's learned values in Params."""
  from opendbc.car.mazda.values import CAR
  if candidate != CAR.MAZDA_CX_30:
    return
  from openpilot.common.swaglog import cloudlog
  try:
    state = read_state()
    current = bradley.load()[bradley.LATERAL_PROFILE]
    previous = state.get("owner") if state.get("owner") in bradley.LATERAL_PROFILES else None
    if previous is not None and previous != current:
      if state.get("loading") != current:  # not already filed by an interrupted switch
        write_slot(previous, live_values(params))
        state["loading"] = current
        _write_state(state)
      _load_into_params(params, read_slot(current))
      cloudlog.warning(f"bradley: learned values {previous} -> {current}")
    resets = [p for p in state.get("reset", []) if p in bradley.LATERAL_PROFILES]
    revisions = {p: r for p, r in (state.get("revisions") or {}).items() if p in bradley.LATERAL_PROFILES}
    revision = bradley.PROFILE_REVISIONS.get(current, 1)
    if revisions.get(current, 1) != revision and current not in resets:
      for key in REVISION_KEYS:
        params.remove(key)
      cloudlog.warning(f"bradley: {current} is now revision {revision}; learned torque and per-speed delays start over")
    revisions[current] = revision
    if current in resets:
      for key in TUNE_KEYS:
        params.remove(key)
      resets.remove(current)
      cloudlog.warning(f"bradley: learned delay and torque reset for {current}")
    _write_state({"owner": current, "reset": resets, "revisions": revisions})
  except Exception:
    cloudlog.exception("bradley: learned values sync failed; keeping the live values")


def request_reset(profile: str) -> str:
  """Clear a profile's learned delay and torque. Returns 'now' or 'next_drive'."""
  state = read_state()
  if profile != owner(state):
    values = read_slot(profile)
    if values is not None:
      write_slot(profile, {k: v for k, v in values.items() if k not in TUNE_KEYS})
    return "now"
  resets = [p for p in state.get("reset", []) if p in bradley.LATERAL_PROFILES and p != profile] + [profile]
  _write_state({**state, "reset": resets})
  return "next_drive"


def reset_pending(profile: str) -> bool:
  return profile in read_state().get("reset", [])


# ---- learned vs baseline, for the menu ------------------------------------------------------------------------------
def _event(key: str, raw):
  from openpilot.cereal import log
  from openpilot.starpilot.schema_cache import inspect_cache
  payload = inspect_cache(key, raw).payload if isinstance(raw, bytes) else None
  return log.Event.from_bytes(payload) if payload is not None else None


def profile_values(params, profile: str) -> dict | None:
  """The values a profile would drive with: live ones if it owns Params, else its stored copy."""
  if profile == owner():
    return live_values(params)
  return read_slot(profile)


def summarize(values: dict | None, profile: str) -> dict:
  """Learned values next to the profile's baseline. Missing pieces are None."""
  base = bradley.profile_baseline(profile)
  base_delay = base["steer_actuator_delay"] + 0.2
  out = {"profile": profile, "stored": values is not None, "reset_pending": reset_pending(profile),
         "delay": None, "delay_estimated": False, "delay_base": base_delay, "delay_fixed": base["fixed_delay"], "bins": [],
         "friction": None, "friction_base": base["friction"], "laf": None, "laf_base": base["lat_accel_factor"],
         "torque_valid": False, "offset": None, "steer_ratio": None, "steer_ratio_base": base["steer_ratio"],
         "angle_offset": None}
  values = values or {}
  try:
    if (ev := _event("LiveDelay", values.get("LiveDelay"))) is not None:
      with ev as e:
        ld = e.lateralDelay
        out["delay"] = float(ld.lateralDelayEstimate)
        out["delay_estimated"] = str(ld.status) == "estimated"
  except Exception:
    pass
  bins = values.get("LiveDelaySpeedBins")
  if isinstance(bins, dict) and bins.get("bins"):
    try:
      if abs(float(bins.get("initialLag", base_delay)) - base_delay) < 1e-3:
        out["bins"] = [(float(b["speed"]), float(b["lateralDelayEstimate"]), b.get("status") == "estimated")
                       for b in bins["bins"]]
    except (KeyError, TypeError, ValueError):
      pass
  try:
    if (ev := _event("LiveTorqueParameters", values.get("LiveTorqueParameters"))) is not None:
      with ev as e:
        lt = e.lateralTorqueParameters
        out["torque_valid"] = bool(lt.valid)
        out["friction"] = float(lt.frictionCoefficientFiltered)
        out["laf"] = float(lt.latAccelFactorFiltered)
        out["offset"] = float(lt.latAccelOffsetFiltered)
  except Exception:
    pass
  try:
    if (ev := _event("LiveParametersV2", values.get("LiveParametersV2"))) is not None:
      with ev as e:
        vp = e.vehicleParameters
        out["steer_ratio"] = float(vp.steerRatio)
        out["angle_offset"] = float(vp.angleOffsetAverageDeg)
  except Exception:
    pass
  return out


def short_summary(s: dict) -> str:
  parts = []
  if s["reset_pending"]:
    return "reset on next drive"
  if s.get("delay_fixed") is not None:
    parts.append(f"delay fixed {s['delay_fixed']:.2f} s")
  elif s["delay"] is not None and s["delay_estimated"]:
    parts.append(f"delay {s['delay']:.2f} s ({s['delay'] - s['delay_base']:+.2f})")
  elif s["bins"] and any(b[2] for b in s["bins"]):
    learned = [b[1] for b in s["bins"] if b[2]]
    parts.append(f"delay {min(learned):.2f}-{max(learned):.2f} s")
  else:
    parts.append("delay not learned yet")
  if s["friction"] is not None and s["torque_valid"]:
    parts.append(f"friction {(s['friction'] / s['friction_base'] - 1) * 100:+.0f}%")
  return " · ".join(parts)
