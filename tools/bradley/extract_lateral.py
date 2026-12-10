#!/usr/bin/env python3
# ruff: noqa: B023  (the safe(lambda: ...) calls run immediately, inside the same loop step)
"""Bradley's menu: pull the steering-relevant signals out of comma logs into small .npz files.

Standalone on purpose (runs on a laptop): needs only numpy, pycapnp and zstandard, plus this repo checkout for the log
schema. Keeps no GPS, camera or audio data: speed, steering, controller internals, learned delay/torque/vehicle params,
model curvature, engagement state and alerts, and speed control (the plan, the lead ahead, what was asked of the car).

  python3 tools/bradley/extract_lateral.py ~/comma-logs/routes ~/comma-logs/extracted

Reads every <route>--<segment>/ directory under the input (rlog preferred, qlog as fallback; .zst/.bz2/plain), and
writes one <route>--<segment>.npz plus <route>--<segment>.json (car params, versions, events, alerts) per segment.
Logs from older branches (mazda-frogpilot) parse too: the fields used here keep their schema ordinals.
"""
import argparse
import bz2
import json
import os
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
# Bumped when the arrays gain fields, so Bradley Connect rebuilds what it already stored (worker.schedule_backfill).
#   2: speed control (carState accel/cruise, carControl accel/state/resume, carOutput accel, the longitudinal plan, the
#      lead, the model's go/stop, controlsState.forceDecel)
VERSION = 2


def load_schema(repo: Path):
  import capnp
  capnp.remove_import_hook()
  return capnp.load(str(repo / "openpilot" / "cereal" / "log.capnp"),
                    imports=[str(repo / "opendbc_repo" / "opendbc" / "car"), str(repo / "openpilot" / "cereal")])


def read_bytes(path: Path) -> bytes:
  data = path.read_bytes()
  if path.suffix == ".zst" or data[:4] == b"\x28\xb5\x2f\xfd":
    import zstandard
    return zstandard.ZstdDecompressor().stream_reader(data).read()
  if path.suffix == ".bz2" or data[:3] == b"BZh":
    return bz2.decompress(data)
  return data


def log_file(segment: Path) -> Path | None:
  for stem in ("rlog", "qlog"):
    for suffix in (".zst", ".bz2", ""):
      if (candidate := segment / f"{stem}{suffix}").is_file():
        return candidate
  return None


def safe(fn, default=np.nan):
  try:
    return fn()
  except Exception:
    return default


def extract(log, raw: bytes) -> tuple[dict, dict]:
  series: dict[str, list] = defaultdict(list)
  meta: dict = {"events": [], "alerts": [], "carParams": None, "init": None, "bradley": None, "version": VERSION}
  last_events: tuple = ()
  last_alert = ("", "")
  t0 = None
  for event in log.Event.read_multiple_bytes(raw, traversal_limit_in_words=2**63 - 1, nesting_limit=64):
    try:
      which = event.which()
    except Exception:
      continue  # a union member this schema doesn't know (other branches' custom services)
    t = event.logMonoTime * 1e-9
    if t0 is None:
      t0 = t
    def add(prefix, **values):
      series[prefix + ".t"].append(t)
      for k, v in values.items():
        series[f"{prefix}.{k}"].append(v)

    if which == "carState":
      cs = event.carState
      add("cs", vEgo=cs.vEgo, angle=cs.steeringAngleDeg, rate=cs.steeringRateDeg, torque=cs.steeringTorque,
          torqueEps=cs.steeringTorqueEps, pressed=cs.steeringPressed, yawRate=cs.yawRate, standstill=cs.standstill,
          blinker=int(cs.leftBlinker) - int(cs.rightBlinker), cruise=cs.cruiseState.enabled,
          faultTemp=cs.steerFaultTemporary, faultPerm=safe(lambda: cs.steerFaultPermanent, False),
          gas=safe(lambda: cs.gasPressed, False), brake=safe(lambda: cs.brakePressed, False),
          aEgo=cs.aEgo, cruiseSpeed=safe(lambda: cs.cruiseState.speed), cruiseAvailable=safe(lambda: cs.cruiseState.available, False),
          cruiseStandstill=safe(lambda: cs.cruiseState.standstill, False))
    elif which == "carControl":
      cc = event.carControl
      add("cc", latActive=cc.latActive, longActive=safe(lambda: cc.longActive, False), enabled=cc.enabled,
          torque=cc.actuators.torque, curvature=cc.actuators.curvature, accel=safe(lambda: cc.actuators.accel),
          longState=int(safe(lambda: cc.actuators.longControlState.raw, -1)),
          resume=safe(lambda: cc.cruiseControl.resume, False), cancel=safe(lambda: cc.cruiseControl.cancel, False))
    elif which == "carOutput":
      out = event.carOutput.actuatorsOutput
      add("co", torque=out.torque, torqueCan=safe(lambda: out.torqueOutputCan), accel=safe(lambda: out.accel))
    elif which == "controlsState":
      ctl = event.controlsState
      values = {"curvature": ctl.curvature, "desiredCurvature": safe(lambda: ctl.desiredCurvature),
                "forceDecel": safe(lambda: ctl.forceDecel, False)}
      lat = ctl.lateralControlState
      if safe(lambda: lat.which(), "") == "torqueState":
        ts = lat.torqueState
        values.update(active=ts.active, error=ts.error, errorRate=safe(lambda: ts.errorRate), p=ts.p, i=ts.i, d=ts.d,
                      f=ts.f, output=ts.output, saturated=ts.saturated, actualLatAccel=ts.actualLateralAccel,
                      desiredLatAccel=ts.desiredLateralAccel, desiredLatJerk=safe(lambda: ts.desiredLateralJerk),
                      version=safe(lambda: ts.version, -1))
      add("ctl", **values)
    elif which == "modelV2":
      m = event.modelV2
      add("model", curvature=m.action.desiredCurvature, laneChange=int(safe(lambda: m.meta.laneChangeState.raw, 0)),
          frameDropPerc=safe(lambda: m.frameDropPerc), accel=safe(lambda: m.action.desiredAcceleration),
          shouldStop=safe(lambda: m.action.shouldStop, False))
    elif which == "longitudinalPlan":
      lp = event.longitudinalPlan
      add("plan", aTarget=safe(lambda: lp.aTarget), shouldStop=safe(lambda: lp.shouldStop, False),
          hasLead=safe(lambda: lp.hasLead, False), source=int(safe(lambda: lp.longitudinalPlanSource.raw, -1)),
          fcw=safe(lambda: lp.fcw, False), allowThrottle=safe(lambda: lp.allowThrottle, True))
    elif which == "radarState":
      lead = event.radarState.leadOne
      add("lead", present=safe(lambda: lead.present, False), dRel=safe(lambda: lead.dRel), vLead=safe(lambda: lead.vLead),
          aLead=safe(lambda: lead.aLeadK), yRel=safe(lambda: lead.yRel), radar=safe(lambda: lead.radar, False),
          prob=safe(lambda: lead.modelProb))
    elif which == "lateralDelay":  # StarPilot name; mazda-frogpilot's liveDelay has the same ordinal
      d = event.lateralDelay
      add("delay", value=d.lateralDelay, estimate=d.lateralDelayEstimate, std=d.lateralDelayEstimateStd,
          status=int(d.status.raw), blocks=d.validBlocks, calPerc=d.calPerc)
    elif which == "vehicleParameters":  # liveParameters
      p = event.vehicleParameters
      add("params", roll=p.roll, angleOffset=p.angleOffsetDeg, angleOffsetAvg=p.angleOffsetAverageDeg,
          steerRatio=p.steerRatio, stiffness=p.stiffnessFactor, valid=p.valid)
    elif which == "lateralTorqueParameters":  # liveTorqueParameters
      p = event.lateralTorqueParameters
      add("torqued", useParams=p.useParams, latAccelFactor=p.latAccelFactorFiltered, offset=p.latAccelOffsetFiltered,
          friction=p.frictionCoefficientFiltered, valid=p.valid, calPerc=p.calPerc)
    elif which == "deviceMotion":
      add("motion", yawRate=event.deviceMotion.angularVelocityDevice.z)
    elif which == "selfdriveState":
      s = event.selfdriveState
      add("sd", enabled=s.enabled, active=s.active, state=int(s.state.raw))
      alert = (s.alertText1, s.alertText2)
      if alert != last_alert and any(alert):
        meta["alerts"].append({"t": t - t0, "text1": alert[0], "text2": alert[1], "type": s.alertType})
      last_alert = alert
    elif which == "onroadEvents":
      names = tuple(sorted(safe(lambda e=e: str(e.name), "?") for e in event.onroadEvents))
      if names != last_events:
        meta["events"].append({"t": t - t0, "names": list(names)})
      last_events = names
    elif which == "carParams" and meta["carParams"] is None:
      cp = event.carParams
      meta["carParams"] = {
        "fingerprint": cp.carFingerprint, "steerActuatorDelay": cp.steerActuatorDelay, "steerRatio": cp.steerRatio,
        "wheelbase": cp.wheelbase, "centerToFront": cp.centerToFront, "steerAtStandstill": safe(lambda: cp.steerAtStandstill, None),
        "steerLimitTimer": cp.steerLimitTimer, "openpilotLongitudinalControl": cp.openpilotLongitudinalControl,
        "lateralTuning": safe(lambda: str(cp.lateralTuning.which()), ""),
        "torque": safe(lambda: {k: getattr(cp.lateralTuning.torque, k) for k in
                                ("latAccelFactor", "latAccelOffset", "friction", "steeringAngleDeadzoneDeg")}, None)}
    elif which == "initData" and meta["init"] is None:
      i = event.initData
      meta["init"] = {"version": safe(lambda: i.version, ""), "gitBranch": safe(lambda: i.gitBranch, ""),
                      "gitCommit": safe(lambda: i.gitCommit, ""), "gitCommitDate": safe(lambda: i.gitCommitDate, "")}
      try:
        for entry in i.params.entries:
          if entry.key in ("LateralProfile", "BradleyMenu"):
            meta["bradley"] = bytes(entry.value).decode(errors="replace")
      except Exception:
        pass
  meta["t0"] = t0
  arrays = {}
  for key, values in series.items():
    arr = np.asarray(values)
    if arr.dtype == np.float64:
      arr = arr.astype(np.float64 if key.endswith(".t") else np.float32)
    arrays[key] = arr
  return arrays, meta


def _interp(arrays, key, t):
  times, values = arrays.get(key.split(".")[0] + ".t"), arrays.get(key)
  if times is None or values is None or len(times) < 2:
    return np.full(len(t), np.nan)
  return np.interp(t, times, values.astype(np.float64))


def _lowpass(x, dt, hz):
  alpha = dt / (dt + 1 / (2 * np.pi * hz))
  out = np.empty_like(x)
  acc = x[0] if len(x) else 0.0
  for k, v in enumerate(x):
    acc += alpha * (v - acc)
    out[k] = acc
  return out


def summarize(arrays: dict, meta: dict) -> dict:
  """A few hundred bytes per segment: which tune ran, how engaged, how well and how smoothly it tracked."""
  def r(x, n=4):
    return None if x is None or not np.isfinite(x) else round(float(x), n)
  out = {"init": meta.get("init"), "alerts": sorted({a["text1"] for a in meta["alerts"] if a["text1"]}),
         "events": sorted({n for e in meta["events"] for n in e["names"]})}
  cp = meta.get("carParams") or {}
  out["carParams"] = {k: cp.get(k) for k in ("steerActuatorDelay", "steerRatio", "centerToFront", "steerAtStandstill", "torque")}
  t = arrays.get("cs.t")
  if t is None or len(t) < 100:
    out["duration_s"] = 0
    return out
  out["duration_s"] = r(t[-1] - t[0], 1)
  v = arrays["cs.vEgo"].astype(np.float64)
  out["speed_mean"], out["speed_max"] = r(v.mean(), 2), r(v.max(), 2)
  lat = _interp(arrays, "cc.latActive", t) > 0.5
  fast = lat & (v > 9.0) & ~(arrays["cs.pressed"] > 0)
  out["lat_active_s"], out["lat_active_fast_s"] = r(lat.sum() * 0.01, 1), r(fast.sum() * 0.01, 1)
  pressed = arrays["cs.pressed"].astype(bool)
  out["override_count"] = int(np.sum(pressed[1:] & ~pressed[:-1] & lat[1:]))
  if "delay.value" in arrays:
    d = arrays["delay.value"]
    out["delay"] = {"min": r(d.min()), "median": r(np.median(d)), "max": r(d.max()),
                    "status_last": int(arrays["delay.status"][-1]), "estimate_last": r(arrays["delay.estimate"][-1])}
  if "torqued.latAccelFactor" in arrays:
    out["torqued"] = {k: r(arrays[f"torqued.{k}"][-1]) for k in ("useParams", "latAccelFactor", "friction", "offset")}
  if "params.steerRatio" in arrays:
    out["params"] = {"steerRatio": r(np.median(arrays["params.steerRatio"])), "roll_abs": r(np.median(np.abs(arrays["params.roll"]))),
                     "angleOffset": r(np.median(arrays["params.angleOffsetAvg"]))}
  if fast.sum() < 300:
    return out
  ct = arrays["ctl.t"]
  active = _interp(arrays, "ctl.active", ct) > 0.5
  vc = _interp(arrays, "cs.vEgo", ct)
  sel = active & (vc > 9.0)
  if "ctl.p" in arrays and sel.sum() > 100:
    err, pterm = arrays["ctl.error"][sel].astype(np.float64), arrays["ctl.p"][sel].astype(np.float64)
    big = np.abs(err) > 0.05
    out["controller"] = {
      "p_over_error": r(np.median(pterm[big] / err[big])) if big.sum() > 20 else None,  # Adv. FP ~1.0; StarPilot = KP_INTERP
      "i_abs_median": r(np.median(np.abs(arrays["ctl.i"][sel]))),
      "jerk_term_used": bool(np.mean(np.abs(arrays.get("ctl.desiredLatJerk", np.zeros(1))[sel] if "ctl.desiredLatJerk" in arrays else 0)) > 1e-4),
      "saturated_frac": r(np.mean(arrays["ctl.saturated"][sel])),
      "tracking_rms": r(np.sqrt(np.mean((arrays["ctl.desiredLatAccel"][sel] - arrays["ctl.actualLatAccel"][sel]) ** 2))),
    }
  torque = _interp(arrays, "cc.torque", t)[fast]
  rate = arrays["cs.rate"].astype(np.float64)[fast]
  if len(torque) > 300:
    hf = torque - _lowpass(torque, 0.01, 1.0)
    dtq = np.diff(torque)
    moving = np.abs(dtq) > 1e-4
    reversals = np.sum((np.sign(dtq[1:]) != np.sign(dtq[:-1])) & moving[1:] & moving[:-1])
    out["smoothness"] = {"torque_hf_rms": r(np.sqrt(np.mean(hf ** 2)), 5),
                         "torque_reversals_per_min": r(reversals / (len(torque) * 0.01 / 60), 1),
                         "steer_rate_rms_deg_s": r(np.sqrt(np.mean(rate ** 2)), 2)}
  return out


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("input", type=Path, help="directory holding <route>--<segment>/ folders")
  ap.add_argument("output", type=Path)
  ap.add_argument("--repo", type=Path, default=REPO, help="openpilot checkout for the log schema")
  ap.add_argument("--force", action="store_true")
  ap.add_argument("--summary", action="store_true", help="write only summary.jsonl (a few hundred bytes per segment)")
  ap.add_argument("--only", nargs="*", default=None, help="segment names or route prefixes to process")
  args = ap.parse_args()
  log = load_schema(args.repo)
  args.output.mkdir(parents=True, exist_ok=True)
  segments = sorted(p for p in args.input.rglob("*") if p.is_dir() and "--" in p.name and log_file(p) is not None)
  if not segments:
    sys.exit(f"no <route>--<segment> folders with rlog/qlog under {args.input}")
  if args.only:
    segments = [p for p in segments if any(p.name == o or p.name.startswith(o + "--") for o in args.only)]
  summary_path = args.output / "summary.jsonl"
  for n, seg in enumerate(segments, 1):
    out = args.output / f"{seg.name}.npz"
    if not args.summary and out.exists() and not args.force:
      continue
    path = log_file(seg)
    try:
      arrays, meta = extract(log, read_bytes(path))
    except Exception as error:
      print(f"[{n}/{len(segments)}] {seg.name}: FAILED {error!r}", flush=True)
      continue
    meta["source"] = path.name
    if args.summary:
      try:
        row = summarize(arrays, meta)
      except Exception as error:
        row = {"error": repr(error)}
      row.update(segment=seg.name, source=path.name)
      with open(summary_path, "a") as f:
        f.write(json.dumps(row, default=str, separators=(",", ":")) + "\n")
      print(f"[{n}/{len(segments)}] {seg.name}: summarized", flush=True)
      continue
    np.savez_compressed(out, **arrays)
    (args.output / f"{seg.name}.json").write_text(json.dumps(meta, indent=1, default=str))
    print(f"[{n}/{len(segments)}] {seg.name}: {path.name} -> {os.path.getsize(out) // 1024} KB", flush=True)


if __name__ == "__main__":
  main()
