"""Synthetic drives for the tests: real cereal messages (vendored schema) and real H.264 / H.265 files from ffmpeg."""
import math
import os
import subprocess

import zstandard

from bradley_connect import logs

WALL0 = 1_796_000_000  # 2026-12-01


def segment_log(route_index: int, idx: int, seconds: float = 6.0, hz: float = 10.0, seg_len: float = 60.0) -> bytes:
  """One segment's log: a drive engaged except for a few seconds, a takeover, an alert, a bookmark, GPS."""
  log = logs.schema()
  t0 = int((1000 + route_index * 10000 + idx * seg_len) * 1e9)
  out = []

  def add(t, **kw):
    out.append(log.Event.new_message(logMonoTime=t0 + int(t * 1e9), valid=True, **kw).to_bytes())

  drive_start = 1000 + route_index * 10000 - 2.0  # loggerd's one initData for the drive heads every segment
  out.append(log.Event.new_message(logMonoTime=int(drive_start * 1e9), valid=True, initData={
    "version": "0.11.3", "gitBranch": "mazda-starpilot", "gitCommit": "abc123", "dirty": False,
    "wallTimeNanos": int((WALL0 + route_index * 86400 - 2.0) * 1e9)}).to_bytes())
  add(0.001, carParams={"carFingerprint": "MAZDA_CX_30"})
  n = int(seconds * hz)
  for k in range(n):
    t = k / hz
    abs_t = idx * seg_len + t
    v = 25.0 + 3.0 * math.sin(abs_t / 20)
    curve = 1.2 * math.sin(abs_t / 4)
    engaged = not (2.0 <= t < 3.0)
    pressed = 2.0 <= t < 2.3
    add(t, carState={"vEgo": v, "steeringAngleDeg": 10 * curve, "steeringPressed": pressed})
    add(t + 0.001, selfdriveState={"enabled": engaged, "active": engaged,
                                   "alertText1": "Take Control" if 4.0 <= t < 4.5 else "", "alertText2": ""})
    add(t + 0.002, carControl={"latActive": engaged, "actuators": {"torque": 0.3 * curve}})
    add(t + 0.003, carOutput={"actuatorsOutput": {"torque": 0.3 * curve}})
    lag = 0.8 if 3.0 <= t < 4.0 else 1.0  # late into the curve for a second
    add(t + 0.004, controlsState={"lateralControlState": {"torqueState": {
      "active": engaged, "desiredLateralAccel": curve, "actualLateralAccel": curve * lag, "error": curve * (1 - lag)}}})
    stop = t >= seconds - 1.0
    add(t + 0.0045, longitudinalPlan={"aTarget": -1.0 if stop else 0.2, "shouldStop": stop, "hasLead": True})
    add(t + 0.0046, radarState={"leadOne": {"present": True, "dRel": 30.0 - t, "vLead": v - 1.0, "radar": True}})
    if k % int(hz) == 0:
      add(t + 0.005, gpsLocationExternal={"latitude": 37.0 + abs_t * 1e-4, "longitude": -122.0 + abs_t * 1e-4,
                                          "hasFix": True})
      add(t + 0.006, lateralDelay={"lateralDelay": 0.47, "lateralDelayEstimate": 0.47, "status": "estimated"})
      add(t + 0.007, lateralTorqueParameters={"frictionCoefficientFiltered": 0.21, "latAccelFactorFiltered": 1.5,
                                              "useParams": True, "valid": True})
  if idx == 0:
    add(1.5, userBookmark={})
  return b"".join(out)


def write_segment(root: str, route: str, route_index: int, idx: int, video: bool = True, hd: bool = False,
                  rlog: bool = False, seconds: float = 6.0) -> str:
  folder = os.path.join(root, f"{route}--{idx}")
  os.makedirs(folder, exist_ok=True)
  cctx = zstandard.ZstdCompressor()
  with open(os.path.join(folder, "qlog.zst"), "wb") as f:
    f.write(cctx.compress(segment_log(route_index, idx, seconds, 10.0)))
  if rlog:
    with open(os.path.join(folder, "rlog.zst"), "wb") as f:
      f.write(cctx.compress(segment_log(route_index, idx, seconds, 100.0)))
  if video:
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-f", "lavfi", "-i", f"testsrc2=size=526x330:rate=20:duration={seconds}",
                    "-c:v", "libx264", "-preset", "ultrafast", "-pix_fmt", "yuv420p", "-f", "mpegts",
                    os.path.join(folder, "qcamera.ts")], check=True)
  if hd:
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-f", "lavfi", "-i", f"testsrc2=size=640x400:rate=20:duration={seconds}",
                    "-c:v", "libx265", "-preset", "ultrafast", "-x265-params", "log-level=error", "-pix_fmt", "yuv420p",
                    "-f", "hevc", os.path.join(folder, "fcamera.hevc")], check=True)
  return folder
