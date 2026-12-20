"""Where everything lives under the data volume, and the names the device may use.

  <data>/bradley_connect.db
  <data>/store/<device>/<route>/<segment>/qlog.zst, rlog.zst, qcamera.ts, fcamera.hevc   as uploaded
  <data>/derived/<device>/<route>/                                                       made by the worker
      seg/<n>.json            per-segment stats, series and events (from the qlog)
      seg/<n>.<log>.npz/.json analysis arrays (extract_lateral) from the rlog, or the qlog until the rlog arrives
      thumbs/<n>.jpg          one frame per segment; poster.jpg, sprite.jpg (hover scrubbing)
      timeline.json           the drive page's charts and markers; video.mp4 and hd.mp4 with their segment maps
  <data>/sidecars/<device>/<route>.json   the device's steering-watch file for the drive
  <data>/tailscale/                       the embedded Tailscale node's state
"""
import os
import re

UPLOADABLE = ("qlog", "qlog.zst", "qlog.bz2", "rlog", "rlog.zst", "rlog.bz2", "qcamera.ts", "fcamera.hevc", "ecamera.hevc",
              "dcamera.hevc")
QLOGS = ("qlog.zst", "qlog.bz2", "qlog")
RLOGS = ("rlog.zst", "rlog.bz2", "rlog")
# 0000002a--5c3a2b1d1e--12 (counter--random--segment), or the older 2024-01-31--17-45-00--12
SEGMENT_RE = re.compile(r"^(?P<route>[0-9A-Za-z_-]{4,64}--[0-9A-Za-z_-]{2,64})--(?P<idx>\d{1,5})$")
ROUTE_RE = re.compile(r"^[0-9A-Za-z_-]{4,64}--[0-9A-Za-z_-]{2,64}$")
DEVICE_RE = re.compile(r"^[0-9a-f]{16}$")


def split_segment(name: str) -> tuple[str, int] | None:
  m = SEGMENT_RE.match(name or "")
  if m is None or ".." in name:
    return None
  return m.group("route"), int(m.group("idx"))


def valid_route(name: str) -> bool:
  return bool(ROUTE_RE.match(name or "")) and ".." not in name


class Paths:
  def __init__(self, data_dir: str):
    self.data = data_dir

  def raw(self, device: str, route: str, idx: int | None = None, name: str | None = None) -> str:
    assert DEVICE_RE.match(device) and valid_route(route)
    parts = [self.data, "store", device, route]
    if idx is not None:
      parts.append(str(int(idx)))
      if name is not None:
        assert name in UPLOADABLE
        parts.append(name)
    return os.path.join(*parts)

  def derived(self, device: str, route: str, *rest: str) -> str:
    assert DEVICE_RE.match(device) and valid_route(route)
    for part in rest:
      assert part and "/" not in part and part not in (".", "..")
    return os.path.join(self.data, "derived", device, route, *rest)

  def sidecar(self, device: str, route: str) -> str:
    assert DEVICE_RE.match(device) and valid_route(route)
    return os.path.join(self.data, "sidecars", device, route + ".json")

  def tmp(self) -> str:
    return os.path.join(self.data, "tmp")


def first_present(directory: str, names) -> str | None:
  for name in names:
    path = os.path.join(directory, name)
    if os.path.isfile(path):
      return path
  return None


def dir_size(path: str) -> int:
  total = 0
  for root, _dirs, files in os.walk(path):
    for f in files:
      try:
        total += os.path.getsize(os.path.join(root, f))
      except OSError:
        pass
  return total
