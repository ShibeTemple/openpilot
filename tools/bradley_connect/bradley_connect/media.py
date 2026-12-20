"""ffmpeg: thumbnails, the hover-scrub sprite, and each drive's videos (stream copies: no re-encoding, little memory).

The road camera's small video (qcamera.ts: H.264, 526x330, 20 fps, one file per minute) becomes video.mp4; the full
camera (fcamera.hevc: raw H.265, 1928x1208, 20 fps) becomes hd.mp4 when you ask for it. Both are concatenated in segment
order with the start of each segment recorded, so the player maps video time to drive time even with a minute missing.
"""
import json
import os
import shutil
import subprocess
import tempfile

FFMPEG = shutil.which("ffmpeg") or "ffmpeg"
FFPROBE = shutil.which("ffprobe") or "ffprobe"
THUMB_WIDTH = 480
SPRITE_WIDTH = 240
SPRITE_MAX = 60
TIMEOUT = 1800


def _run(args: list[str], timeout: float = TIMEOUT) -> None:
  result = subprocess.run(args, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                          timeout=timeout, check=False)
  if result.returncode != 0:
    raise RuntimeError(f"{os.path.basename(args[0])} failed: {result.stderr.decode(errors='replace')[-600:]}")


def available() -> bool:
  return shutil.which("ffmpeg") is not None and shutil.which("ffprobe") is not None


def duration(path: str) -> float | None:
  try:
    result = subprocess.run([FFPROBE, "-v", "error", "-show_entries", "format=duration", "-of", "json", path],
                            capture_output=True, timeout=120, check=False)
    value = float(json.loads(result.stdout or b"{}").get("format", {}).get("duration", "nan"))
    return value if value > 0 else None
  except (OSError, ValueError, subprocess.TimeoutExpired):
    return None


def _replace(tmp: str, dst: str) -> None:
  os.makedirs(os.path.dirname(dst), exist_ok=True)
  os.replace(tmp, dst)


def thumbnail(src: str, dst: str, at: float = 20.0, width: int = THUMB_WIDTH, raw_hevc: bool = False) -> None:
  tmp = dst + ".tmp.jpg"
  os.makedirs(os.path.dirname(dst), exist_ok=True)
  pre = ["-f", "hevc", "-r", "20"] if raw_hevc else []
  for seek in (at, 1.0, 0.0):
    try:
      _run([FFMPEG, "-y", "-v", "error", "-ss", f"{seek:.2f}", *pre, "-i", src, "-frames:v", "1",
            "-vf", f"scale={width}:-2", "-q:v", "4", tmp], timeout=120)
      if os.path.getsize(tmp) > 0:
        _replace(tmp, dst)
        return
    except (RuntimeError, OSError):
      continue
  raise RuntimeError(f"no frame in {os.path.basename(src)}")


def sprite(frames: list[str], dst: str, width: int = SPRITE_WIDTH) -> int:
  """One image with `frames` side by side (scaled to `width`), for scrubbing a drive's card. Returns the frame count."""
  if not frames:
    raise ValueError("no frames")
  if len(frames) > SPRITE_MAX:
    step = len(frames) / SPRITE_MAX
    frames = [frames[int(i * step)] for i in range(SPRITE_MAX)]
  with tempfile.TemporaryDirectory(dir=os.path.dirname(dst) or None) as work:
    listing = os.path.join(work, "frames.txt")
    with open(listing, "w") as f:
      for frame in frames:
        f.write(f"file '{_quote(frame)}'\n")
    tmp = os.path.join(work, "sprite.jpg")
    _run([FFMPEG, "-y", "-v", "error", "-f", "concat", "-safe", "0", "-i", listing,
          "-vf", f"scale={width}:-2,tile={len(frames)}x1", "-frames:v", "1", "-q:v", "5", tmp], timeout=300)
    _replace(tmp, dst)
  return len(frames)


def _quote(path: str) -> str:
  return os.path.abspath(path).replace("'", "'\\''")


def concat(parts: list[tuple[int, str]], dst: str, raw_hevc: bool = False) -> list[list[float]]:
  """Join segment videos in order into one faststart MP4 without re-encoding.

  parts: [(segment index, file)], returns [[segment index, start in the video (s), duration (s)], ...]."""
  os.makedirs(os.path.dirname(dst), exist_ok=True)
  with tempfile.TemporaryDirectory(dir=os.path.dirname(dst)) as work:
    pieces = []
    for idx, path in parts:
      if raw_hevc:  # a raw stream has no timestamps: wrap it in MP4 at 20 fps first
        piece = os.path.join(work, f"{idx}.mp4")
        try:
          _run([FFMPEG, "-y", "-v", "error", "-fflags", "+genpts", "-r", "20", "-f", "hevc", "-i", path, "-c", "copy",
                "-tag:v", "hvc1", piece])
        except RuntimeError:
          continue
      else:
        piece = path
      length = duration(piece)
      if length:
        pieces.append((idx, piece, length))
    if not pieces:
      raise RuntimeError("no playable segments")
    listing = os.path.join(work, "parts.txt")
    with open(listing, "w") as f:
      for _, piece, _length in pieces:
        f.write(f"file '{_quote(piece)}'\n")
    tmp = os.path.join(work, "out.mp4")
    args = [FFMPEG, "-y", "-v", "error", "-f", "concat", "-safe", "0", "-i", listing, "-map", "0:v:0", "-map", "0:a?",
            "-c", "copy", "-movflags", "+faststart"]
    if raw_hevc:
      args += ["-tag:v", "hvc1"]
    _run(args + [tmp])
    _replace(tmp, dst)
  out, start = [], 0.0
  for idx, _piece, length in pieces:
    out.append([idx, round(start, 3), round(length, 3)])
    start += length
  return out
