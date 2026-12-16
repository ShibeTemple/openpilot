#!/usr/bin/env python3
"""scarab_buildd: compile Scarab (openpilot 1.0's driving model) on the device, after boot, while parked.

Scarab ships as ONNX and has to be compiled for this device's GPU. That used to happen inside the boot build, so a
compile that ran out of memory, faulted the GPU or just took long stopped openpilot from starting. Now openpilot
builds and boots exactly as before with the bundled Cheddar model, and this process compiles Scarab afterwards:

  * only with the car off (the manager stops it, and the compile with it, when the car starts)
  * BOOT_SETTLE_S after boot, or right away when START NOW is pressed in Bradley's menu, at the lowest CPU priority
  * at most MAX_ATTEMPTS times per software version: a compile that crashed the device or was cut off is counted,
    so it can never turn into a reboot loop. A compile stopped because the car started is not counted. START NOW
    after the limit allows one more try.

The result is only used once modeld verifies it (manager.compiled_scarab), and modeld falls back to Cheddar if it
cannot load it. State, the START NOW request and the compiler's log are kept next to the model store:
scarab-build.json, scarab-build.request, scarab-build.log. Bradley's menu shows them through ui_status().
"""
from __future__ import annotations

import ctypes
from dataclasses import dataclass
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time

from openpilot.starpilot.models import manager
from openpilot.starpilot.models.catalog import COMPILER_REVISION, SCARAB_MODEL_ID, SCARAB_ONNX_SHA256, SCARAB_VERSION

REPO = Path(__file__).resolve().parents[3]
COMPILER = REPO / "scripts/model_compiler.py"
MAX_ATTEMPTS = 2
BOOT_SETTLE_S = 180.  # let the boot, the UI and the first network/update checks finish first
REQUEST_POLL_S = 1.
MIN_FREE_BYTES = 1024 * 1024 * 1024
LOG_TAIL_BYTES = 4096
LOG_READ_LIMIT = 64 * 1024
BOOT_ID = Path("/proc/sys/kernel/random/boot_id")
PR_SET_PDEATHSIG = 1
_BOOT_CLOCK = getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC)  # time since boot on Linux


def _wall() -> float:
  # the status file's timestamps are read by another process (Bradley's menu) and kept across restarts
  return time.time()  # noqa: TID251


def state_path(root: Path) -> Path:
  return root / "scarab-build.json"


def request_path(root: Path) -> Path:
  return root / "scarab-build.request"


def log_path(root: Path) -> Path:
  return root / "scarab-build.log"


def software_key(repo: Path = REPO) -> str:
  """A new software version (or Scarab/compiler change) gets fresh attempts."""
  try:
    commit = subprocess.run(["git", "-C", str(repo), "rev-parse", "HEAD"], capture_output=True, text=True,
                            timeout=10, check=True).stdout.strip()
  except (OSError, subprocess.SubprocessError):
    commit = "unknown"
  return f"{commit}:{SCARAB_ONNX_SHA256}:{COMPILER_REVISION}:{SCARAB_VERSION}"


def boot_id() -> str:
  try:
    return BOOT_ID.read_text().strip()
  except OSError:
    return ""


def read_state(root: Path) -> dict:
  try:
    return manager.read_json(state_path(root), 16384)
  except (OSError, ValueError):
    return {}


def load_state(root: Path, key: str) -> dict:
  state = read_state(root)
  if state.get("key") != key or type(state.get("attempts")) is not int or state["attempts"] < 0:
    return {"key": key, "attempts": 0, "status": "pending", "message": ""}
  return state


def save_state(root: Path, state: dict) -> None:
  manager.atomic_json(state_path(root), {**state, "updated": int(_wall())})


# ---- START NOW ---------------------------------------------------------------------------------------------------
def request_start(root: Path = manager.ROOT) -> None:
  """Bradley's menu: compile now instead of after the boot delay, or try again after a failure."""
  manager.atomic_json(request_path(root), {"requested": int(_wall())})


def start_requested(root: Path) -> bool:
  return request_path(root).is_file()


def take_request(root: Path) -> bool:
  try:
    request_path(root).unlink()
    return True
  except FileNotFoundError:
    return False


def plan(state: dict, *, compiled: bool, requested: bool = False) -> tuple[str, dict]:
  """('done' | 'give_up' | 'compile', state). A pure decision, so every path is tested off the device."""
  state = dict(state)
  if compiled:
    state.update(status="done", message="")
    return "done", state
  if state.get("status") == "running":
    # The last compile never reported back: the device lost power, rebooted or crashed while compiling.
    state.update(status="interrupted", message="The last Scarab compile did not finish")
  if state["attempts"] >= MAX_ATTEMPTS:
    if not requested:
      return "give_up", state
    state["attempts"] = MAX_ATTEMPTS - 1  # START NOW after the limit: one more try, chosen by the driver
  return "compile", state


def clean_partial(models: Path) -> None:
  """model_compiler stages in .<id>-compile-* next to the output; a killed compile leaves one behind (~80 MB)."""
  for leftover in models.glob(f".{SCARAB_MODEL_ID}-compile-*"):
    if leftover.is_dir() and not leftover.is_symlink():
      shutil.rmtree(leftover, ignore_errors=True)


def _die_with_parent() -> None:
  # Linux: if this daemon is SIGKILLed, the compiler must not keep using the GPU into the drive.
  try:
    ctypes.CDLL(None, use_errno=True).prctl(PR_SET_PDEATHSIG, signal.SIGKILL)
  except (AttributeError, OSError):
    pass


def compile_command(models: Path) -> list[str]:
  return [sys.executable, str(COMPILER), "--model", SCARAB_MODEL_ID, "--version", SCARAB_VERSION,
          "--input-dir", str(models), "--output-dir", str(models)]


def compile_env() -> dict[str, str]:
  env = dict(os.environ)
  # unbuffered: the log is the progress the menu shows, so each line has to reach it when printed
  env.update(PYTHONPATH=str(REPO), PYTHONDONTWRITEBYTECODE="1", PYTHONUNBUFFERED="1", MODEL_COMPILER_DIE_WITH_PARENT="1")
  return env


def tail(path: Path, limit: int = LOG_TAIL_BYTES) -> str:
  try:
    with path.open("rb") as log:
      log.seek(max(0, log.seek(0, os.SEEK_END) - limit))
      return log.read().decode("utf-8", "replace")
  except OSError:
    return ""


class Stopped(Exception):
  pass


def _raise_stopped(signum, frame):
  raise Stopped


def _settle(root: Path, state: dict, settle_s: float, uptime, sleep) -> None:
  """Wait out the boot delay, unless START NOW is pressed. The menu shows when it starts."""
  remaining = settle_s - uptime()
  if remaining <= 0 or take_request(root):
    return
  save_state(root, {**state, "status": "pending", "starts_at": int(_wall() + remaining), "message": ""})
  deadline = uptime() + remaining
  while uptime() < deadline:
    if take_request(root):
      return
    sleep(min(REQUEST_POLL_S, max(0., deadline - uptime())))


def run(root: Path = manager.ROOT, models: Path = manager.SHIPPED_MODELS, *, settle_s: float = BOOT_SETTLE_S,
        compiled=manager.compiled_scarab, uptime=lambda: time.clock_gettime(_BOOT_CLOCK),
        sleep=time.sleep, popen=subprocess.Popen, key: str | None = None, requested: bool = False) -> str:
  """One pass: compile Scarab if it is needed and allowed. Returns what happened."""
  key = key if key is not None else software_key()
  requested = requested or take_request(root)
  decision, state = plan(load_state(root, key), compiled=compiled() is not None, requested=requested)
  state.pop("starts_at", None)
  save_state(root, state)
  if decision != "compile":
    return decision

  clean_partial(models)
  if not requested:
    _settle(root, state, settle_s, uptime, sleep)
  if shutil.disk_usage(models).free < MIN_FREE_BYTES:
    save_state(root, {**state, "status": "no_space", "message": "Not enough free space to compile Scarab (1 GB needed)"})
    return "no_space"

  state.update(attempts=state["attempts"] + 1, status="running", boot_id=boot_id(), message="",
               started=int(_wall()))
  save_state(root, state)  # written before the GPU is touched: a crash from here on counts as an attempt

  log_path(root).parent.mkdir(parents=True, exist_ok=True)
  with log_path(root).open("wb") as log:
    child = popen(compile_command(models), cwd=REPO, env=compile_env(), stdin=subprocess.DEVNULL, stdout=log,
                  stderr=subprocess.STDOUT, start_new_session=True, preexec_fn=_die_with_parent)
    try:
      returncode = child.wait()
    except Stopped:
      # The car started (or the manager is shutting down): stop now, it does not count as an attempt.
      for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, signal.SIG_IGN)  # a second stop must not leave the attempt marked as running
      try:
        os.killpg(child.pid, signal.SIGKILL)
      except (ProcessLookupError, PermissionError):
        pass
      child.wait()
      clean_partial(models)
      save_state(root, {**state, "attempts": state["attempts"] - 1, "status": "pending",
                        "message": "Stopped when the car started; it continues the next time the car is off"})
      return "stopped"

  if returncode == 0 and compiled() is not None:
    save_state(root, {**state, "status": "done", "message": "", "finished": int(_wall())})
    return "done"
  clean_partial(models)
  save_state(root, {**state, "status": "failed", "message": f"Compiler exited {returncode}: {tail(log_path(root))}"})
  return "failed"


def serve(root: Path = manager.ROOT, *, sleep=time.sleep, run_once=run, passes: int | None = None) -> None:
  """Run once, then stay up while parked so START NOW can start another pass without a restart."""
  result = run_once(root)
  polls = 0
  while passes is None or polls < passes:
    polls += 1
    if result == "done":
      take_request(root)  # nothing to do: a press after it finished is simply cleared
    elif start_requested(root):
      result = run_once(root)
      continue
    sleep(REQUEST_POLL_S * 2)


# ---- what Bradley's menu shows -------------------------------------------------------------------------------------
GREEN, YELLOW, RED = "green", "yellow", "red"
_LINE = re.compile(r"^\s*\[(\d+)/(\d+)\] enqueue")
# compile.py compiles the driving model, then a camera warp per camera resolution. Most of the time on the device
# goes into the model's first run (building its GPU kernels), which prints nothing until it is done.
JIT_WEIGHTS = (0.80, 0.08, 0.08)


@dataclass(frozen=True)
class UiStatus:
  level: str      # GREEN | YELLOW | RED
  title: str      # after "Scarab Model: "
  detail: str     # second line
  can_start: bool
  button: str     # START NOW or RETRY


def parse_progress(log_text: str) -> tuple[int, str]:
  """(percent, current step) from the compiler's output."""
  if any(line.startswith("Compiled ") for line in log_text.splitlines()):
    return 100, "Done"
  if any(line.startswith("Saved JITs") for line in log_text.splitlines()):
    return 99, "Saving"
  jit, fraction, phase, total = -1, 0., "Loading Scarab", 0
  for line in log_text.splitlines():
    if line.startswith("capture + replay"):
      jit, fraction, phase = jit + 1, 0.05, "Building GPU kernels" if jit < 0 else "Building camera warps"
    elif line.startswith("pickle round trip"):
      fraction, phase = 0.75, "Checking the compiled model" if jit == 0 else phase
    elif (match := _LINE.match(line)) is not None and jit >= 0:
      index, total = int(match.group(1)), int(match.group(2))
      fraction = (0.05 + 0.65 * index / total if fraction < 0.75 else
                  min(0.98, fraction + 0.25 / (2 * total)))
      if jit == 0 and fraction < 0.75:
        phase = "Testing the compiled model"
  if jit < 0:
    return 1, phase
  done = sum(JIT_WEIGHTS[:jit]) + JIT_WEIGHTS[min(jit, len(JIT_WEIGHTS) - 1)] * fraction
  return max(1, min(98, int(100 * done / sum(JIT_WEIGHTS)))), phase


def _minutes(seconds: float) -> str:
  seconds = max(0, int(seconds))
  return f"{seconds // 60}:{seconds % 60:02d}"


def _first_line(message: str) -> str:
  lines = [line.strip() for line in message.splitlines() if line.strip()]
  error = next((line for line in reversed(lines) if "Error" in line or "error" in line), None)
  return (error or (lines[0] if lines else ""))[:160]


def ui_status(root: Path = manager.ROOT, *, onroad: bool, compiled: bool, now: float | None = None) -> UiStatus:
  now = _wall() if now is None else now
  state = read_state(root)
  status = state.get("status", "")
  attempts = state.get("attempts", 0) if type(state.get("attempts")) is int else 0
  if compiled:
    return UiStatus(GREEN, "Ready", "Compiled for this comma. Scarab drives when it is the selected model.", False, "START NOW")
  if status == "running" and not onroad:
    percent, phase = parse_progress(tail(log_path(root), LOG_READ_LIMIT))
    started = state.get("started")
    elapsed = f" · {_minutes(now - started)} elapsed" if isinstance(started, int) else ""
    return UiStatus(YELLOW, f"Compiling {percent}%", f"{phase}{elapsed} · stops if the car starts", False, "START NOW")
  if start_requested(root):
    return UiStatus(YELLOW, "Starting", "Starts within a few seconds with the car off", False, "START NOW")
  if status in ("failed", "interrupted"):
    if attempts >= MAX_ATTEMPTS:
      return UiStatus(RED, f"Stopped after {attempts} tries", _first_line(state.get("message", "")) +
                      " · Cheddar drives. RETRY tries once more.", not onroad, "RETRY")
    return UiStatus(RED, f"Try {attempts} of {MAX_ATTEMPTS} failed", _first_line(state.get("message", "")) +
                    " · It tries again the next time the car is off.", not onroad, "RETRY")
  if status == "no_space":
    return UiStatus(RED, "Needs space", state.get("message", ""), not onroad, "RETRY")
  if onroad:
    return UiStatus(YELLOW, "Waiting for the car to be off", "Cheddar drives until Scarab is compiled", False, "START NOW")
  starts_at = state.get("starts_at")
  if status == "pending" and isinstance(starts_at, int) and starts_at > now:
    return UiStatus(YELLOW, f"Starts in {_minutes(starts_at - now)}", "Or press START NOW · takes a few minutes, car off",
                    True, "START NOW")
  message = state.get("message", "") if status == "pending" else ""
  return UiStatus(YELLOW, "Pending", message or "Compiles a few minutes after boot with the car off", True, "START NOW")


def main() -> None:
  from openpilot.common.swaglog import cloudlog
  try:
    os.nice(19)
  except OSError:
    pass
  signal.signal(signal.SIGINT, _raise_stopped)
  signal.signal(signal.SIGTERM, _raise_stopped)

  def run_logged(root):
    result = run(root)
    cloudlog.warning(f"scarab_buildd: {result}")
    return result

  try:
    serve(run_once=run_logged)
  except Stopped:
    return  # stopped while waiting: nothing to record


if __name__ == "__main__":
  main()
