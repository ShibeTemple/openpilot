#!/usr/bin/env python3
"""scarab_buildd: compile Scarab (openpilot 1.0's driving model) on the device, after boot, while parked.

Scarab ships as ONNX and has to be compiled for this device's GPU. That used to happen inside the boot build, so a
compile that ran out of memory, faulted the GPU or just took long stopped openpilot from starting. Now openpilot
builds and boots exactly as before with the bundled Cheddar model, and this process compiles Scarab afterwards:

  * only with the car off (the manager stops it, and the compile with it, when the car starts)
  * a few minutes after boot, at the lowest CPU priority
  * at most MAX_ATTEMPTS times per software version: a compile that crashed the device or was cut off is counted,
    so it can never turn into a reboot loop. A compile stopped because the car started is not counted.

The result is only used once modeld verifies it (manager.compiled_scarab), and modeld falls back to Cheddar if it
cannot load it. State and the compiler's log are kept next to the model store: scarab-build.json, scarab-build.log.
"""
from __future__ import annotations

import ctypes
import os
from pathlib import Path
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
MIN_FREE_BYTES = 1024 * 1024 * 1024
LOG_TAIL_BYTES = 4096
BOOT_ID = Path("/proc/sys/kernel/random/boot_id")
PR_SET_PDEATHSIG = 1


def state_path(root: Path) -> Path:
  return root / "scarab-build.json"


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


def load_state(root: Path, key: str) -> dict:
  try:
    state = manager.read_json(state_path(root), 16384)
  except (OSError, ValueError):
    state = {}
  if state.get("key") != key or type(state.get("attempts")) is not int or state["attempts"] < 0:
    return {"key": key, "attempts": 0, "status": "pending", "message": ""}
  return state


def save_state(root: Path, state: dict) -> None:
  manager.atomic_json(state_path(root), {**state, "updated": int(time.time())})


def plan(state: dict, *, compiled: bool) -> tuple[str, dict]:
  """('done' | 'give_up' | 'compile', state). A pure decision, so every path is tested off the device."""
  state = dict(state)
  if compiled:
    state.update(status="done", message="")
    return "done", state
  if state.get("status") == "running":
    # The last compile never reported back: the device lost power, rebooted or crashed while compiling.
    state.update(status="interrupted", message="The last Scarab compile did not finish")
  if state["attempts"] >= MAX_ATTEMPTS:
    return "give_up", state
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
  env.update(PYTHONPATH=str(REPO), PYTHONDONTWRITEBYTECODE="1", MODEL_COMPILER_DIE_WITH_PARENT="1")
  return env


def tail(path: Path) -> str:
  try:
    with path.open("rb") as log:
      log.seek(max(0, log.seek(0, os.SEEK_END) - LOG_TAIL_BYTES))
      return log.read().decode("utf-8", "replace")
  except OSError:
    return ""


class Stopped(Exception):
  pass


def _raise_stopped(signum, frame):
  raise Stopped


def run(root: Path = manager.ROOT, models: Path = manager.SHIPPED_MODELS, *, settle_s: float = BOOT_SETTLE_S,
        compiled=manager.compiled_scarab, uptime=lambda: time.clock_gettime(time.CLOCK_BOOTTIME),
        sleep=time.sleep, popen=subprocess.Popen, key: str | None = None) -> str:
  key = key if key is not None else software_key()
  decision, state = plan(load_state(root, key), compiled=compiled() is not None)
  save_state(root, state)
  if decision != "compile":
    return decision

  clean_partial(models)
  remaining = settle_s - uptime()
  if remaining > 0:
    sleep(remaining)
  if shutil.disk_usage(models).free < MIN_FREE_BYTES:
    save_state(root, {**state, "status": "waiting", "message": "Not enough free space to compile Scarab"})
    return "no_space"

  state.update(attempts=state["attempts"] + 1, status="running", boot_id=boot_id(), message="",
               started=int(time.time()))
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
    save_state(root, {**state, "status": "done", "message": ""})
    return "done"
  clean_partial(models)
  save_state(root, {**state, "status": "failed", "message": f"Compiler exited {returncode}: {tail(log_path(root))}"})
  return "failed"


def main() -> None:
  from openpilot.common.swaglog import cloudlog
  try:
    os.nice(19)
  except OSError:
    pass
  signal.signal(signal.SIGINT, _raise_stopped)
  signal.signal(signal.SIGTERM, _raise_stopped)
  try:
    result = run()
  except Stopped:
    return  # stopped before the compile began: nothing to record
  cloudlog.warning(f"scarab_buildd: {result}")


if __name__ == "__main__":
  main()
