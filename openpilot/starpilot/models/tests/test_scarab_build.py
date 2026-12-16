import json
import signal
from types import SimpleNamespace

import pytest

from openpilot.starpilot.models import scarab_build
from openpilot.starpilot.models.scarab_build import MAX_ATTEMPTS, Stopped, plan, run, state_path

KEY = "commit:onnx:compiler:v16"
COMPILED = (object(), "sha", 1)


class FakeChild:
  def __init__(self, returncode=0, on_wait=None, pid=4242):
    self.returncode, self.on_wait, self.pid = returncode, on_wait, pid
    self.waits = 0

  def wait(self):
    self.waits += 1
    if self.on_wait is not None and self.waits == 1:
      self.on_wait()
    return self.returncode


def state(root):
  return json.loads(state_path(root).read_text())


def start(tmp_path, *, compiled_after=True, child=None, compiled_before=False, key=KEY, uptime=1000.):
  root, models = tmp_path / "store", tmp_path / "models"
  models.mkdir(exist_ok=True)
  launched = []
  child = child or FakeChild()
  done = {"value": compiled_before}

  def popen(command, **kwargs):
    launched.append(SimpleNamespace(command=command, **kwargs))
    if compiled_after and child.returncode == 0:
      done["value"] = True
    return child

  result = run(root, models, settle_s=180., compiled=lambda: COMPILED if done["value"] else None,
               uptime=lambda: uptime, sleep=lambda s: None, popen=popen, key=key)
  return result, root, launched


def test_already_compiled_never_launches_the_compiler(tmp_path):
  result, root, launched = start(tmp_path, compiled_before=True)
  assert result == "done" and launched == []
  assert state(root)["status"] == "done"


def test_compiles_once_with_the_device_compiler_and_records_done(tmp_path):
  result, root, launched = start(tmp_path)
  assert result == "done"
  assert len(launched) == 1
  command = launched[0].command
  assert command[1].endswith("scripts/model_compiler.py")
  assert command[command.index("--model") + 1] == "scarab"
  assert command[command.index("--version") + 1] == "v16"
  assert launched[0].start_new_session is True  # its own group, so the whole compile can be stopped at once
  assert launched[0].env["MODEL_COMPILER_DIE_WITH_PARENT"] == "1"
  assert state(root)["status"] == "done" and state(root)["attempts"] == 1


class Clock:
  def __init__(self, uptime):
    self.uptime, self.slept = uptime, []

  def sleep(self, seconds):
    self.slept.append(seconds)
    self.uptime += seconds


def test_waits_for_the_boot_to_settle_before_compiling(tmp_path):
  clock = Clock(30.)
  root, models = tmp_path / "store", tmp_path / "models"
  models.mkdir()
  run(root, models, settle_s=180., compiled=lambda: None, uptime=lambda: clock.uptime, sleep=clock.sleep,
      popen=lambda *a, **k: FakeChild(returncode=1), key=KEY)
  assert sum(clock.slept) == 150.


def test_start_now_during_the_wait_starts_right_away(tmp_path):
  clock = Clock(30.)
  root, models = tmp_path / "store", tmp_path / "models"
  models.mkdir()
  launched = []

  def sleep(seconds):
    clock.sleep(seconds)
    if clock.uptime >= 40.:
      scarab_build.request_start(root)  # pressed 10 s into the wait

  run(root, models, settle_s=180., compiled=lambda: None, uptime=lambda: clock.uptime, sleep=sleep,
      popen=lambda *a, **k: launched.append(a) or FakeChild(returncode=1), key=KEY)
  assert len(launched) == 1 and clock.uptime < 45.
  assert not scarab_build.start_requested(root)


def test_the_menu_shows_when_the_wait_ends(tmp_path):
  clock = Clock(30.)
  root, models = tmp_path / "store", tmp_path / "models"
  models.mkdir()
  seen = []

  def sleep(seconds):
    seen.append(scarab_build.ui_status(root, onroad=False, compiled=False))
    clock.sleep(seconds)

  run(root, models, settle_s=180., compiled=lambda: None, uptime=lambda: clock.uptime, sleep=sleep,
      popen=lambda *a, **k: FakeChild(returncode=1), key=KEY)
  assert seen[0].title.startswith("Starts in 2:") and seen[0].can_start


def test_a_failed_compile_is_recorded_and_retried_only_up_to_the_limit(tmp_path):
  for attempt in range(1, MAX_ATTEMPTS + 1):
    result, root, launched = start(tmp_path, compiled_after=False, child=FakeChild(returncode=1))
    assert result == "failed" and len(launched) == 1
    assert state(root)["attempts"] == attempt and state(root)["status"] == "failed"
  result, root, launched = start(tmp_path, compiled_after=False, child=FakeChild(returncode=1))
  assert result == "give_up" and launched == []


def test_a_compile_that_never_reported_back_counts_so_a_crash_cannot_loop(tmp_path):
  # A compile that crashed the device leaves the state at "running" with the attempt already counted.
  root = tmp_path / "store"
  for _ in range(MAX_ATTEMPTS):
    scarab_build.save_state(root, {**scarab_build.load_state(root, KEY), "status": "running",
                                   "attempts": scarab_build.load_state(root, KEY)["attempts"] + 1})
    decision, after = plan(scarab_build.load_state(root, KEY), compiled=False)
    assert after["status"] == "interrupted"
    scarab_build.save_state(root, after)
  result, root, launched = start(tmp_path)
  assert result == "give_up" and launched == []
  assert state(root)["status"] == "interrupted"


def test_a_new_software_version_gets_fresh_attempts(tmp_path):
  for _ in range(MAX_ATTEMPTS):
    start(tmp_path, compiled_after=False, child=FakeChild(returncode=1))
  assert start(tmp_path, compiled_after=False, child=FakeChild(returncode=1))[0] == "give_up"
  result, root, launched = start(tmp_path, key="new-commit:onnx:compiler:v16")
  assert result == "done" and len(launched) == 1


def test_a_compiler_success_without_a_verified_artifact_is_a_failure(tmp_path):
  result, root, _ = start(tmp_path, compiled_after=False, child=FakeChild(returncode=0))
  assert result == "failed" and state(root)["status"] == "failed"


def test_car_start_kills_the_compile_group_without_counting_an_attempt(tmp_path, monkeypatch):
  killed = []
  monkeypatch.setattr(scarab_build.os, "killpg", lambda pid, sig: killed.append((pid, sig)))
  monkeypatch.setattr(scarab_build.signal, "signal", lambda *a: None)

  def car_started():
    raise Stopped

  models = tmp_path / "models"
  models.mkdir()
  (models / ".scarab-compile-abc").mkdir()  # the half-written staging directory the compiler leaves behind
  result, root, _ = start(tmp_path, compiled_after=False, child=FakeChild(on_wait=car_started))
  assert result == "stopped"
  assert killed == [(4242, signal.SIGKILL)]
  assert state(root)["attempts"] == 0 and state(root)["status"] == "pending"
  assert not (models / ".scarab-compile-abc").exists()


def test_low_disk_waits_without_counting(tmp_path, monkeypatch):
  monkeypatch.setattr(scarab_build.shutil, "disk_usage", lambda path: SimpleNamespace(free=0))
  result, root, launched = start(tmp_path)
  assert result == "no_space" and launched == []
  assert state(root)["attempts"] == 0 and state(root)["status"] == "no_space"


@pytest.mark.parametrize("raw", ["", "{", "[]", '{"key": "commit:onnx:compiler:v16", "attempts": -1}'])
def test_unreadable_state_starts_fresh(tmp_path, raw):
  root = tmp_path / "store"
  root.mkdir()
  state_path(root).write_text(raw)
  assert scarab_build.load_state(root, KEY)["attempts"] == 0


def test_the_boot_build_no_longer_compiles_scarab():
  sconscript = (scarab_build.REPO / "openpilot/selfdrive/modeld/SConscript").read_text()
  assert "model_compiler" not in sconscript and "scarab" not in sconscript.lower()


def test_scarab_buildd_runs_only_with_the_car_off_on_the_device():
  from openpilot.system.manager import process_config
  proc = process_config.managed_processes["scarab_buildd"]
  assert proc.module == "openpilot.starpilot.models.scarab_build"
  assert proc.should_run is process_config.only_offroad
  assert not proc.restart_on_exit


def test_start_now_after_the_limit_allows_exactly_one_more_try(tmp_path):
  for _ in range(MAX_ATTEMPTS):
    start(tmp_path, compiled_after=False, child=FakeChild(returncode=1))
  assert start(tmp_path, compiled_after=False, child=FakeChild(returncode=1))[0] == "give_up"
  root = tmp_path / "store"
  assert scarab_build.ui_status(root, onroad=False, compiled=False).button == "RETRY"

  scarab_build.request_start(root)
  result, root, launched = start(tmp_path, compiled_after=False, child=FakeChild(returncode=1))
  assert result == "failed" and len(launched) == 1 and state(root)["attempts"] == MAX_ATTEMPTS
  assert start(tmp_path, compiled_after=False, child=FakeChild(returncode=1))[0] == "give_up"


def test_start_now_skips_the_boot_wait(tmp_path):
  root, models = tmp_path / "store", tmp_path / "models"
  models.mkdir()
  scarab_build.request_start(root)
  slept = []
  run(root, models, settle_s=180., compiled=lambda: None, uptime=lambda: 1., sleep=slept.append,
      popen=lambda *a, **k: FakeChild(returncode=1), key=KEY)
  assert slept == []


def test_serve_waits_for_start_now_after_a_pass_and_clears_it_once_done(tmp_path):
  root = tmp_path / "store"
  root.mkdir()
  results = iter(["give_up", "done"])
  passes = []

  def run_once(r):
    passes.append(r)
    return next(results)

  sleeps = []
  def sleep(seconds):
    sleeps.append(seconds)
    if len(sleeps) == 2:
      scarab_build.request_start(root)
  scarab_build.serve(root, sleep=sleep, run_once=run_once, passes=6)
  assert len(passes) == 2  # the first pass, then the one START NOW asked for

  scarab_build.request_start(root)
  scarab_build.serve(root, sleep=lambda s: None, run_once=lambda r: "done", passes=1)
  assert not scarab_build.start_requested(root)


# The compiler's real output (Mac CPU run of driving_supercombo.onnx, timings trimmed)
LOG = """capture + replay
  [1/5] enqueue 349.78 ms -- total 350.04 ms
  [2/5] enqueue 324.08 ms -- total 324.09 ms
  [3/5] enqueue 325.49 ms -- total 325.50 ms
  [4/5] enqueue 322.47 ms -- total 322.48 ms
  [5/5] enqueue 321.47 ms -- total 321.48 ms
pickle round trip
  [1/5] enqueue 326.30 ms -- total 326.31 ms
  [2/5] enqueue 320.75 ms -- total 320.76 ms
  [3/5] enqueue 321.01 ms -- total 321.02 ms
  [4/5] enqueue 322.96 ms -- total 322.98 ms
  [5/5] enqueue 324.35 ms -- total 324.36 ms
  [1/5] enqueue 326.30 ms -- total 326.31 ms
  [2/5] enqueue 320.75 ms -- total 320.76 ms
  [3/5] enqueue 321.01 ms -- total 321.02 ms
  [4/5] enqueue 322.96 ms -- total 322.98 ms
  [5/5] enqueue 324.35 ms -- total 324.36 ms
capture + replay
  [1/3] enqueue 647.39 ms -- total 649.63 ms
  [2/3] enqueue 377.99 ms -- total 378.07 ms
  [3/3] enqueue   4.09 ms -- total   4.10 ms
pickle round trip
  [1/1] enqueue   4.60 ms -- total   4.61 ms
  [1/1] enqueue   4.05 ms -- total   4.05 ms
capture + replay
  [1/3] enqueue 501.87 ms -- total 502.44 ms
  [2/3] enqueue 356.43 ms -- total 356.44 ms
  [3/3] enqueue   4.03 ms -- total   4.04 ms
pickle round trip
  [1/1] enqueue   4.68 ms -- total   4.68 ms
  [1/1] enqueue   3.96 ms -- total   3.96 ms
Saved JITs to /data/openpilot/openpilot/selfdrive/modeld/models/.scarab-compile-x/scarab_driving_tinygrad.pkl (76.91 MB)
Compiled /data/openpilot/openpilot/selfdrive/modeld/models/scarab_driving_tinygrad.pkl; build receipt x.build.json
"""


def test_progress_only_moves_forward_through_the_real_compiler_output():
  lines = LOG.splitlines()
  seen = [scarab_build.parse_progress("\n".join(lines[:n])) for n in range(len(lines) + 1)]
  percents = [percent for percent, _ in seen]
  assert percents == sorted(percents)
  assert seen[0] == (1, "Loading Scarab")
  assert seen[1][1] == "Building GPU kernels" and seen[1][0] < 10
  assert seen[2][1] == "Testing the compiled model"
  assert seen[7][1] == "Checking the compiled model"
  assert seen[18][1] == "Building camera warps" and 75 <= seen[18][0] <= 85
  assert seen[-2] == (99, "Saving") and seen[-1] == (100, "Done")


def test_menu_status_for_each_state(tmp_path):
  root = tmp_path / "store"

  def ui(**kw):
    return scarab_build.ui_status(root, now=1000., **{"onroad": False, "compiled": False, **kw})
  assert ui().title == "Pending" and ui().can_start
  assert not ui(onroad=True).can_start and ui(onroad=True).title == "Waiting for the car to be off"

  scarab_build.save_state(root, {"key": KEY, "attempts": 1, "status": "running", "started": 1000 - 125})
  scarab_build.log_path(root).write_text(LOG.split("pickle round trip", 1)[0])
  running = ui()
  assert running.title.startswith("Compiling ") and running.title.endswith("%") and not running.can_start
  assert "2:05 elapsed" in running.detail and running.level == "yellow"
  scarab_build.request_start(root)
  assert ui().title.startswith("Compiling ")  # a press while compiling does not hide the progress
  scarab_build.take_request(root)

  scarab_build.save_state(root, {"key": KEY, "attempts": 1, "status": "failed",
                                 "message": "Compiler exited 1: Traceback\n  File x\nMemoryError: out of memory"})
  failed = ui()
  assert failed.level == "red" and failed.button == "RETRY" and failed.can_start
  assert failed.detail.startswith("MemoryError: out of memory")
  assert not ui(onroad=True).can_start

  scarab_build.request_start(root)
  assert ui().title == "Starting" and not ui().can_start
  assert ui(compiled=True).title == "Ready" and ui(compiled=True).level == "green" and not ui(compiled=True).can_start
