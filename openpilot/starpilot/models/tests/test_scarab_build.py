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


def test_waits_for_the_boot_to_settle_before_compiling(tmp_path):
  slept = []
  root, models = tmp_path / "store", tmp_path / "models"
  models.mkdir()
  run(root, models, settle_s=180., compiled=lambda: None, uptime=lambda: 30., sleep=slept.append,
      popen=lambda *a, **k: FakeChild(returncode=1), key=KEY)
  assert slept == [150.]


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
  assert state(root)["attempts"] == 0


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
