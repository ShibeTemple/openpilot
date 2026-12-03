"""Bradley's menu: Ghost Mode keeps the device from contacting comma.ai."""
import os
import signal
import socket
import subprocess
import sys
import time

import pytest

from opendbc.car.mazda import bradley
from openpilot.starpilot.bradley import ghost


class FakeParams:
  def __init__(self, **values):
    self.values = values

  def get(self, key):
    return self.values.get(key)


@pytest.fixture
def menu(tmp_path, monkeypatch):
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path / "params"))
  # register the variables so that whatever apply_at_boot sets is undone after the test
  monkeypatch.setenv(ghost.ENV, "unset")
  monkeypatch.setenv(ghost.CLOUD_ENV, "unset")
  monkeypatch.delenv(ghost.ENV)
  monkeypatch.delenv(ghost.CLOUD_ENV)
  monkeypatch.setitem(ghost._fallback, "t", -1e9)
  return tmp_path


@pytest.fixture
def clean_socket(monkeypatch):
  """Lets a test install the resolver guard without leaving it on for the rest of the session."""
  for name in ("getaddrinfo", "gethostbyname", "gethostbyname_ex"):
    monkeypatch.setattr(socket, name, getattr(socket, name))
  monkeypatch.setattr(socket, "_bradley_ghost_guard", False, raising=False)


@pytest.mark.parametrize("host", ["comma.ai", "api.commadotai.com", "athena.comma.ai", "COMMA.AI.", b"api.comma.ai",
                                  "commadist.azureedge.net", "commadata2.blob.core.windows.net", "api.konik.ai",
                                  "stats.firestar.link", "bugsink.firestar.link"])
def test_comma_hosts_are_blocked(host):
  assert ghost.blocked(host)


@pytest.mark.parametrize("host", ["github.com", "notcomma.ai", "comma.ai.example.com", "huggingface.co", "localhost",
                                  "someone.blob.core.windows.net", "firestar.link", "100.64.0.7", "", None, 443])
def test_everything_else_resolves(host):
  assert not ghost.blocked(host)


def test_on_by_default(menu):
  assert bradley.load()[bradley.GHOST_MODE] is True
  assert ghost.active()


def test_boot_decision_is_inherited_by_every_process(menu, clean_socket):
  assert ghost.apply_at_boot(FakeParams())
  assert os.environ[ghost.ENV] == "1" and os.environ[ghost.CLOUD_ENV] == "1"
  assert set(ghost.blocked_processes()) == {"manage_athenad", "uploader", "usage_stats"}
  with pytest.raises(socket.gaierror):
    socket.getaddrinfo("api.commadotai.com", 443)
  with pytest.raises(socket.gaierror):
    socket.gethostbyname("athena.comma.ai")
  assert socket.getaddrinfo("localhost", 80)  # everything else still resolves

  # a process forked from here (as the manager forks its Python processes) is refused too
  read, write = os.pipe()
  pid = os.fork()
  if pid == 0:  # pragma: no cover - child
    try:
      socket.getaddrinfo("api.commadotai.com", 443)
      os.write(write, b"resolved")
    except socket.gaierror:
      os.write(write, b"blocked")
    finally:
      os._exit(0)
  os.close(write)
  os.waitpid(pid, 0)
  with os.fdopen(read, "rb") as f:
    assert f.read() == b"blocked"
  # and a program it starts sees the same decision
  code = "import os; print(os.environ.get('BRADLEY_GHOST'), os.environ.get('STARPILOT_CLOUD_DISABLED'))"
  out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True)
  assert out.stdout.split() == ["1", "1"]


def test_guard_is_installed_once(menu, clean_socket):
  assert ghost.install_guard(force=True)
  wrapped = socket.getaddrinfo
  assert not ghost.install_guard(force=True)
  assert socket.getaddrinfo is wrapped


def test_turned_off_reaches_comma_again_after_reboot(menu, clean_socket):
  bradley.save(bradley.GHOST_MODE, False)
  assert not ghost.apply_at_boot(FakeParams())
  assert os.environ[ghost.ENV] == "0" and ghost.CLOUD_ENV not in os.environ
  assert ghost.blocked_processes() == []
  assert not getattr(socket, "_bradley_ghost_guard", False)

  bradley.save(bradley.GHOST_MODE, True)  # the menu changes, but this boot keeps its decision until the reboot
  assert not ghost.active()


def test_unreadable_settings_stay_dark(menu, monkeypatch):
  monkeypatch.setattr(ghost, "setting", lambda: (_ for _ in ()).throw(OSError("unreadable")))
  assert ghost.active()


def test_lingering_athena_is_stopped(menu, clean_socket):
  """manage_athenad survives manager restarts; Ghost Mode ends it (and only it)."""
  athena = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)", ghost.ATHENA_MODULE],
                            start_new_session=True)
  other = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"], start_new_session=True)
  try:
    ghost.apply_at_boot(FakeParams(AthenadPid=str(other.pid)))
    time.sleep(0.2)
    assert other.poll() is None

    ghost.apply_at_boot(FakeParams(AthenadPid=str(athena.pid)))
    assert athena.wait(timeout=5) == -signal.SIGTERM
  finally:
    for p in (athena, other):
      if p.poll() is None:
        p.kill()
        p.wait()
