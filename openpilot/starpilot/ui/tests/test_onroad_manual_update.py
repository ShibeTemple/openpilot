from openpilot.starpilot.ui import onroad_manual_update as m


class Clock:
  def __init__(self):
    self.t = 100.0

  def __call__(self):
    return self.t


def make(offroad_state, *, fail=None):
  calls = []
  def offroad(params):
    calls.append(params)
    if fail:
      raise fail
  clock = Clock()
  return m.OnroadManualUpdate("params", lambda: offroad_state[0], clock=clock, offroad=offroad), calls, clock


def test_nothing_happens_without_a_confirmed_tap():
  manual, calls, clock = make([False])
  for _ in range(5):
    clock.t += 10
    manual.tick()
  assert calls == [] and manual.pending is None


def test_confirm_goes_offroad_then_runs_once_settled():
  state = [False]
  manual, calls, clock = make(state)
  ran = []
  manual.confirmed("fast", lambda: ran.append("fast"))
  assert calls == ["params"] and manual.pending is not None
  manual.tick()
  assert ran == []
  state[0] = True
  manual.tick()
  clock.t += m.SETTLE_S - 0.1
  manual.tick()
  assert ran == []
  clock.t += 0.2
  manual.tick()
  assert ran == ["fast"] and manual.pending is None
  clock.t += 10
  manual.tick()
  assert ran == ["fast"]


def test_gives_up_if_offroad_never_happens():
  manual, _, clock = make([False])
  ran = []
  manual.confirmed("download", lambda: ran.append(1))
  clock.t += m.OFFROAD_TIMEOUT_S + 1
  manual.tick()
  state_after = manual.pending
  clock.t += 100
  manual.tick()
  assert ran == [] and state_after is None and "nothing was updated" in manual.message


def test_offroad_request_failure_is_reported_and_nothing_runs():
  manual, _, _ = make([False], fail=RuntimeError("Drive state changes are unavailable"))
  manual.confirmed("install", lambda: None)
  assert manual.pending is None and "unavailable" in manual.message


def test_already_offroad_does_not_request_again():
  manual, calls, _ = make([True])
  manual.confirmed("rollback", lambda: None)
  assert calls == [] and manual.pending is not None


def test_warning_names_the_action():
  manual, _, _ = make([False])
  assert "restore the previous version" in manual.warning("rollback")
