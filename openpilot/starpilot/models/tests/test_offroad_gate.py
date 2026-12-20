from openpilot.starpilot.models.offroad_gate import ModelOffroadGate
from openpilot.starpilot.parked_evidence import ParkedEvidence, fresh_offroad, offroad_failure


class FakeParams:
  def __init__(self, offroad):
    self.offroad = offroad

  def get_bool(self, key):
    assert key == "IsOffroad"
    return self.offroad


def gate(strict, offroad=True, not_started=True, bypass=False):
  return ModelOffroadGate(lambda: strict, not_started=lambda: not_started, params=FakeParams(offroad), bypass=lambda: bypass)


def test_strict_check_failing_while_parked_still_allows_models():
  # Force Offroad / car off: the manager says offroad and nothing is started, but one message was late
  g = gate(strict=False)
  assert g() and g.reason() == ""


def test_onroad_is_refused_with_a_reason():
  g = gate(strict=False, offroad=False)
  assert not g() and "IsOffroad" in g.reason()
  g = gate(strict=False, not_started=False)
  assert not g() and "started" in g.reason()


def test_bypass_and_strict_each_allow():
  assert gate(strict=False, offroad=False, not_started=False, bypass=True)()
  assert gate(strict=True, offroad=False, not_started=False)()


def test_strict_check_exception_falls_back():
  def boom():
    raise RuntimeError("no messages")
  assert ModelOffroadGate(boom, params=FakeParams(True), bypass=lambda: False)()


def evidence(**kw):
  base = dict(manager_offroad=True, device_seen=True, device_alive=True, device_valid=True, device_started=False,
              device_stamp_mono_ns=10_000_000_000, device_recv_mono_ns=10_001_000_000,
              device_boot_minus_mono_at_recv_ns=0, device_after_mono_ns=1,
              panda_seen=True, panda_alive=True, panda_valid=True, panda_stamp_boot_ns=10_000_000_000,
              panda_recv_mono_ns=10_001_000_000, panda_ignition=(False,))
  base.update(kw)
  return ParkedEvidence(**base)


def test_offroad_failure_names_the_check_and_matches_fresh_offroad():
  now = dict(now_mono_ns=10_050_000_000, now_boot_ns=10_050_000_000)
  assert offroad_failure(evidence(), **now) == "" and fresh_offroad(evidence(), **now)
  for kw, text in ((dict(device_started=True), "started"), (dict(device_boot_minus_mono_at_recv_ns=None), "offset"),
                   (dict(panda_stamp_boot_ns=9_000_000_000), "pandaStates not fresh"),
                   (dict(device_stamp_mono_ns=5_000_000_000), "deviceState stale"),
                   (dict(panda_ignition=()), "no panda")):
    reason = offroad_failure(evidence(**kw), **now)
    assert text in reason and not fresh_offroad(evidence(**kw), **now), (kw, reason)


def test_bypass_reads_bradleys_setting(monkeypatch):
  from opendbc.car.mazda import bradley
  from openpilot.starpilot.models import offroad_gate
  monkeypatch.setattr(bradley, "load", lambda: dict(bradley.DEFAULTS, **{bradley.MODEL_OFFROAD_BYPASS: True}))
  assert offroad_gate.bypass_enabled()
  monkeypatch.setattr(bradley, "load", lambda: dict(bradley.DEFAULTS))
  assert not offroad_gate.bypass_enabled()
