from types import SimpleNamespace
import json
import os
import tempfile
import unittest
from unittest import mock

from opendbc.car.mazda import bradley
from openpilot.starpilot.bradley import applied
from openpilot.starpilot.bradley.sinker import Bradleysinkd, SAFE_MAX_SPEED_MPS


class _FakeSM:
  def __init__(self, enabled=False, steering_pressed=False, brake_pressed=False, v_ego=0.0,
               seen=True, valid=True, alive=True):
    self.seen = {'selfdriveState': seen, 'carState': seen}
    self.valid = {'selfdriveState': valid, 'carState': valid}
    self.alive = {'selfdriveState': alive, 'carState': alive}
    self.data = {
      'selfdriveState': SimpleNamespace(enabled=enabled),
      'carState': SimpleNamespace(steeringPressed=steering_pressed, brakePressed=brake_pressed, vEgo=v_ego),
    }

  def update(self, _timeout):
    pass

  def __getitem__(self, key):
    return self.data[key]


class TestBradleysinkd(unittest.TestCase):
  def setUp(self):
    self.td = tempfile.TemporaryDirectory()
    self.menu_path = os.path.join(self.td.name, "bradley_menu.json")
    self.live_path = os.path.join(self.td.name, "bradley_live.json")
    self.drive_path = os.path.join(self.td.name, "bradley_applied_drive.json")
    self.sink_path = os.path.join(self.td.name, "bradley_sink_status.json")
    self.boot_path = os.path.join(self.td.name, "bradley_applied_boot.json")

    self.patches = [
      mock.patch.object(bradley, "settings_path", return_value=self.menu_path),
      mock.patch.object(bradley, "LIVE_PATH", self.live_path),
      mock.patch.object(applied, "DRIVE_PATH", self.drive_path),
      mock.patch.object(applied, "SINK_PATH", self.sink_path),
      mock.patch.object(applied, "BOOT_PATH", self.boot_path),
      mock.patch.object(applied, "_alive", return_value=True),
    ]
    for p in self.patches:
      p.start()
    bradley.clear_live()

  def tearDown(self):
    bradley.clear_live()
    for p in reversed(self.patches):
      p.stop()
    self.td.cleanup()

  def _seed_drive(self, overrides=None):
    base = dict(bradley.DEFAULTS)
    base[bradley.LATERAL_PROFILE] = bradley.MORETORE
    if overrides:
      base.update(overrides)
    with open(self.menu_path, "w") as f:
      json.dump(base, f)
    applied.record_drive("MAZDA_CX_30")
    return base

  def test_safety_gates(self):
    for kwargs, expected_reason in [
      (dict(seen=False), "no state"),
      (dict(valid=False), "invalid state"),
      (dict(alive=False), "stale state"),
      (dict(enabled=True), "engaged"),
      (dict(steering_pressed=True), "steering pressed"),
      (dict(brake_pressed=True), "braking"),
      (dict(v_ego=SAFE_MAX_SPEED_MPS + 0.5), "over speed"),
    ]:
      sinker = Bradleysinkd(sm=_FakeSM(**kwargs))
      ok, why = sinker.safe_to_apply()
      self.assertFalse(ok)
      self.assertEqual(why, expected_reason)

    sinker = Bradleysinkd(sm=_FakeSM(v_ego=SAFE_MAX_SPEED_MPS - 0.1))
    self.assertEqual(sinker.safe_to_apply(), (True, "ok"))

  def test_defers_while_engaged_then_applies_when_safe(self):
    base = self._seed_drive()
    sm = _FakeSM(enabled=True, v_ego=10.0)
    sinker = Bradleysinkd(sm=sm)

    updated = dict(base)
    updated[bradley.CLOSE_FOLLOW] = True
    updated[bradley.STALK_EXPERIMENTAL] = True
    with open(self.menu_path, "w") as f:
      json.dump(updated, f)

    self.assertEqual(sinker.step(), {})
    self.assertTrue(sinker.pending)
    self.assertEqual(applied.read_sink_skip()["reason"], "engaged")
    st = applied.status(onroad=True)
    self.assertEqual(st.level, applied.PENDING)
    self.assertIn("pending: engaged", st.detail)

    # Disengage below max speed -> auto-applies pending live-safe changes
    sm.data['selfdriveState'].enabled = False
    hot = sinker.step()
    self.assertEqual(hot, {bradley.CLOSE_FOLLOW: True, bradley.STALK_EXPERIMENTAL: True})
    self.assertFalse(sinker.pending)
    self.assertIsNone(applied.read_sink_skip())
    self.assertEqual(bradley.live_value(bradley.CLOSE_FOLLOW, False), True)
    self.assertEqual(bradley.live_value(bradley.STALK_EXPERIMENTAL, False), True)
    self.assertEqual(applied.status(onroad=True).level, applied.CURRENT)

  def test_pipeline_swap_and_safety_config_require_restart(self):
    self.assertFalse(bradley.can_hot_apply(bradley.MRCC_ONLY, False, True))
    self.assertFalse(bradley.can_hot_apply(bradley.MRCC_SNG, False, True))
    self.assertFalse(bradley.can_hot_apply(bradley.TIRE_CORRECTION, False, True))
    self.assertFalse(bradley.can_hot_apply(bradley.DRIVER_MONITORING, bradley.DM_FROGPILOT, bradley.DM_RELAXED))
    self.assertFalse(bradley.can_hot_apply(bradley.OPENPILOT_10, False, True))
    self.assertFalse(bradley.can_hot_apply(bradley.LATERAL_PROFILE, bradley.MORETORE, bradley.ADVANCED_FROGPILOT))
    self.assertFalse(bradley.can_hot_apply(bradley.LATERAL_PROFILE, bradley.ADVANCED_FROGPILOT, bradley.CLAUDE))
    # part of every tune is fixed at start (CarParams, torque curve, the controller chosen): never half-applied live
    self.assertFalse(bradley.can_hot_apply(bradley.LATERAL_PROFILE, bradley.MORETORE, bradley.FROGPILOT))
    self.assertFalse(bradley.can_hot_apply(bradley.GEN2_LONG_TUNE, True, False))

    base = self._seed_drive()
    updated = dict(base)
    updated[bradley.LATERAL_PROFILE] = bradley.ADVANCED_FROGPILOT
    with open(self.menu_path, "w") as f:
      json.dump(updated, f)
    sinker = Bradleysinkd(sm=_FakeSM(enabled=False, v_ego=0.0))
    self.assertEqual(sinker.step(), {})
    self.assertEqual(applied.status(onroad=True).level, applied.RESTART)

    with self.assertRaises(ValueError):
      bradley.apply_live(bradley.MRCC_ONLY, True)


if __name__ == "__main__":
  unittest.main()
