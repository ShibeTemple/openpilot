import unittest
import math
from types import SimpleNamespace

from opendbc.car.lateral import FRICTION_THRESHOLD
from opendbc.car.mazda import bradley
from openpilot.starpilot.bradley import applied
from openpilot.starpilot.bradley.openpilot10.latcontrol_torque import (
  CALM_FRICTION_THRESHOLD,
  CALM_JERK_GAIN,
  CALM_LP_FILTER_CUTOFF_HZ,
  JERK_GAIN,
  LP_FILTER_CUTOFF_HZ,
  LatControlTorque,
)


def _make_cp_and_ci():
  class _Torque:
    def __init__(self):
      self.latAccelFactor = 1.45
      self.latAccelOffset = 0.0
      self.friction = 0.33
      self.steeringAngleDeadzoneDeg = 0.0

    def as_builder(self):
      t = _Torque()
      t.latAccelFactor = self.latAccelFactor
      t.latAccelOffset = self.latAccelOffset
      t.friction = self.friction
      t.steeringAngleDeadzoneDeg = self.steeringAngleDeadzoneDeg
      return t

  cp = SimpleNamespace(
    carFingerprint=bradley.CAR.MAZDA_CX_30,
    steerLimitTimer=0.8,
    lateralTuning=SimpleNamespace(torque=_Torque()),
    minSteerSpeed=0.0,
    steerControlType='torque',
  )
  ci = SimpleNamespace(
    torque_from_lateral_accel=lambda: (lambda lat_accel, tp: float(lat_accel / tp.latAccelFactor)),
    lateral_accel_from_torque=lambda: (lambda torque, tp: float(torque * tp.latAccelFactor)),
  )
  return cp, ci


class TestOpenpilot10CalmTune(unittest.TestCase):
  def test_defaults_and_shared_constant_unchanged(self):
    self.assertFalse(bradley.DEFAULTS[bradley.OP10_CALM_TUNE])
    self.assertIn(bradley.OP10_CALM_TUNE, applied.DRIVE_KEYS)
    self.assertEqual(FRICTION_THRESHOLD, 0.2)
    self.assertEqual(JERK_GAIN, 0.3)
    self.assertEqual(LP_FILTER_CUTOFF_HZ, 1.2)
    self.assertEqual(CALM_FRICTION_THRESHOLD, 0.25)
    self.assertEqual(CALM_JERK_GAIN, 0.2)
    self.assertEqual(CALM_LP_FILTER_CUTOFF_HZ, 0.6)

  def test_switch_off_and_on_constants(self):
    cp, ci = _make_cp_and_ci()
    off = LatControlTorque(cp, ci, 0.01, calm_tune=False)
    on = LatControlTorque(cp, ci, 0.01, calm_tune=True)

    self.assertFalse(off.calm_tune)
    self.assertEqual(off.friction_threshold, 0.2)
    self.assertEqual(off.jerk_gain, 0.3)
    rc_off = 1 / (2 * math.pi * 1.2)
    self.assertAlmostEqual(off.jerk_filter.alpha, 0.01 / (rc_off + 0.01))

    self.assertTrue(on.calm_tune)
    self.assertEqual(on.friction_threshold, 0.25)
    self.assertEqual(on.jerk_gain, 0.2)
    rc_on = 1 / (2 * math.pi * 0.6)
    self.assertAlmostEqual(on.jerk_filter.alpha, 0.01 / (rc_on + 0.01))

  def test_openpilot10_notes_and_drive_changes(self):
    s_off = dict(bradley.DEFAULTS, **{bradley.OPENPILOT_10: True, bradley.OP10_CALM_TUNE: False})
    s_on = dict(s_off, **{bradley.OP10_CALM_TUNE: True})
    self.assertFalse(bradley.openpilot10_notes(s_off)[bradley.OP10_CALM_TUNE][0])
    self.assertTrue(bradley.openpilot10_notes(s_on)[bradley.OP10_CALM_TUNE][0])
    changes = applied.drive_changes(s_on, s_off)
    self.assertEqual(len(changes), 1)
    self.assertIn("OP 1.0 Calm Steering Tune on", changes[0])


if __name__ == "__main__":
  unittest.main()
