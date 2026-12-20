import unittest
from types import SimpleNamespace

from opendbc.car.mazda import bradley
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, MAX_LAT_ACCEL
from openpilot.starpilot.bradley import applied


def _model(lat_accel: float):
  # v = 20 m/s, yaw_rate = lat_accel / 20 -> predicted lat_accel = lat_accel
  return SimpleNamespace(
    position=SimpleNamespace(t=[1.0]),
    velocity=SimpleNamespace(x=[20.0]),
    orientationRate=SimpleNamespace(z=[lat_accel / 20.0]),
  )


class TestOpenpilot10CurveSlowdown(unittest.TestCase):
  def test_defaults_and_shared_constant_unchanged(self):
    self.assertFalse(bradley.DEFAULTS[bradley.OP10_CURVE_SLOWDOWN])
    self.assertIn(bradley.OP10_CURVE_SLOWDOWN, applied.DRIVE_KEYS)
    self.assertEqual(MAX_LAT_ACCEL, 2.8)

  def test_curve_speed_threshold_override(self):
    default_cs = CurveSpeed(0.05)
    gentle_cs = CurveSpeed(0.05, max_lat_accel=1.6)
    self.assertEqual(default_cs.update(_model(2.0), 0.0), 0.0)
    self.assertLess(gentle_cs.update(_model(2.0), 0.0), 0.0)
    self.assertLess(default_cs.update(_model(2.9), 0.0), 0.0)


if __name__ == "__main__":
  unittest.main()
