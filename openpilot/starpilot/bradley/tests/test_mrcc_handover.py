"""CX-30, BlendedACC on and not in experimental mode: the long tune alone decides when MRCC has the pedals, by what the car
was sent. MoreTore's stock_acc_active, which assumes it, stays off: openpilot can be driving too."""
import pytest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.mazda import bradley
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.controlsd import Controls


def drive(monkeypatch, *, tune, op10, mrcc_accel, frames=200):
  """openpilot asks for 0.5 and gets 0. mrcc_accel: what MRCC sends instead, or None while openpilot has the pedals."""
  settings = {**bradley.DEFAULTS, bradley.GEN2_LONG_TUNE: tune, bradley.OPENPILOT_10: op10}
  monkeypatch.setenv("SIMULATION", "1")
  monkeypatch.setattr(bradley, "load", lambda: dict(settings))
  monkeypatch.setattr(bradley, "at_start", lambda: dict(settings))
  with OpenpilotPrefix():
    params = Params()
    params.put_bool("BlendedACC", True, block=True)
    cp = CarInterface.get_params(CAR.MAZDA_CX_30, gen_empty_fingerprint(), [], False, False, False)
    params.put("CarParams", cp.to_bytes(), block=True)
    controls = Controls()
    assert (controls.LoC.extension is not None and controls.LoC.extension.vehicle_policy is not None) is tune
    now, accel, outputs = 1_000_000_000, 0.0, []
    for _ in range(frames):
      now += 10_000_000
      state = messaging.new_message("selfdriveState", valid=True, logMonoTime=now)
      state.selfdriveState.enabled = True
      car_state = messaging.new_message("carState", valid=True, logMonoTime=now)
      car_state.carState = structs.CarState(canValid=True, vEgo=19.5, vCruise=72.)
      plan = messaging.new_message("longitudinalPlan", valid=True, logMonoTime=now)
      plan.longitudinalPlan.aTarget = .5
      output = messaging.new_message("carOutput", valid=True, logMonoTime=now)
      output.carOutput.actuatorsOutput.accel = accel if mrcc_accel is None else mrcc_accel
      controls.sm.update_msgs(now / 1e9, [msg.as_reader() for msg in (state, car_state, plan, output)])
      cc, _ = controls.state_control()
      assert cc.longActive
      accel = cc.actuators.accel
      outputs.append(accel)
    return controls.LoC.pid.i, outputs


@pytest.mark.parametrize("tune", [True, False])
@pytest.mark.parametrize("op10", [True, False])
def test_openpilot_keeps_correcting_while_it_has_the_pedals(monkeypatch, tune, op10):
  integrator, outputs = drive(monkeypatch, tune=tune, op10=op10, mrcc_accel=None)
  assert integrator > 0.05 and outputs[-1] > outputs[20]  # e.g. a climb: the car isn't reaching what was asked


def test_nothing_winds_up_while_mrcc_has_the_pedals(monkeypatch):
  integrator, _ = drive(monkeypatch, tune=True, op10=False, mrcc_accel=-1.0)
  assert abs(integrator) < 0.02
