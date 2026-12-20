"""When the model page may select, download or delete driving models.

The model files only matter when modeld starts, and modeld runs only while onroad: changing them while parked can
never change the model that is driving. So model actions need "not driving", not the millisecond-fresh deviceState and
pandaStates proof (starpilot/parked_evidence.py) that settings which act on the car right away use. That proof
fails parked whenever one message is late or a clock pair resets, which showed up as "Model downloads require
confirmed offroad status" with the car off.

Allowed when any of these holds:
  * the bypass in Bradley's menu (bradley.MODEL_OFFROAD_BYPASS) is on;
  * the strict check passes;
  * the manager says offroad (IsOffroad, written by manager.py when the drive state changes) and the caller's own view
    agrees that nothing is started.
"""
from collections.abc import Callable

from openpilot.common.swaglog import cloudlog


def bypass_enabled() -> bool:
  try:
    from opendbc.car.mazda import bradley
    return bool(bradley.load().get(bradley.MODEL_OFFROAD_BYPASS, False))
  except Exception:
    cloudlog.exception("model offroad bypass unreadable; treating it as off")
    return False


def manager_offroad(params=None) -> bool:
  try:
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    return params.get_bool("IsOffroad") is True
  except Exception:
    return False


class ModelOffroadGate:
  """Callable gate. reason() says why the last check refused, for the model page's error message."""

  def __init__(self, strict: Callable[[], bool], *, not_started: Callable[[], bool] = lambda: True,
               params=None, bypass: Callable[[], bool] = bypass_enabled):
    self.strict, self.not_started, self.params, self.bypass = strict, not_started, params, bypass
    self.last_reason = ""

  def __call__(self) -> bool:
    if self.bypass():
      self.last_reason = ""
      return True
    try:
      if self.strict():
        self.last_reason = ""
        return True
    except Exception:
      cloudlog.exception("strict offroad check failed")
    if not self.not_started():
      self.last_reason = "the car is started (onroad)"
      return False
    if not manager_offroad(self.params):
      self.last_reason = "openpilot's manager reports onroad (IsOffroad is not set)"
      return False
    self.last_reason = ""
    return True

  def reason(self) -> str:
    return self.last_reason
