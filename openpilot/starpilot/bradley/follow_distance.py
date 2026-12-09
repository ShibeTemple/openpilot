"""Bradley's menu: openpilot's driving personality follows the CX-30's distance bars (FOLLOW_FROM_CAR).

The stalk's distance button cycles MRCC's setting (CRUZE_STATE DISTANCE_SETTING); GEN2 puts no button press on the bus,
only the setting. card calls sync() every frame; whenever the car's setting changes (and on the first reading of a
drive), LongitudinalPersonality is set to match, which selfdrived picks up within ~0.1 s like a change in Settings:
  1 bar  -> aggressive
  2 bars -> standard
  3 bars -> relaxed
  4 bars -> relaxed, and experimental mode (the existing stalk demand, starpilot/car/mazda/dashboard.py)
A personality picked in Settings holds until the bars next change. MRCC off (setting 0) changes nothing.

Hook: selfdrive/car/card.py, after the Mazda companion is composed.
"""
import time

from opendbc.car.mazda import bradley
from opendbc.car.mazda.values import CAR

SETTINGS_REFRESH_S = 1.0


class FollowDistanceSync:
  def __init__(self, params):
    self.params = params
    self.last_setting = None
    self.enabled = False
    self.settings_t = -SETTINGS_REFRESH_S

  def _enabled(self) -> bool:
    now = time.monotonic()
    if now - self.settings_t >= SETTINGS_REFRESH_S:  # read live: the toggle needs no restart
      self.settings_t = now
      try:
        self.enabled = bool(bradley.load()[bradley.FOLLOW_FROM_CAR])
      except Exception:
        self.enabled = False
    return self.enabled

  def update(self, setting) -> int | None:
    """The personality written this frame, or None."""
    personality = bradley.personality_for_distance(setting)
    if personality is None or setting == self.last_setting:
      return None
    self.last_setting = setting
    if not self._enabled():
      return None
    if self.params.get("LongitudinalPersonality", return_default=True) != personality:
      self.params.put("LongitudinalPersonality", personality)
    return personality


def sync(owner, CP, car_state) -> None:
  """card: never raises into the control loop."""
  try:
    if CP.carFingerprint != CAR.MAZDA_CX_30 or not CP.openpilotLongitudinalControl:
      return
    syncer = getattr(owner, "bradley_follow_sync", None)
    if syncer is None:
      syncer = owner.bradley_follow_sync = FollowDistanceSync(owner.params)
    syncer.update(getattr(car_state, "distance_setting", 0))
  except Exception:
    pass
