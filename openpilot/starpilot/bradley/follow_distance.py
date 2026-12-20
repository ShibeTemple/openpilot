"""Bradley's menu: openpilot's driving personality follows the CX-30's distance bars (FOLLOW_FROM_CAR).

The stalk's distance button cycles MRCC's setting (CRUZE_STATE DISTANCE_SETTING); GEN2 puts no button press on the bus,
only the setting. card calls sync() every frame; whenever the car's setting changes (and on the first reading of a
drive), LongitudinalPersonality is set to match, which selfdrived picks up within ~0.1 s like a change in Settings:
  1 bar  -> aggressive
  2 bars -> standard
  3 bars -> relaxed
  4 bars -> relaxed (and experimental mode with 4 Bars = Experimental on, starpilot/car/mazda/dashboard.py)
A personality picked in Settings holds until the bars next change. MRCC off (setting 0) changes nothing.

Also publishes the car's bars for the onroad widget beside openpilot's following-distance bars (BARS_PATH).

Hook: selfdrive/car/card.py, after the Mazda companion is composed.
"""
import os
import tempfile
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
    if not self._enabled():
      self.last_setting = None  # turning the toggle on syncs to the bars as they are, not at their next change
      return None
    if personality is None or setting == self.last_setting:
      return None
    self.last_setting = setting
    if self.params.get("LongitudinalPersonality", return_default=True) != personality:
      self.params.put("LongitudinalPersonality", personality)
    return personality


# ---- the car's bars, for the onroad widget beside openpilot's following-distance bars ---------------------------------
BARS_PATH = os.path.join("/dev/shm" if os.path.isdir("/dev/shm") else tempfile.gettempdir(), "bradley_car_bars")
BARS_HEARTBEAT_S = 1.0
BARS_STALE_S = 2.5
_bars_last = {"value": None, "t": -10.0}


def publish_bars(setting) -> None:
  """card: the car's distance bars (1-4), or 0 with MRCC off, to a RAM file the UI reads. Display only."""
  try:
    bars = bradley.DISTANCE_BARS.get(int(setting), 0)
    now = time.monotonic()
    if bars == _bars_last["value"] and now - _bars_last["t"] < BARS_HEARTBEAT_S:
      return
    tmp = BARS_PATH + ".tmp"
    with open(tmp, "w") as f:
      f.write(f"{now:.3f} {bars}")
    os.replace(tmp, BARS_PATH)
    _bars_last["value"], _bars_last["t"] = bars, now
  except Exception:
    pass


def read_bars() -> int | None:
  """The car's distance bars (1-4), 0 with MRCC off, or None when card isn't reporting."""
  try:
    with open(BARS_PATH) as f:
      stamp, bars = f.read().split()
    if time.monotonic() - float(stamp) > BARS_STALE_S:
      return None
    return int(bars)
  except (OSError, ValueError):
    return None


def sync(owner, CP, car_state) -> None:
  """card: never raises into the control loop."""
  try:
    if CP.carFingerprint != CAR.MAZDA_CX_30:
      return
    publish_bars(getattr(car_state, "distance_setting", 0))
    if not CP.openpilotLongitudinalControl:
      return
    syncer = getattr(owner, "bradley_follow_sync", None)
    if syncer is None:
      syncer = owner.bradley_follow_sync = FollowDistanceSync(owner.params)
    syncer.update(getattr(car_state, "distance_setting", 0))
  except Exception:
    pass
