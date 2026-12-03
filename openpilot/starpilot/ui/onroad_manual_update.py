"""Manual software updates while the car is on (the comma is onroad because the car powers it).

The updater only runs Offroad: driving services stopped and the panda in noOutput. So a manual update asked for while
onroad first shows a warning; on confirm it switches the comma to Offroad (the same local request as Force Offroad) and
runs the chosen action once the device has gone Offroad. Nothing here starts on its own: every path begins with a tap
and a confirmation. Automatic downloads and scheduled installs keep their own offroad and parked checks.
"""
import time
from collections.abc import Callable

from openpilot.common.swaglog import cloudlog

OFFROAD_TIMEOUT_S = 30.0  # driving services normally stop within a few seconds
SETTLE_S = 3.0  # let the software status refresh as Offroad before acting on it
ACTION_NAMES = {"download": "check for and download updates", "fast": "install the selected update",
                "rollback": "restore the previous version", "install": "install the downloaded update and reboot"}
WARNING = ("The car is on. To {action}, the comma will switch to Offroad first: openpilot steering and cruise control " +
           "stop right away and stay off until the update finishes (it reboots) or you set Drive back to Auto.\n\n" +
           "Only do this while stopped or when you are ready to drive without openpilot.")


def force_offroad(params) -> None:
  """The device's own Force Offroad request (a deliberate local tap may stop driving services)."""
  from openpilot.starpilot.drive_state.owner import DriveStateOwner
  from openpilot.starpilot.storage import starpilot_storage_root
  owner = DriveStateOwner(params, starpilot_storage_root() / "drive-state")
  state = owner.snapshot()
  owner.request("offroad", expected_revision=state.revision, authorized=lambda: True, override_allowed=lambda: True)


class OnroadManualUpdate:
  def __init__(self, params, is_offroad: Callable[[], bool], *, clock=time.monotonic, offroad=force_offroad):
    self.params, self.is_offroad, self.clock, self.offroad = params, is_offroad, clock, offroad
    self.pending: tuple[str, Callable[[], None]] | None = None
    self.deadline = 0.0
    self.offroad_since: float | None = None
    self.message = ""

  def warning(self, action: str) -> str:
    return WARNING.format(action=ACTION_NAMES[action])

  def confirmed(self, action: str, run: Callable[[], None]) -> None:
    """The user confirmed the warning: go Offroad, then run the action from tick()."""
    if self.pending is not None:
      return
    try:
      if not self.is_offroad():
        self.offroad(self.params)
    except Exception as error:
      cloudlog.exception("manual update: could not switch Offroad")
      self.message = f"Could not switch Offroad: {error}"
      return
    self.pending = (action, run)
    self.deadline = self.clock() + OFFROAD_TIMEOUT_S
    self.offroad_since = None
    self.message = "Switching to Offroad..."

  def tick(self) -> None:
    if self.pending is None:
      return
    now = self.clock()
    if not self.is_offroad():
      self.offroad_since = None
      if now > self.deadline:
        self.pending = None
        self.message = "The comma did not switch to Offroad; nothing was updated"
      return
    if self.offroad_since is None:
      self.offroad_since = now
    if now - self.offroad_since < SETTLE_S:
      return
    action, run = self.pending
    self.pending = None
    self.message = ""
    try:
      run()
    except Exception as error:
      cloudlog.exception("manual update: %s failed", action)
      self.message = f"Update could not start: {error}"
