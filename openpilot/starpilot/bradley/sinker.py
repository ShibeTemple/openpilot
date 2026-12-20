"""Live-apply safe Bradley menu settings while driving when openpilot is disengaged.

Lateral and longitudinal tunes are never applied live: part of each is fixed when openpilot
starts. Only settings accepted by bradley.can_hot_apply(key, old, new) are hot-applied via
/dev/shm/bradley_live.json; settings that alter CarParams safety configs, require
module re-imports, or change boot-time behavior keep the yellow/red restart-required flow.
"""
import os

from opendbc.car.mazda import bradley
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.bradley import applied

SAFE_MAX_SPEED_MPS = 16.6  # ~60 kph -- above this nothing is applied live


class Bradleysinkd:
  def __init__(self, sm=None):
    if sm is None:
      import openpilot.cereal.messaging as messaging
      sm = messaging.SubMaster(['selfdriveState', 'carState'])
    self.sm = sm
    self.menu_mtime_ns = -1
    self.applied = applied.load_drive() or {}
    self.pending = False

  def safe_to_apply(self) -> tuple[bool, str]:
    if not self.sm.seen.get('selfdriveState', False) or not self.sm.seen.get('carState', False):
      return False, "no state"
    if not self.sm.valid.get('selfdriveState', False) or not self.sm.valid.get('carState', False):
      return False, "invalid state"
    if not self.sm.alive.get('selfdriveState', False) or not self.sm.alive.get('carState', False):
      return False, "stale state"
    ss, cs = self.sm['selfdriveState'], self.sm['carState']
    if ss.enabled:
      return False, "engaged"
    if cs.steeringPressed:
      return False, "steering pressed"
    if cs.brakePressed:
      return False, "braking"
    if abs(cs.vEgo) > SAFE_MAX_SPEED_MPS:
      return False, "over speed"
    return True, "ok"

  def step(self) -> dict:
    self.sm.update(0)
    try:
      mtime_ns = os.stat(bradley.settings_path()).st_mtime_ns
    except FileNotFoundError:
      return {}

    if mtime_ns == self.menu_mtime_ns and not self.pending:
      return {}

    self.menu_mtime_ns = mtime_ns
    drive = applied.running_drive()
    if drive is not None:
      self.applied = drive
    elif not self.applied:
      self.applied = applied.load_drive() or {}
    if not self.applied:
      self.pending = True
      applied.record_partial_skip("starting")
      return {}

    new = bradley.load()
    hot = {
      k: v for k, v in new.items()
      if k in self.applied and v != self.applied.get(k) and bradley.can_hot_apply(k, self.applied.get(k), v)
    }
    if not hot:
      self.pending = False
      applied.clear_sink_state()
      return {}

    ok, why = self.safe_to_apply()
    if not ok:
      self.pending = True
      applied.record_partial_skip(why, tuple(sorted(hot)))
      return {}

    for k, v in hot.items():
      bradley.apply_live(k, v)
    self.applied = {**self.applied, **hot}
    applied.record_drive_partial(self.applied)
    self.pending = False
    cloudlog.info(f"bradleysinkd: live-applied {sorted(hot)}")
    return hot


def main() -> None:
  rk = Ratekeeper(10, print_delay_threshold=None)
  sinker = Bradleysinkd()
  while True:
    sinker.step()
    rk.keep_time()


if __name__ == "__main__":
  main()
