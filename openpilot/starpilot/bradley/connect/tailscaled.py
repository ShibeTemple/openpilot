"""Bradley Connect: the manager's bradley_tailscaled process. Replaces itself with tailscaled (userspace mode)."""
import os
import time

from openpilot.common.realtime import set_core_affinity
from openpilot.starpilot.bradley.connect import tailscale


def main() -> None:
  if not tailscale.installed():
    while True:  # should_run() keeps this from starting; if it does, idle until the manager stops it
      time.sleep(60)
  os.makedirs(os.path.join(tailscale.root(), "state"), exist_ok=True)
  try:
    os.nice(10)
  except OSError:
    pass
  set_core_affinity([0, 1, 2])  # it encrypts what bradley_connectd uploads: also kept off the driving cores
  args = tailscale.daemon_args()
  os.execv(args[0], args)


if __name__ == "__main__":
  main()
