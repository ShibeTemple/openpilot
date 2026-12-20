"""Bradley's menu: device-level additions (Ghost Mode, settings status, steering watch, Bradley Connect).

Car-level settings and their hooks are in opendbc/car/mazda/bradley.py; the menu is
selfdrive/ui/layouts/settings/bradley.py.
"""


def drive_start(params, fingerprint) -> None:
  """card, before it writes CarParams: load this tune's learned values and note which settings this drive runs with."""
  from openpilot.starpilot.bradley import applied
  from openpilot.starpilot.lateral import bradley_learned
  bradley_learned.sync(params, fingerprint)
  applied.record_drive(fingerprint)
