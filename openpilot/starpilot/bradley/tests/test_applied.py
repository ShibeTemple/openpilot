"""Bradley's menu: the green / yellow / red row that says whether changed settings are in effect yet."""
import pytest

from opendbc.car.mazda import bradley
from openpilot.starpilot.bradley import applied, ghost


@pytest.fixture
def menu(tmp_path, monkeypatch):
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path / "params"))
  monkeypatch.setattr(applied, "BOOT_PATH", str(tmp_path / "boot.json"))
  monkeypatch.setattr(applied, "DRIVE_PATH", str(tmp_path / "drive.json"))
  monkeypatch.setenv(ghost.ENV, "1")
  card = {"alive": True}
  monkeypatch.setattr(applied, "_alive", lambda pid: card["alive"])
  return card


def test_nothing_changed(menu):
  applied.record_boot()
  applied.record_drive()
  for onroad in (False, True):
    s = applied.status(onroad)
    assert (s.level, s.title, s.detail) == (applied.CURRENT, "Everything current", "")


def test_car_off_changes_load_by_themselves(menu):
  applied.record_boot()
  applied.record_drive()
  bradley.save(bradley.LATERAL_PROFILE, bradley.CLAUDE)
  bradley.save(bradley.MRCC_ONLY, True)
  s = applied.status(onroad=False)
  assert s.level == applied.NEXT_DRIVE
  assert s.color == applied.COLORS[applied.CURRENT]  # green: nothing to do
  assert s.changes == ("Driving Mode StarPilot / Blended → MRCC", "Steering Tune Adv. FP → Claude")


def test_car_on_with_older_settings_needs_a_restart(menu):
  applied.record_boot()
  applied.record_drive()
  bradley.save(bradley.TIRE_CORRECTION, True)
  s = applied.status(onroad=True)
  assert (s.level, s.title, s.changes) == (applied.RESTART, "Restart needed", ("27jwong Tire Speed Correction on",))

  applied.record_drive()  # openpilot restarted and picked them up
  assert applied.status(onroad=True).level == applied.CURRENT


def test_changing_back_is_current_again(menu):
  applied.record_drive()
  bradley.save(bradley.LATERAL_PROFILE, bradley.MORETORE)
  bradley.save(bradley.LATERAL_PROFILE, bradley.ADVANCED_FROGPILOT)
  assert applied.status(onroad=True).level == applied.CURRENT


def test_while_openpilot_starts(menu):
  menu["alive"] = False
  applied.record_drive()
  bradley.save(bradley.LATERAL_PROFILE, bradley.CLAUDE)
  assert applied.status(onroad=True).title == "openpilot is starting"


def test_ghost_mode_needs_a_reboot(menu):
  applied.record_boot()
  applied.record_drive()
  bradley.save(bradley.GHOST_MODE, False)
  bradley.save(bradley.LATERAL_PROFILE, bradley.FROGPILOT)
  for onroad in (False, True):
    s = applied.status(onroad)
    assert (s.level, s.title) == (applied.REBOOT, "Reboot needed")
    assert s.changes == ("Ghost Mode off", "Steering Tune Adv. FP → FrogPilot")


def test_live_display_rows_never_need_a_restart(menu):
  applied.record_boot()
  applied.record_drive()
  bradley.save(bradley.STEER_COLUMN, False)
  bradley.save(bradley.LOOKAHEAD_BAR, False)
  assert applied.status(onroad=True).level == applied.CURRENT


def test_pending_learned_reset(menu, monkeypatch):
  from openpilot.starpilot.lateral import bradley_learned
  applied.record_drive()
  monkeypatch.setattr(bradley_learned, "reset_pending", lambda profile: True)
  s = applied.status(onroad=True)
  assert (s.level, s.notes) == (applied.RESTART, ("learned tune reset",))
  assert applied.status(onroad=False).level == applied.NEXT_DRIVE


def test_steerwatch_waits_for_this_drives_record(menu, monkeypatch):
  """steerwatchd starts with the car, before card has fingerprinted: the file still holds the previous drive's tune."""
  from openpilot.starpilot.bradley import steerwatchd
  bradley.save(bradley.LATERAL_PROFILE, bradley.FROGPILOT)
  applied.record_drive()  # the previous drive, on FrogPilot
  menu["alive"] = False  # its card has exited
  bradley.save(bradley.LATERAL_PROFILE, bradley.CLAUDE)
  drive = steerwatchd.Drive(params=None)
  assert drive.profile is None and not drive.settings_confirmed  # not labelled with the old record
  applied.record_drive()  # this drive's card writes its record
  menu["alive"] = True
  drive.refresh_settings()
  assert drive.profile == bradley.CLAUDE and drive.settings_confirmed
  assert drive.baseline == bradley.profile_baseline(bradley.CLAUDE)
  bradley.save(bradley.LATERAL_PROFILE, bradley.MORETORE)  # a change mid-drive doesn't relabel it
  drive.refresh_settings()
  assert drive.profile == bradley.CLAUDE


def test_steerwatch_falls_back_at_the_end_of_a_drive(menu):
  from openpilot.starpilot.bradley import steerwatchd
  menu["alive"] = False
  bradley.save(bradley.LATERAL_PROFILE, bradley.CLAUDE)
  drive = steerwatchd.Drive(params=None)
  drive.refresh_settings(final=True)
  assert drive.profile == bradley.CLAUDE and not drive.settings_confirmed


def test_onroad_info_line():
  from opendbc.car.mazda import bradley as b
  s = dict(b.DEFAULTS)
  assert applied.info_line_text(s, None, True, 2, False) == "Adv. FP  |  Blended · 27jwong long  |  Relaxed"
  s.update({b.LATERAL_PROFILE: b.CLAUDE, b.CLOSE_FOLLOW: True, b.STALK_EXPERIMENTAL: True})
  assert (applied.info_line_text(s, None, False, 0, True) ==
          "Claude  |  StarPilot · 27jwong long  |  Aggressive · close follow · 4 bars = exp  |  STOCK MRCC")
  assert applied.info_line_text(dict(s, **{b.MRCC_SNG: True}), None, True, 1, False) == "Claude  |  MRCC S&G"
  # what card started with wins over a menu change that hasn't loaded yet
  assert applied.info_line_text(dict(b.DEFAULTS), {b.LATERAL_PROFILE: b.MORETORE}, True, 1, False).startswith("MoreTore")


def test_overlays_know_a_cx30_drive_from_any_other(menu, monkeypatch):
  monkeypatch.setattr(applied, "_alive", lambda pid: True)
  applied.record_drive("MAZDA_CX_30")
  assert applied.cx30_drive()
  applied.record_drive("TOYOTA_RAV4")
  assert not applied.cx30_drive()
