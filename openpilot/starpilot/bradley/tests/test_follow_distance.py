"""Bradley's menu: openpilot's personality follows the CX-30's distance bars."""
from types import SimpleNamespace

import pytest

from opendbc.car.mazda import bradley
from openpilot.starpilot.bradley import follow_distance


class FakeParams:
  def __init__(self, personality=1):
    self.values = {"LongitudinalPersonality": personality}
    self.writes = 0

  def get(self, key, return_default=False):
    return self.values[key]

  def put(self, key, value):
    self.values[key] = value
    self.writes += 1


@pytest.fixture
def enabled(monkeypatch):
  state = {bradley.FOLLOW_FROM_CAR: True}
  monkeypatch.setattr(bradley, "load", lambda: dict(bradley.DEFAULTS, **state))
  return state


def test_bars_set_the_personality_when_they_change(enabled):
  params = FakeParams()
  sync = follow_distance.FollowDistanceSync(params)
  for setting, personality in ((4, 0), (3, 1), (2, 2), (1, 2)):
    sync.update(setting)
    assert params.values["LongitudinalPersonality"] == personality


def test_a_settings_pick_holds_until_the_bars_move(enabled):
  params = FakeParams()
  sync = follow_distance.FollowDistanceSync(params)
  sync.update(3)
  params.values["LongitudinalPersonality"] = 2  # picked in Settings
  for _ in range(100):
    sync.update(3)
  assert params.values["LongitudinalPersonality"] == 2
  sync.update(4)
  assert params.values["LongitudinalPersonality"] == 0


def test_mrcc_off_and_the_toggle_off_change_nothing(enabled):
  params = FakeParams(personality=1)
  sync = follow_distance.FollowDistanceSync(params)
  sync.update(0)
  assert params.writes == 0
  enabled[bradley.FOLLOW_FROM_CAR] = False
  sync.settings_t = -10.0  # past the once-a-second re-read
  sync.update(4)
  assert params.values["LongitudinalPersonality"] == 1 and params.writes == 0


def test_card_hook_only_for_the_cx30_under_openpilot_long(enabled, monkeypatch, tmp_path):
  monkeypatch.setattr(follow_distance, "BARS_PATH", str(tmp_path / "bars"))
  owner = SimpleNamespace(params=FakeParams())
  cp = SimpleNamespace(carFingerprint=bradley.CAR.MAZDA_CX_30, openpilotLongitudinalControl=False)
  follow_distance.sync(owner, cp, SimpleNamespace(distance_setting=4))
  assert owner.params.writes == 0
  cp.openpilotLongitudinalControl = True
  follow_distance.sync(owner, cp, SimpleNamespace(distance_setting=4))
  assert owner.params.values["LongitudinalPersonality"] == 0
  follow_distance.sync(owner, cp, None)  # never raises into card


def test_car_bars_reach_the_ui(monkeypatch, tmp_path):
  monkeypatch.setattr(follow_distance, "BARS_PATH", str(tmp_path / "bars"))
  monkeypatch.setattr(follow_distance, "_bars_last", {"value": None, "t": -10.0})
  assert follow_distance.read_bars() is None
  for setting, bars in ((4, 1), (3, 2), (2, 3), (1, 4), (0, 0)):
    follow_distance.publish_bars(setting)
    assert follow_distance.read_bars() == bars


def test_bars_publish_in_every_long_mode(enabled, monkeypatch, tmp_path):
  monkeypatch.setattr(follow_distance, "BARS_PATH", str(tmp_path / "bars"))
  monkeypatch.setattr(follow_distance, "_bars_last", {"value": None, "t": -10.0})
  owner = SimpleNamespace(params=FakeParams())
  cp = SimpleNamespace(carFingerprint=bradley.CAR.MAZDA_CX_30, openpilotLongitudinalControl=False)  # MRCC mode
  follow_distance.sync(owner, cp, SimpleNamespace(distance_setting=2))
  assert follow_distance.read_bars() == 3 and owner.params.writes == 0


def test_turning_the_toggle_on_syncs_to_the_bars_as_they_are(enabled):
  params = FakeParams(personality=1)
  sync = follow_distance.FollowDistanceSync(params)
  enabled[bradley.FOLLOW_FROM_CAR] = False
  sync.update(4)
  enabled[bradley.FOLLOW_FROM_CAR] = True
  sync.settings_t = -10.0  # past the once-a-second re-read
  sync.update(4)
  assert params.values["LongitudinalPersonality"] == 0
