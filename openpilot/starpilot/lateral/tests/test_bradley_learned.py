"""Bradley's menu: each Lateral Tune keeps its own learned values, and the Claude profile's friction shaping."""
import pytest

from opendbc.car.mazda import bradley
from opendbc.car.mazda.values import CAR
from openpilot.cereal import log
from openpilot.starpilot.lateral import bradley_claude, bradley_learned as bl
from openpilot.starpilot.schema_cache import put_cache


class FakeParams:
  def __init__(self):
    self.values = {}

  def get(self, key):
    return self.values.get(key)

  def put(self, key, value, block=False):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


@pytest.fixture
def store(tmp_path, monkeypatch):
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path / "params"))
  return tmp_path


def select(profile):
  bradley.save(bradley.LATERAL_PROFILE, profile)


def drive(params, profile, delay, friction, steer_ratio=18.5):
  """What the learners leave in Params after a drive on `profile`."""
  select(profile)
  bl.sync(params, CAR.MAZDA_CX_30)
  lag = log.Event.new_message(lateralDelay={"lateralDelayEstimate": delay, "status": "estimated", "validBlocks": 10})
  put_cache(params, "LiveDelay", lag)
  params.put("LiveDelaySpeedBins", {"initialLag": bradley.profile_baseline(profile)["steer_actuator_delay"] + 0.2,
                                    "bins": [{"speed": 30.25, "lateralDelayEstimate": delay, "status": "estimated"}]})
  torque = log.Event.new_message(lateralTorqueParameters={"valid": True, "frictionCoefficientFiltered": friction,
                                                          "latAccelFactorFiltered": 1.45})
  put_cache(params, "LiveTorqueParameters", torque)
  put_cache(params, "LiveParametersV2", log.Event.new_message(vehicleParameters={"steerRatio": steer_ratio}))


def summary(params, profile):
  return bl.summarize(bl.profile_values(params, profile), profile)


def test_switching_back_restores_what_the_profile_learned(store):
  params = FakeParams()
  drive(params, bradley.MORETORE, 0.32, 0.19)
  drive(params, bradley.CLAUDE, 0.55, 0.21)
  s = summary(params, bradley.MORETORE)  # filed under MoreTore, not live
  assert s["delay"] == pytest.approx(0.32) and s["friction"] == pytest.approx(0.19)

  select(bradley.MORETORE)
  bl.sync(params, CAR.MAZDA_CX_30)  # next drive on MoreTore
  s = bl.summarize(bl.live_values(params), bradley.MORETORE)
  assert s["delay"] == pytest.approx(0.32) and s["friction"] == pytest.approx(0.19)
  assert s["bins"] == [(30.25, pytest.approx(0.32), True)]
  assert summary(params, bradley.CLAUDE)["friction"] == pytest.approx(0.21)


def test_new_profile_starts_fresh_but_keeps_car_geometry(store):
  params = FakeParams()
  drive(params, bradley.MORETORE, 0.32, 0.19, steer_ratio=18.4)
  select(bradley.FROGPILOT)
  bl.sync(params, CAR.MAZDA_CX_30)
  for key in bl.TUNE_KEYS:
    assert params.get(key) is None
  assert bl.summarize(bl.live_values(params), bradley.FROGPILOT)["steer_ratio"] == pytest.approx(18.4)


def test_menu_switches_without_driving_do_not_move_values(store):
  params = FakeParams()
  drive(params, bradley.MORETORE, 0.32, 0.19)
  live = dict(params.values)
  select(bradley.FROGPILOT)
  select(bradley.CLAUDE)
  select(bradley.MORETORE)
  bl.sync(params, CAR.MAZDA_CX_30)
  assert params.values == live


def test_other_cars_are_untouched(store):
  params = FakeParams()
  params.put("LiveDelay", b"x")
  bl.sync(params, CAR.MAZDA_CX_30_2023)
  assert params.values == {"LiveDelay": b"x"}
  assert not (store / "bradley_learned").exists()


def test_reset_of_the_live_profile_waits_for_the_next_start(store):
  params = FakeParams()
  drive(params, bradley.MORETORE, 0.32, 0.19)
  assert bl.request_reset(bradley.MORETORE) == "next_drive"
  assert bl.summarize(bl.live_values(params), bradley.MORETORE)["reset_pending"]
  assert params.get("LiveDelay") is not None  # learners may be running: nothing changes under them
  bl.sync(params, CAR.MAZDA_CX_30)
  for key in bl.TUNE_KEYS:
    assert params.get(key) is None
  assert params.get("LiveParametersV2") is not None
  assert not bl.reset_pending(bradley.MORETORE)


def test_reset_of_a_stored_profile_is_immediate(store):
  params = FakeParams()
  drive(params, bradley.MORETORE, 0.32, 0.19)
  drive(params, bradley.CLAUDE, 0.55, 0.21)
  assert bl.request_reset(bradley.MORETORE) == "now"
  s = summary(params, bradley.MORETORE)
  assert s["delay"] is None and s["friction"] is None and s["steer_ratio"] is not None
  assert summary(params, bradley.CLAUDE)["friction"] == pytest.approx(0.21)  # live profile untouched


def test_interrupted_switch_does_not_file_half_loaded_values(store):
  params = FakeParams()
  drive(params, bradley.MORETORE, 0.32, 0.19)
  select(bradley.CLAUDE)
  real_load = bl._load_into_params

  def crash(*args):
    raise OSError("power lost")
  bl._load_into_params = crash
  try:
    bl.sync(params, CAR.MAZDA_CX_30)
  finally:
    bl._load_into_params = real_load
  params.put("LiveDelay", b"garbage")  # half-written state
  bl.sync(params, CAR.MAZDA_CX_30)  # retried on the next start: MoreTore's copy must not be overwritten
  assert summary(params, bradley.MORETORE)["delay"] == pytest.approx(0.32)
  assert params.get("LiveDelay") is None


def test_summary_and_short_text(store):
  params = FakeParams()
  drive(params, bradley.MORETORE, 0.32, 0.19)
  s = bl.summarize(bl.live_values(params), bradley.MORETORE)
  assert s["delay_base"] == pytest.approx(0.7) and s["friction_base"] == pytest.approx(0.238)
  assert bl.short_summary(s) == "delay 0.32 s (-0.38) · friction -20%"
  assert bl.short_summary(bl.summarize(None, bradley.CLAUDE)) == "delay not learned yet"


def test_claude_profile_car_params():
  values = bradley.LATERAL_PROFILE_VALUES[bradley.CLAUDE]
  assert values["steer_actuator_delay"] + 0.2 == pytest.approx(0.55)
  assert bradley.profile_baseline(bradley.CLAUDE)["steer_ratio"] == 18.5
  assert bradley.profile_baseline(bradley.JWONG)["friction"] == 0.367


def test_claude_friction_shaper():
  shaper = bradley_claude.FrictionShaper(0.01)
  assert shaper.update(0.4, 0.2, active=False) == (0.4, 0.3)  # follows the input while disengaged
  x, threshold = shaper.update(-0.4, 0.2, active=True)
  assert x == pytest.approx(0.4 - 0.8 * 0.01 / 0.06) and threshold == 0.3
  assert shaper.update(0.0, 0.5, active=True)[1] == 0.5  # never narrows a wider threshold
  # a one-frame 0.1 deg-sized flip barely moves it
  shaper = bradley_claude.FrictionShaper(0.01)
  shaper.update(0.03, 0.2, active=False)
  assert shaper.update(-0.03, 0.2, active=True)[0] == pytest.approx(0.02)  # stays positive: no sign flip
