"""Bradley's menu: each Lateral Tune keeps its own learned values; the Claude profile's values and pipeline."""
import pytest

from opendbc.car.mazda import bradley
from opendbc.car.mazda.values import CAR
from openpilot.cereal import log
from openpilot.starpilot.lateral import bradley_learned as bl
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
  """Claude is mazda-frogpilot's values on its pipeline, starting from the car's learned steer ratio."""
  claude, frogpilot = bradley.LATERAL_PROFILE_VALUES[bradley.CLAUDE], bradley.LATERAL_PROFILE_VALUES[bradley.FROGPILOT]
  assert {k: v for k, v in claude.items() if k != "steer_ratio"} == frogpilot
  assert bradley.profile_baseline(bradley.CLAUDE)["steer_ratio"] == 18.5
  assert bradley.profile_baseline(bradley.JWONG)["friction"] == 0.33  # override.toml's, what his branch drove with
  assert bradley.uses_frogpilot_pipeline(bradley.CLAUDE) and bradley.uses_frogpilot_pipeline(bradley.ADVANCED_FROGPILOT)
  assert not any(bradley.uses_frogpilot_pipeline(p) for p in (bradley.JWONG, bradley.MORETORE, bradley.FROGPILOT))


def test_claude_runs_the_frogpilot_pipeline(store):
  from types import SimpleNamespace
  cp = SimpleNamespace(carFingerprint=CAR.MAZDA_CX_30)
  bradley._frogpilot_pipeline_selected.cache_clear()
  select(bradley.CLAUDE)
  assert bradley.advanced_frogpilot_active(cp)
  bradley._frogpilot_pipeline_selected.cache_clear()
  select(bradley.FROGPILOT)
  assert not bradley.advanced_frogpilot_active(cp)
  bradley._frogpilot_pipeline_selected.cache_clear()


def test_a_new_revision_starts_the_tunes_torque_over_and_keeps_its_delay(store, monkeypatch):
  params = FakeParams()
  monkeypatch.setattr(bradley, "PROFILE_REVISIONS", {})
  drive(params, bradley.CLAUDE, 0.36, 0.188, steer_ratio=17.9)  # learned under the first Claude
  bl.sync(params, CAR.MAZDA_CX_30)
  assert summary(params, bradley.CLAUDE)["delay"] == pytest.approx(0.36)  # same revision: kept
  monkeypatch.setattr(bradley, "PROFILE_REVISIONS", {bradley.CLAUDE: 2})
  bl.sync(params, CAR.MAZDA_CX_30)  # the next start on the revised tune
  assert params.get("LiveTorqueParameters") is None and params.get("LiveDelaySpeedBins") is None
  assert summary(params, bradley.CLAUDE)["delay"] == pytest.approx(0.36)  # the car's lag: kept
  assert params.get("LiveParametersV2") is not None  # steer ratio and alignment describe the car: kept
  drive(params, bradley.CLAUDE, 0.5, 0.3)
  bl.sync(params, CAR.MAZDA_CX_30)
  assert summary(params, bradley.CLAUDE)["friction"] == pytest.approx(0.3)  # only once

