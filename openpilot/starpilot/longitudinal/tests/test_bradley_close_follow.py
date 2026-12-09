"""Bradley's menu, Low-Speed Close Follow: the follow time it plans with, the stop landing, and experimental mode."""
from types import SimpleNamespace

import pytest

from openpilot.starpilot.longitudinal import bradley_close_follow as cf

DT = 0.05


def lead(v=3.6, a=0.0, d=10.0, present=True):
  return SimpleNamespace(present=present, vLead=v, aLeadK=a, dRel=d)


def settle(follow, the_lead, v_ego, t_follow=1.45, seconds=10.0):
  out = None
  for _ in range(int(seconds / DT)):
    out = follow.update(the_lead, v_ego, t_follow)
  return out


def test_matching_speed_in_slow_traffic_plans_a_short_gap():
  t, landing = settle(cf.CloseFollow(DT), lead(v=3.6), 3.6)
  assert t == pytest.approx(1.45 * 0.43)  # 8 mph: 6 m + 2.2 m instead of 6 m + 5.2 m
  assert landing == 0.0


@pytest.mark.parametrize("v", [12.5, 20.0, 30.0])
def test_from_28_mph_up_nothing_changes(v):
  assert settle(cf.CloseFollow(DT), lead(v=v), v)[0] == pytest.approx(1.45)


def test_never_below_the_floor_nor_above_the_profile():
  assert settle(cf.CloseFollow(DT), lead(v=0.0), 0.0, t_follow=1.25)[0] == pytest.approx(cf.CLOSE_FOLLOW_MIN_T)
  assert settle(cf.CloseFollow(DT), lead(v=0.5), 0.5, t_follow=0.5)[0] == pytest.approx(0.5)


@pytest.mark.parametrize("the_lead, v_ego", [(lead(v=3.6, a=-1.5), 3.6), (lead(v=1.0), 4.5)])
def test_full_follow_time_comes_back_at_once_when_the_lead_brakes_or_we_close(the_lead, v_ego):
  follow = cf.CloseFollow(DT)
  settle(follow, lead(v=3.6), 3.6)
  assert follow.update(the_lead, v_ego, 1.45)[0] == pytest.approx(1.45)


def test_the_short_gap_returns_gradually():
  follow = cf.CloseFollow(DT)
  follow.update(lead(v=3.6, a=-1.5), 3.6, 1.45)
  t1 = settle(follow, lead(v=3.6), 3.6, seconds=1.0)[0]
  t_end = settle(follow, lead(v=3.6), 3.6, seconds=cf.RELAX_S)[0]
  assert t_end < t1 < 1.45


def test_no_lead_leaves_the_plan_alone():
  assert cf.CloseFollow(DT).update(lead(present=False), 3.6, 1.45) == (1.45, 0.0)
  assert cf.CloseFollow(DT).update(None, 3.6, 1.45) == (1.45, 0.0)


def test_stop_landing_builds_while_the_lead_brakes_and_fades_after():
  follow = cf.CloseFollow(DT)
  assert follow.update(lead(v=5.0, a=-2.0), 5.0, 1.45)[1] < cf.STOP_LANDING_M  # ramps in, no step
  assert settle(follow, lead(v=5.0, a=-2.0), 5.0, seconds=cf.LANDING_RISE_S)[1] == pytest.approx(cf.STOP_LANDING_M)
  settle(follow, lead(v=0.0, a=0.0), 0.0, seconds=cf.LANDING_FALL_S + 0.1)
  assert follow.landing == 0.0


def test_a_car_already_stopped_gets_no_landing_shift():
  assert settle(cf.CloseFollow(DT), lead(v=0.0, a=0.0, d=30.0), 6.7)[1] == 0.0


def test_reset():
  follow = cf.CloseFollow(DT)
  settle(follow, lead(v=5.0, a=-2.0), 5.0)
  follow.reset()
  assert (follow.weight, follow.landing) == (0.0, 0.0)


def gap_open(**kw):
  args = dict(lead=lead(v=3.6, d=14.0), v_ego=3.6, t_follow=0.56, model_accel=0.0, model_stop=False, mpc_accel=0.4,
              stop_distance=6.0)
  args.update(kw)
  return cf.holds_gap_open(**args)


def test_experimental_model_holding_a_gap_open_behind_a_moving_car():
  assert gap_open()


@pytest.mark.parametrize("kw", [
  dict(model_stop=True),  # a stop it wants: the model keeps it
  dict(model_accel=-0.5),  # real braking it asks for
  dict(model_accel=-0.2),  # an early, gentle slowdown (a light past the lead): the model keeps it
  dict(lead=lead(v=0.5, d=14.0)),  # the car ahead is stopped
  dict(lead=lead(v=3.6, a=-1.0, d=14.0)),  # the car ahead is braking
  dict(lead=lead(v=3.6, d=8.5)),  # already at the planner's gap
  dict(v_ego=13.0, lead=lead(v=13.0, d=40.0)),  # above 28 mph
  dict(mpc_accel=-0.1),  # the planner wants less than the model
  dict(lead=lead(present=False)),
])
def test_experimental_model_keeps_control_otherwise(kw):
  assert not gap_open(**kw)


def test_setting_defaults_off_and_works_only_on_the_cx30(tmp_path, monkeypatch):
  from opendbc.car.mazda import bradley
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path / "params"))
  assert bradley.load()[bradley.CLOSE_FOLLOW] is False
  assert cf.close_follow_for(SimpleNamespace(carFingerprint=bradley.CAR.MAZDA_CX_30)) is None
  bradley.save(bradley.CLOSE_FOLLOW, True)
  assert isinstance(cf.close_follow_for(SimpleNamespace(carFingerprint=bradley.CAR.MAZDA_CX_30)), cf.CloseFollow)
  assert cf.close_follow_for(SimpleNamespace(carFingerprint="TOYOTA_RAV4")) is None
