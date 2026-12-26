"""K9(12-26 진욱님): 오른쪽 분기·나들목 앞에서 100 → 80까지만 부드럽게."""
import time
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import carrot_serv as cs
from openpilot.selfdrive.carrot.k9_exit_assist import ExitSlow

DT = 0.05


def _run(v=100.0, start=1500.0, edge=lambda d: 4.4, lamp=lambda d: False, blocked=lambda d: False, valid=lambda d: True, jump=lambda d: 0.0):
  """상한을 그대로 따라가는 차(가속 없음). [(거리, 속도, 상한)]"""
  s, d, out = ExitSlow(), start, []
  while d > 0:
    cap = s.update(d + jump(d), v, edge(d), lamp(d), blocked(d), DT, valid(d))
    v = min(v, max(cap, v - 3.0 * 3.6 * DT))
    d -= v / 3.6 * DT
    out.append((d, v, cap))
  return out


def _at(out, d):
  return next(x for x in out if x[0] <= d)


@pytest.mark.parametrize('v', [90.0, 100.0, 110.0])
def test_reaches_80_before_the_exit_opens_and_never_below(v):
  out = _run(v)
  assert _at(out, 390.0)[1] == pytest.approx(80.0, abs=1.5)
  assert min(x[1] for x in out) >= 80.0 and _at(out, 850.0)[1] == v
  hardest = max((a[1] - b[1]) / 3.6 / DT for a, b in zip(out, out[1:]))
  assert hardest < 0.75


def test_already_slow_car_is_left_alone():
  assert all(x[1] == 75.0 and x[2] >= 80.0 for x in _run(75.0))


@pytest.mark.parametrize('edge', [5.9, 7.9, 12.0, None])
def test_not_in_the_last_lane(edge):
  assert all(x[2] == 250.0 for x in _run(edge=lambda d: edge))


def test_a_short_misread_edge_does_not_start_it():
  assert all(x[2] == 250.0 for x in _run(edge=lambda d: 4.4 if 830 < d < 845 else 12.0))


def test_moving_to_a_middle_lane_releases_it():
  assert _at(_run(edge=lambda d: 4.4 if d > 600 else 11.5), 540.0)[2] == 250.0


@pytest.mark.parametrize('kw', [dict(valid=lambda d: not 285 < d < 300), dict(jump=lambda d: 150.0 if 297 < d < 300 else 0.0), dict(jump=lambda d: -d if 297 < d < 300 else 0.0)])
def test_short_glitch_near_the_exit_does_not_speed_up(kw):
  assert max(x[1] for x in _run(**kw) if x[0] < 380) < 81.0


def test_push_back_survives_a_glitch():
  out = _run(blocked=lambda d: 550 < d < 600, jump=lambda d: 150.0 if 497 < d < 500 else 0.0)
  assert all(x[2] == 250.0 for x in out if x[0] < 590)


def test_late_move_into_the_last_lane_is_still_gentle():
  out = _run(edge=lambda d: 4.4 if d < 450 else 8.0)
  assert max((a[1] - b[1]) / 3.6 / DT for a, b in zip(out, out[1:])) < 0.75
  assert out[-1][1] < 85.0


def test_kept_when_the_exit_lane_opens():
  out = _run(edge=lambda d: 4.4 if d > 350 else 8.0)
  assert _at(out, 200.0)[2] == 80.0


@pytest.mark.parametrize('kw', [dict(edge=lambda d: 4.8 if d > 350 else 11.8), dict(edge=lambda d: 4.8 if d > 350 else 8.0, jump=lambda d: 120.0 if d < 320 else 0.0)])
def test_two_lane_exit_or_corrected_distance_does_not_speed_up(kw):
  assert max(x[1] for x in _run(**kw) if x[0] < 380) < 81.0


def test_nonsense_edge_is_not_the_last_lane():
  assert all(x[2] == 250.0 for x in _run(edge=lambda d: -1.0))


def test_left_blinker_and_push_back_release_it():
  assert _at(_run(lamp=lambda d: 500 < d < 600), 550.0)[2] == 250.0
  assert all(x[2] == 250.0 for x in _run(blocked=lambda d: 550 < d < 600) if x[0] < 590)


def test_next_fork_starts_fresh():
  s = ExitSlow()
  for _ in range(30):
    assert s.update(290.0, 100.0, 4.4, False, True, DT) == 250.0
  for _ in range(40):
    cap = s.update(800.0, 100.0, 4.4, False, False, DT)
  assert cap < 250.0


def _serv(turn=4, access=True, edge=3.6, std=0.2, dist=400.0, v=100.0):
  s = cs.CarrotServ.__new__(cs.CarrotServ)
  s.atc_paused = False
  class SM(dict):
    alive = {'modelV2': True}
  sm = SM(modelV2=NS(roadEdges=[NS(y=[-9.0]), NS(y=[edge])], roadEdgeStds=[0.2, std]), carState=NS(leftBlinker=False))
  cap = 250
  for _ in range(26):
    cap = s._k9_exit_slow(sm, turn, dist, v, access)
    time.sleep(0.05)
  return cap


def test_wired_into_carrot_serv():
  assert 80.0 <= _serv() < 106.0          # 값이 실제로 나옴(오류를 삼키지 않음)
  assert _serv(turn=3) == _serv(access=False) == _serv(edge=7.0) == _serv(std=1.5) == 250
