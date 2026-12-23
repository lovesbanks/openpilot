"""K9 시내 회전 차로(12-24): 중간 교차로는 직진 차로로, 마지막 교차로를 지나 회전 차로로. 판단부와 carrot_serv 연결."""
import time
from types import SimpleNamespace as NS

from openpilot.selfdrive.carrot.k9_turn_lane import EARLY_M, TurnLane, edge_bad, lane_ok, lanes_right

S, R, L = 1, 4, 2                       # 화살표 비트(시험용)
MID = (4, [L, S, S, R], [0, S, S, 0])   # 1차로 좌회전, 2·3 직진, 4차로 우회전 전용


def pic(d, n=4, turn=MID[1], avail=MID[2], etc=(0, 0, 0, 0)):
  return n, d, list(turn), list(avail), list(etc)


def run(t, sec, **kw):
  a = dict(left=False, turn_d=900.0, pic=pic(400.0), right_n=None, changing=False)
  a.update(kw)
  r = None
  for _ in range(round(sec / 0.1)):
    r = t.update(0.1, **a)
  return r


def test_lane_picture():
  assert lane_ok([S], [S], [0], 0) and not lane_ok([S], [0], [0], 0) and not lane_ok([S], [S], [0x40], 0)
  assert edge_bad(MID[1], MID[2], [0] * 4, 4, False) == 1 and edge_bad(MID[1], MID[2], [0] * 4, 4, True) == 1
  assert edge_bad([S] * 3, [S] * 3, [0] * 3, 3, False) == 0
  assert edge_bad([S] * 3, [0] * 3, [0] * 3, 3, False) is None
  assert lanes_right(1.7, 1.7 + 0.8, 0.2, 3.4) == 0 and lanes_right(1.7, 1.7 + 7.0, 0.2, 3.4) == 2
  assert lanes_right(1.7, 1.7 + 1.7, 0.2, 3.4) is None and lanes_right(1.7, 5.0, 0.9, 3.4) is None


def test_waits_until_the_last_intersection():
  t = TurnLane()
  assert run(t, 0.1) == 0.0 and t.why == "WAIT1"                              # 4차로는 우회전 전용: 아직 가지 않음
  assert run(t, 2.0, right_n=1) == 0.0                                        # 3차로(옆이 4차로)에 있음: 그대로
  assert run(t, 2.0, right_n=2) == EARLY_M                                    # 2차로: 한 차로 더 가도 직진됨
  assert run(t, 0.1, right_n=1) == 0.0                                        # 옮긴 뒤에는 다시 기다림
  assert run(t, 2.0, turn_d=480.0, pic=pic(480.0, avail=[0, 0, 0, R])) == EARLY_M and t.why == "TURN"   # 지난 뒤: 우회전 차로로
  t = TurnLane()
  assert run(t, 2.0, pic=pic(400.0, 3, [S] * 3, [S] * 3)) == EARLY_M          # 중간 교차로를 끝 차로로 직진할 수 있음
  assert run(t, 0.1, pic=pic(400.0, 3, [S] * 3, [S] * 3), right_n=0) == 0.0   # 이미 맨 오른쪽: 옆으로 벌어지는 길로 안 들어감


def test_never_misses_the_turn_by_waiting():
  assert run(TurnLane(), 3.0, turn_d=500.0, pic=pic(400.0)) is None           # 지난 뒤 100m뿐: 기다리지 않고 원래대로
  assert run(TurnLane(), 3.0, pic=None) is None                               # 그림 없음: 원래대로
  assert run(TurnLane(), 3.0, turn_d=300.0, pic=pic(400.0)) is None           # 회전 뒤 교차로의 그림: 쓰지 않음
  assert run(TurnLane(), 3.0, pic=pic(400.0, avail=[0] * 4)) is None          # 갈 수 있는 차로가 없다는 그림: 믿지 않음
  t = TurnLane()
  run(t, 2.0, turn_d=480.0, pic=pic(480.0, avail=[0, 0, 0, R]))
  assert run(t, 0.5, turn_d=470.0, pic=None) == EARLY_M and run(t, 1.5, turn_d=450.0, pic=None) is None   # 그림이 깜빡여도 1초 유지
  assert run(t, 0.1, turn_d=0.0) is None and t.why == ""


def test_room_grows_with_speed_and_lanes():
  a = dict(left=True, turn_d=700.0, pic=pic(450.0))
  assert run(TurnLane(), 2.0, v_ego=8.0, **a) == 0.0                          # 천천히: 250m면 두 차로 옮길 수 있음
  assert run(TurnLane(), 2.0, v_ego=16.7, **a) is None                        # 시속 60: 모자람 → 원래대로 700m부터
  assert run(TurnLane(), 2.0, v_ego=16.7, turn_d=700.0, pic=pic(450.0), right_n=1) == 0.0   # 한 차로면 됨


def test_does_not_flip_when_the_camera_count_drops_out():
  t, d, got = TurnLane(), 700.0, []
  for k in range(240):                                                        # 1.5초마다 차로 수가 끊김
    got.append(run(t, 0.1, turn_d=d, pic=pic(d - 250.0), right_n=1 if k // 15 % 2 == 0 else None, v_ego=16.7))
    d -= 1.67
  assert sum(a != b for a, b in zip(got, got[1:])) == 0 and got[0] == 0.0


def test_new_turn_starts_fresh():
  t = TurnLane()
  run(t, 2.0, turn_d=80.0, pic=pic(80.0, avail=[0, 0, 0, R]))
  assert t.last == EARLY_M
  assert run(t, 0.1, left=True, turn_d=70.0, pic=None) is None
  run(t, 2.0, left=True, turn_d=70.0, pic=pic(70.0, avail=[L, 0, 0, 0]))
  assert run(t, 0.1, left=True, turn_d=600.0, pic=None, changing=True) is None


def test_keeps_decision_while_changing_lanes():
  t = TurnLane()
  run(t, 2.0, right_n=2)
  assert run(t, 1.0, right_n=1, changing=True) == EARLY_M


def _serv(mode, turn_d, lane_d, avail, info=2, hw=False):
  from openpilot.cereal import log
  from openpilot.selfdrive.carrot.carrot_serv import CarrotServ
  me = NS(k9TurnLaneMode=mode)

  class SM(dict):
    alive = {'modelV2': True, 'carrotNavi': True}
  md = NS(laneLines=[NS(y=[y]) for y in (-5.2, -1.7, 1.7, 5.2)], laneLineProbs=[.8, .9, .9, .8], roadEdges=[NS(y=[-9.0]), NS(y=[5.6])],
          roadEdgeStds=[.3, .3], meta=NS(laneChangeState=log.LaneChangeState.off))
  r = None
  for _ in range(4):
    lane = NS(visible=True, meta=NS(present=True, receivedMonoTimeNanos=int(time.monotonic() * 1e9)), count=4, distanceM=lane_d,
              turnInfo=MID[1], available=avail, etcInfo=[0] * 4)
    r = CarrotServ._k9_turn_lane(me, SM(modelV2=md, carrotNavi=NS(laneCurrent=lane), carState=NS(vEgo=15.0)), info, turn_d, hw)
  return r, me.k9_turn_lane_log


def test_connected_in_carrot_serv():
  assert _serv(2, 900, 400, MID[2]) == (0.0, "TLRWAIT1")
  assert _serv(2, 900, 400, MID[2], hw=True) == (None, "") and _serv(0, 900, 400, MID[2]) == (None, "")
  assert _serv(2, 900, 400, MID[2], info=4) == (None, "")
  assert "ERR" not in _serv(2, 480, 480, [0, 0, 0, R])[1]


def test_waiting_still_becomes_a_turn_near_the_corner():
  """기다리라는 판단(0)이어도 회전 지점 43m 안에서는 'turn right'로 바뀌어야 함(안 그러면 회전을 못 함)."""
  import re
  import openpilot.selfdrive.carrot.carrot_serv as cs
  src = open(cs.__file__, encoding="utf-8").read()
  assert re.search(r"start_turn_lane = max\(start_turn_lane, lane_start\) if lane_start > 0\.0 else min\(start_turn_lane, start_turn_dist\)", src)


def test_city_gap_and_camera_speed():
  from openpilot.selfdrive.carrot.carrot_serv import CarrotServ
  from openpilot.selfdrive.carrot.k9_exit_assist import CityGapMaker
  g, t = CityGapMaker(), None
  for _ in range(60):
    t = g.update(0.1, True, True, False, False, [(5.0, 0.0)], 50.0, 400.0)
  assert 40.0 <= t <= 45.0
  g = CityGapMaker()
  for _ in range(60):
    assert g.update(0.1, True, True, False, False, [(5.0, 0.0)], 50.0, 60.0) is None     # 회전 바로 앞에서는 안 함

  class SM(dict):
    alive = {'modelV2': True}
  me, low = NS(k9CamPoorMode=2), SM(modelV2=NS(meta=NS(desireLog="x |K9CAM:LOW")))
  f = CarrotServ._k9_cam_cap
  assert f(me, low, 100.0, 10.0) == 100.0 and f(me, low, 97.0, 12.0) == 96.0 and f(me, low, 90.0, 30.0) == 90.0
  assert f(me, SM(modelV2=NS(meta=NS(desireLog=""))), 90.0, 31.0) == 250
  assert f(me, low, 65.0, 40.0) == 65.0 and f(me, low, 60.0, 60.0) == 60.0
  assert f(NS(k9CamPoorMode=1), low, 100.0, 10.0) == 250
