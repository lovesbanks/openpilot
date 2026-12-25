"""K9(12-25) 티맵 차로 그림 + 카메라로 센 차로: 먼저 빠지는 차로로 안 가기, 갈 수 있는 차로면 그대로 가기. 값은 로그 00000206."""
from types import SimpleNamespace as NS
from openpilot.selfdrive.carrot.k9_noo import CamLane, NooObserver, lane_hold


def pic(avail, at, turn=None, etc=(), visible=True, cur=1):
  return NS(visible=visible, count=len(avail), currentLane=cur, available=list(avail), turnInfo=list(turn or [a or 0x10 for a in avail]),
            etcInfo=list(etc), distanceM=at)


def test_early_exit_lane_is_not_entered():
  p = pic([8, 8, 0], 440)                                   # 31:29 1·2차로 직진, 3차로는 먼저 빠짐. 분기는 1472m
  assert lane_hold(p, 2, False, 1472) == "KEEP"
  assert lane_hold(pic([0, 0, 0x10, 0], 553), 2, False, 548) == ""     # 32:12 그다음 그림: 3차로가 출구 → 옮김
  assert lane_hold(pic([0, 0, 0x10, 0], 463), 3, False, 440) == "KEEP"


def test_lane_that_goes_there_is_kept():
  every = pic([8] * 5, 527, etc=[0x80] * 4 + [2])
  assert [lane_hold(every, c, True, 1600) for c in (1, 2, 3, 4)] == ["KEEP", "STAY", "STAY", "STAY"]   # 12-25: 추천 차로 안이면 그대로
  assert [lane_hold(pic([8, 8, 8], 500), c, True, 1600) for c in (2, 3)] == ["STAY", "STAY"]   # 가운데로 몰지 않음(진욱님 16:20)
  assert [lane_hold(pic([8, 8, 8], 500), c, False, 1600) for c in (1, 2)] == ["STAY", "STAY"]
  assert lane_hold(pic([4, 4, 0, 0], 1400), 2, True, 1400) == "STAY"   # 분기 그림: 1·2차로가 왼쪽 → 2차로에 머묾
  assert lane_hold(pic([4, 4, 0, 0], 1400), 3, True, 1400) == ""
  assert lane_hold(pic([8] * 5, 500), 4, True, 1600) == ""              # 분기 그림이 아직 없고 끝에서 멀면 미리 옮김
  assert lane_hold(pic([8] * 3, 500), 3, True, 1400) == ""
  assert lane_hold(pic([0, 0, 16, 16], 500, cur=3), 3, False, 520) == "STAY"


def test_near_fork_without_fork_picture_does_not_stop_in_the_middle():
  assert lane_hold(pic([8] * 4, 100), 2, True, 800) == ""
  assert lane_hold(pic([8, 8, 8, 8, 0], 700, etc=[0x80, 0x80, 0, 0, 2]), 3, True, 800) == ""    # 추천 1·2차로
  assert lane_hold(pic([8, 8, 8, 8, 0], 700, etc=[0x80, 0x80, 0, 0, 2]), 2, True, 800) == "STAY"


def test_unknown_or_broken_data_never_blocks():
  p = pic([8, 8, 0], 440)
  assert lane_hold(None, 2, False, 1000) == lane_hold(p, 4, False, 1000) == ""
  assert lane_hold(p, 0, False, 1600) == "UNK" and lane_hold(p, 0, False, 1400) == ""   # 12-25: 지금 차로를 모르면 1.5km까지만 기다림
  assert lane_hold(pic([0, 0, 0x10], 440), 0, False, 1000) == ""                      # 갈 수 있는 차로가 하나뿐이면 막지 않음
  assert lane_hold(pic([8, 8, 0], 1700), 2, False, 1472) == ""         # 분기보다 한참 뒤의 그림
  assert lane_hold(pic([0, 0, 0], 100), 2, False, 1000) == lane_hold(pic([8, 8], 1, visible=False), 2, False, 900) == ""
  assert lane_hold(NS(visible=True), 2, False, 1000) == ""


def test_camera_lane_count():
  c = CamLane()
  def run(y, std, n, moving=False):
    for _ in range(n):
      c.update(.05, y, std, moving)
    return c.lane
  assert run(5.6, .3, 10) == 0 and run(5.6, .3, 15) == 2
  assert run(9.0, 2.5, 40) == 2 and run(9.0, 2.5, 30) == 0             # 못 세면 3초까지만 유지
  assert run(2.5, .2, 25) == 1 and run(2.5, .2, 1, moving=True) == 0
  assert run(8.0, .9, 25) == 3 and run(5.6, .3, 25) == 2
  assert run(float('nan'), .3, 70) == 0


def test_hold_stops_noo_and_empty_hold_changes_nothing():
  def go(hold):
    n = NooObserver()
    for i in range(60):
      n.update(.05, "fork right prepare", 1472 - i, True, True, False, False, False, 0, 100, True, False, 0, False, True, False, hold=hold)
      if n.start:
        return n.log
    return n.log
  assert ":START" in go("") and ":TKEEP" in go("KEEP") and ":TSTAY" in go("STAY")


def test_overtake_leaves_route_lanes_only_when_allowed():
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
  dh = DesireHelper()
  dh.k9NooMode, dh.k9NooNavi, dh.k9_navi_lane, dh.k9_cam_lane.lane = 2, 1, pic([0, 16, 16], 500), 2
  keep = lambda t, d, left=True: dh._k9_exit_keep(NS(atcType=t, xDistToTurn=d), left)
  assert keep("fork right prepare", 1500) and not keep("fork right prepare", 1500, left=False)
  assert not keep("fork right canceled", 1500) and not keep("fork right prepare", 15000)


def test_stay_in_my_lane_when_it_already_goes_there():
  """12-25 진욱님, 로그 00000207 1677초: 분기에서 1·2차로 다 되는데 2차로에서 1차로로 옮겨 감. 3차로면 한 차로만."""
  p = pic([4, 4, 0], 800)
  assert [lane_hold(p, c, True, 804) for c in (1, 2, 3)] == ["KEEP", "STAY", ""]
  q = pic([4, 4, 4, 0], 800)
  assert [lane_hold(q, c, True, 804) for c in (2, 3, 4)] == ["STAY", "STAY", ""]


def test_lane_is_remembered_until_i_change_lanes():
  c = CamLane()
  for _ in range(30):
    c.update(.05, 5.4, .3)
  for _ in range(int(10 / .05)):
    c.update(.05, 4.5, .3)                                               # 1·2차로 사이 애매한 값
  assert c.lane == 0 and c.known() == 2
  for _ in range(int(25 / .05)):
    c.update(.05, 4.5, .3)
  assert c.known() == 0                                                  # 30초 넘으면 잊음
  for _ in range(30):
    c.update(.05, 5.4, .3)
  c.update(.05, 5.4, .3, True)
  assert c.known() == 0                                                  # 옮기기 시작하면 바로 잊음


def test_stay_survives_short_picture_gap():
  """로그 00000207 1990초: 그림이 1초 비는 사이 2 → 3차로로 옮김(2·3차로 다 분기로 감)."""
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
  dh = DesireHelper()
  dh.k9_navi_lane, dh.k9_cam_lane.lane = pic([0, 16, 16], 140), 2
  assert dh._k9_lane_hold(False, 138.0) == "STAY"
  dh.k9_navi_lane = None
  assert dh._k9_lane_hold(False, 112.0) == "STAY"
  assert dh._k9_lane_hold(True, 112.0) == ""                    # 다른 쪽 분기
  assert dh._k9_lane_hold(False, 5.0) == ""                     # 120m 넘게 지나면 잊음
  assert dh._k9_lane_hold(False, 900.0) == ""                   # 다음 분기
  dh.k9_cam_lane.lane = 1
  assert dh._k9_lane_hold(False, 112.0) == ""                   # 차로가 바뀜


def test_doubtful_lane_does_not_hold_near_the_fork():
  """교차검증(12-25): 4차로를 3차로로 잘못 세면 출구를 놓칠 수 있음. 700m 안에서는 티맵도 갈 수 있는 차로라고 해야 그대로 감."""
  p = pic([4, 4, 4, 0, 0], 600, cur=4)
  assert lane_hold(pic([4, 4, 4, 0, 0], 1640, cur=4), 3, True, 1640, 3) == "STAY"   # 멀면 그대로(로그 00000207 2341초, 영상으로 3차로 확인)
  assert lane_hold(p, 3, True, 600, 3) == ""
  assert lane_hold(pic([4, 4, 4, 0, 0], 600, cur=3), 3, True, 600, 3) == "STAY"
  assert lane_hold(pic([4, 4, 0], 600, cur=3), 2, True, 600, 2) == "STAY"      # 카메라가 지금 2차로로 셈
  assert lane_hold(pic([4, 4, 0], 600, cur=3), 2, True, 600, 0) == ""          # 기억만 있고 티맵은 다른 차로
  assert lane_hold(pic([4, 4, 0], 100, etc=[0x80, 0x80, 0], cur=2), 2, True, 650, 2) == ""   # 다른 갈림길 그림


def test_memory_is_dropped_when_road_widens():
  c = CamLane()
  for _ in range(30):
    c.update(.05, 2.5, .3)
  for _ in range(int(7 / .05)):
    c.update(.05, 9.0, 3.6)
  assert c.lane == 0 and c.known() == 0


def test_stay_memory_expires(monkeypatch):
  from openpilot.selfdrive.controls.lib import desire_helper as m
  now = [100.0]
  monkeypatch.setattr(m.time, "monotonic", lambda: now[0])
  dh = m.DesireHelper()
  dh.k9_navi_lane, dh.k9_cam_lane.lane = pic([0, 16, 16], 140), 2
  assert dh._k9_lane_hold(False, 138.0) == "STAY"
  dh.k9_navi_lane = None
  now[0] += 3.0
  assert dh._k9_lane_hold(False, 130.0) == "STAY"
  now[0] += 2.0
  assert dh._k9_lane_hold(False, 129.0) == ""


def test_stale_picture_distance_does_not_drop_the_hold():
  p = pic([0, 16, 16], 402, cur=2)                                       # 교차검증 12-25: 그림 거리가 늦게 바뀜
  assert [lane_hold(p, 2, False, d) for d in (303, 301, 230)] == ["STAY"] * 3
  assert lane_hold(p, 2, False, 210) == ""


def test_recent_lane_is_trusted_near_the_fork():
  c = CamLane()
  for _ in range(30):
    c.update(.05, 6.0, .3)
  for _ in range(int(14 / .05)):
    c.update(.05, 7.05, .5)                                              # 2·3차로 사이
  assert c.lane == 0 and c.sure() == 2
  for _ in range(int(6 / .05)):
    c.update(.05, 7.05, .5)
  assert c.sure() == 0 and c.known() == 2


def test_just_opened_right_lane_is_watched_first():
  """12-25 로그 00000208: 939초(열린 지 3초), 1499초(곧 없어지는 합류 차로)."""
  from openpilot.selfdrive.carrot.k9_noo import NewLane
  n, v = NewLane(), 50 / 3.6
  run = lambda w, sec, prob=.9, std=.4, mv=False: [n.update(.05, 1.5, 1.5 + w, prob, std, mv) for _ in range(int(sec / .05))]   # noqa: E731
  run(3.7, 2)
  assert not n.wait(600, v)                     # 늘 있던 차로: 기다리지 않음
  run(0.6, 2)
  run(3.7, 20)
  assert n.wait(500, v) and not n.wait(340, v)  # 막 열림: 멀면 기다리고, 350m 안이면 바로
  assert not n.wait(500, 80 / 3.6)              # 빠른 길은 예전 그대로
  assert not n.wait(450, 69 / 3.6)              # 25초 거리 안이면 바로
  run(3.7, 21)
  assert not n.wait(500, v)
  run(0.6, .5)
  assert not n.wait(500, v)                     # 잠깐 튄 값은 무시
  run(0.6, 1)
  run(float('nan'), 2)
  assert n.wait(500, v)
  run(3.7, .1, mv=True)
  assert not n.wait(500, v)                     # 차로를 옮기면 처음부터


def test_new_right_lane_hold_reaches_the_helper():
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
  dh = DesireHelper()
  dh.k9_new_right.open_t, dh._k9_v = 3.0, 14.0
  dh.k9_navi_lane, dh.k9_cam_lane.lane = pic([0, 0, 16], 500, cur=2), 2
  assert dh._k9_lane_hold(False, 500.0) == "NEW" and dh._k9_lane_hold(False, 300.0) == ""
  assert dh._k9_lane_hold(True, 500.0) != "NEW"
  dh._k9_learned_here = 577.0                   # 전에 옮긴 곳은 기다리지 않음
  assert dh._k9_lane_hold(False, 500.0) == ""


def test_push_away_from_a_close_car_is_not_a_request():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.carrot.k9_noo import car_beside
  assert car_beside([NS(dRel=4.0, yRel=2.6)])
  assert not car_beside([NS(dRel=4.0, yRel=3.6), NS(dRel=60.0, yRel=2.6)]) and not car_beside([])
