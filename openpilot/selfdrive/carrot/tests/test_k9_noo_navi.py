"""K9(12-21) NOO 티맵 차로 그림 사용 + 버스전용차로(추정)로 추월 안 함."""
from types import SimpleNamespace as N

from openpilot.selfdrive.carrot.k9_noo import NooObserver, navi_exit_state, NAVI_IN_HOLD_S
from openpilot.selfdrive.carrot.tests.test_k9_noo import run
from openpilot.selfdrive.controls.lib.desire_helper import k9_navi_side_bus


def lane(cur, turn, avail, etc=None, dist=600, visible=True):
  return N(visible=visible, count=len(turn), currentLane=cur, turnInfo=turn, available=avail,
           etcInfo=etc or [0] * len(turn), distanceM=dist)


EXIT6 = ([8, 8, 8, 8, 16, 16], [0, 0, 0, 0, 16, 16])   # 로그 000001ef-82: 6차로 중 5·6차로가 출구


def test_state_from_real_layout():
  assert navi_exit_state(lane(3, *EXIT6), False, 1173) == "GO"     # 3차로: 오른쪽으로 가야 함
  assert navi_exit_state(lane(5, *EXIT6), False, 1173) == "IN"     # 5차로: 이미 출구 차로
  assert navi_exit_state(lane(3, *EXIT6), True, 1173) == "AWAY"    # 왼쪽 분기라면 반대
  assert navi_exit_state(lane(6, [8, 16], [0, 0], dist=100), False, 500) == ""   # 경로 차로 없음 → 원래 규칙


def test_state_ignored_when_far_or_missing():
  assert navi_exit_state(lane(3, *EXIT6, dist=1500), False, 1000) == ""    # 안내 지점이 분기보다 100m 넘게 뒤
  assert navi_exit_state(None, False, 1000) == ""
  assert navi_exit_state(lane(3, *EXIT6, visible=False), False, 1000) == ""
  assert navi_exit_state(lane(2, [8, 8], [0, 0]), False, 500) == ""
  assert navi_exit_state(lane(2, [8, 16], [0, 16]), False, 500) == "IN"
  assert navi_exit_state(lane(2, [8, 8], [8, 0]), False, 500) == "EDGE"    # 오른쪽 끝인데 경로 차로 아님


def test_go_replaces_noline_and_away_blocks():
  o = NooObserver()
  assert run(o, lane_seen_frames=3).endswith(":NOLINE")
  assert ":OK" in run(o, lane_seen_frames=3, navi="GO")
  o = NooObserver()
  assert ":TAWAY" in run(o, navi="AWAY")
  assert ":TEDGE" in run(o, navi="EDGE")


def test_in_needs_go_first_and_hold():
  o = NooObserver()
  r = [run(o, navi="IN") for _ in range(int((NAVI_IN_HOLD_S + 1) / 0.05))]
  assert not any(":TIN" in x for x in r)          # GO 없이 IN만: 차로 번호를 못 믿어 원래 규칙
  o = NooObserver()
  run(o, navi="GO")
  r = [run(o, navi="IN") for _ in range(int((NAVI_IN_HOLD_S + 0.5) / 0.05))]
  assert ":TIN" in r[-1] and not any(":START" in x for x in r[-5:])


def test_bus_side():
  ln = lane(2, [8, 8, 8], [8, 8, 8], [0x40, 0, 0])
  assert k9_navi_side_bus(ln, True) and not k9_navi_side_bus(ln, False)
  assert not k9_navi_side_bus(None, True)
  assert not k9_navi_side_bus(lane(1, [8, 8], [8, 8], [0x40, 0]), True)   # 왼쪽에 차로 없음
