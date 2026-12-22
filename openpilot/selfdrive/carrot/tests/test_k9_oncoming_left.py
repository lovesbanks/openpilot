"""K9(12-22): 바로 왼쪽이 마주 오는 차로면 깜빡이·자동으로 왼쪽 차선변경을 시작하지 않음."""
from types import SimpleNamespace as N

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper

S = log.LaneChangeState


def passing(i, y=5.2, v=-9.0, d0=40.0, tid=7):
  """앞에서 다가와 옆으로 지나가는 차(000001fd-8과 비슷한 값). 0.05초에 약 0.9m 가까워짐."""
  d = d0 - 0.95 * i
  return [N(trackId=tid, dRel=d, yRel=y, vLead=v)] if d > 0 else []


def _run(car=passing, on=(45, 105), torque=0.0, same=None, atc="none", blinker="left", dashed=lambda i: True, n=320, cancel_push=None):
  """돌려주는 값: 차선변경이 시작된 주기 목록, 막음 기록이 있었는지."""
  h = DesireHelper()
  h._update_params_periodic = lambda: None
  h._process_sides = lambda *a: None
  h._check_desire_state = lambda *a: None
  h._k9_noo_observe = lambda *a: None
  h.laneChangeNeedTorque = h.laneChangeBsd = h.laneLineCheck = 0
  starts, blocked, prev = [], False, S.off
  for i in range(n):
    for s in (h.left, h.right):
      s.lane_available = True
      s.lane_change_available_geom = s.lane_change_available = dashed(i)
      s.edge_available = s.side_object_detected = False
      s.dist_to_edge_far, s.bsd_hold_counter, s.lane_line_info_mod = 2.0, 0, 0 if dashed(i) else 1
      s.lane_line_info_edge_detect = s.lane_change_available_released = s.lane_available_trigger = s.lane_appeared = False
      s.lane_exist_count.counter = 40
    h.k9_live_tracks = N(points=car(i))
    lit = on[0] <= i < on[1]
    push = cancel_push if cancel_push is not None and starts and i < starts[0] + 20 else (torque if lit else 0.0)
    cs = N(canValid=True, leftBlinker=lit and blinker == "left", rightBlinker=lit and blinker == "right", vEgo=10.0, aEgo=0.0,
           trailerConnected=False, cruiseCancelState=False, steeringTorque=push, steeringPressed=push != 0.0,
           steeringAngleDeg=0.0, leftBlindspot=False, rightBlindspot=False)
    cm = N(atcType=atc, carrotCmdIndex=0, carrotCmd="", carrotArg="", xDistToTurn=80, nRoadLimitSpeed=30)
    h.update(cs, N(), True, 0.5, cm, N(leadsLeft=same(i) if same else [], leadsRight=[]))
    if h.lane_change_state == S.laneChangeStarting and prev != S.laneChangeStarting:
      starts.append(i)
    prev = h.lane_change_state
    blocked |= "K9ONC:L" in h.desireLog
  return starts, blocked


def same_dir(a, b, d=10.0):
  return lambda i: [N(dRel=d, yRel=3.3, vLead=10.0)] if a <= i < b else []


def test_left_blinker_does_not_cross_into_oncoming_lane():
  assert _run() == ([], True)


def test_held_blinker_never_starts_late():
  assert _run(on=(45, 320)) == ([], True)                                   # 10초 넘게 켜 둠(점선으로 읽힘)
  assert _run(on=(45, 320), dashed=lambda i: 290 <= i < 293)[0] == []       # 기억이 끝난 뒤 잠깐 점선으로 읽힘
  assert _run(on=(45, 60))[0] == []
  # 깜빡이를 껐다가 기억이 끝난 뒤 다시 켜면 원래대로
  h = _run(on=(260, 300))[0]
  assert h and h[0] >= 260


def test_memory_clears_only_on_steady_same_direction_traffic():
  assert _run(same=same_dir(46, 47))[0] == []             # 한 순간 보인 것은 무시
  assert _run(same=same_dir(46, 80, d=100.0))[0] == []    # 멀리 있는 차도 무시
  assert _run(same=same_dir(46, 80))[0]                   # 0.5초 이어지면 같은 방향 차로


@pytest.mark.parametrize("kw", [
  dict(car=lambda i: []),                                                    # 마주 오는 차 없음: 원래대로
  dict(blinker="right"),                                                     # 오른쪽은 상관없음
  dict(torque=1.0),                                                          # 왼쪽으로 직접 밀면 시작
  dict(car=lambda i: passing(i, y=8.0)),                                     # 한 차로 건너 반대 차로
  dict(car=lambda i: passing(i, v=-0.5)),                                    # 서 있는 물체
  dict(car=lambda i: passing(i, d0=7.0) if i < 7 else []),                   # 차 바로 옆에서 생긴 헛것
  dict(car=lambda i: [N(trackId=i, dRel=12.0, yRel=4.0, vLead=-9.0)]),       # 번호가 계속 바뀌는 잡음
])
def test_normal_changes_still_start(kw):
  assert _run(**kw)[0]


def test_bad_radar_data_is_ignored():
  assert _run(car=lambda i: [N(trackId=1, dRel=float("nan"), yRel=3.0, vLead=-9.0), N()])[0]
