"""K9: 당근 파생 포크에서 가져온 판단 논리 시험 (ryujmin97 339차 회전 완료, kan-sky 분기 재시도·넓은 갓길)."""
from types import SimpleNamespace as NS
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_RIGHT, BLINKER_NONE, LaneChangeState


def _dh():
  dh = DesireHelper.__new__(DesireHelper)
  dh.turn_blinker = BLINKER_NONE
  dh.turn_angle_reached = False
  dh.turn_done = False
  dh.turn_done_dist = 0.0
  return dh


def test_turn_done_after_wheel_returns():
  dh = _dh()
  dh.turn_blinker = BLINKER_RIGHT
  for ang in (-10, -60, -120, -60, -30):       # 오른쪽 회전(핸들 -)
    dh._update_turn_done(NS(steeringAngleDeg=ang, vEgo=4.0), BLINKER_RIGHT)
    assert not dh.turn_done
  dh._update_turn_done(NS(steeringAngleDeg=-10, vEgo=4.0), BLINKER_RIGHT)
  assert dh.turn_done                           # 45도 넘었다가 20도 아래로 → 회전 끝
  dh._update_turn_done(NS(steeringAngleDeg=-10, vEgo=4.0), BLINKER_NONE)
  assert not dh.turn_done and dh.turn_blinker == BLINKER_NONE   # 깜빡이 꺼지면 초기화


def test_turn_not_done_when_stopped_or_not_reached():
  dh = _dh()
  dh.turn_blinker = BLINKER_LEFT
  dh._update_turn_done(NS(steeringAngleDeg=30, vEgo=4.0), BLINKER_LEFT)
  dh._update_turn_done(NS(steeringAngleDeg=5, vEgo=4.0), BLINKER_LEFT)
  assert not dh.turn_done                       # 45도에 못 미친 것은 회전으로 안 봄
  dh._update_turn_done(NS(steeringAngleDeg=80, vEgo=1.0), BLINKER_LEFT)
  dh._update_turn_done(NS(steeringAngleDeg=5, vEgo=1.0), BLINKER_LEFT)
  assert not dh.turn_done                       # 거의 멈춘 상태(2m/s 이하)에서는 판정 안 함


def _side(lane_cnt, geom, edge):
  return NS(lane_exist_count=NS(counter=lane_cnt), lane_change_available_geom=geom, dist_to_edge=edge)


def test_wide_shoulder_is_last_lane():
  assert DesireHelper._is_last_lane(_side(0, False, 5.0))
  assert DesireHelper._is_last_lane(_side(0, True, 2.5))       # 넓은 갓길(3.3m 미만) → 끝 차로
  assert not DesireHelper._is_last_lane(_side(0, True, 3.6))   # 한 차로 넘게 남으면 끝 아님
  assert not DesireHelper._is_last_lane(_side(5, False, 1.0))  # 옆 차선선 보이면 끝 아님


def test_fork_done_holds_until_type_changes():
  dh = DesireHelper.__new__(DesireHelper)
  dh.atc_type = "fork right"
  dh.next_lane_change = True
  dh.lane_change_state = LaneChangeState.preLaneChange
  dh._finish_atc_lane_change()
  assert dh.atc_done_type == "fork right" and dh.lane_change_state == LaneChangeState.off and not dh.next_lane_change


def test_turn_done_released_for_next_turn_same_side():
  dh = _dh()
  dh.turn_blinker = BLINKER_RIGHT
  cm = NS(xDistToTurn=10)
  for ang in (-80, -10):
    dh._update_turn_done(NS(steeringAngleDeg=ang, vEgo=4.0), BLINKER_RIGHT, cm)
  assert dh.turn_done
  dh._update_turn_done(NS(steeringAngleDeg=0, vEgo=5.0), BLINKER_RIGHT, NS(xDistToTurn=120))
  assert not dh.turn_done                       # 같은 쪽 다음 회전이 다가오면 다시 회전 가능
