"""K9 깜빡이 자동: 어느 쪽을 언제 요청하는지(desire_helper._k9_blinker_side)와 controlsd 전달."""
from types import SimpleNamespace as NS
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import (DesireHelper, LaneChangeState, LaneChangeDirection,
                                                              BLINKER_NONE, BLINKER_LEFT, BLINKER_RIGHT)
from openpilot.selfdrive.car.voice_indicator import set_k9_blinkers


def _dh(on=1):
  dh = DesireHelper.__new__(DesireHelper)
  dh.k9AutoBlinker = on
  dh._k9_bl_turn, dh._k9_bl_turned, dh._k9_bl_hold = BLINKER_NONE, False, 0.0
  dh.lane_change_state = LaneChangeState.off
  dh.lane_change_direction = LaneChangeDirection.none
  return dh


def _cs(v=15.0, angle=0.0, left=False, right=False, lat=True):
  return NS(vEgo=v, steeringAngleDeg=angle, leftBlinker=left, rightBlinker=right, latEnabled=lat)


def _cm(kind="none", dist=0.0):
  return NS(atcType=kind, xDistToTurn=dist)


def test_lane_change_in_progress():
  dh = _dh()
  dh.lane_change_state, dh.lane_change_direction = LaneChangeState.laneChangeStarting, LaneChangeDirection.left
  assert dh._k9_blinker_side(_cs(), _cm(), True) == BLINKER_LEFT
  dh.lane_change_state, dh.lane_change_direction = LaneChangeState.laneChangeFinishing, LaneChangeDirection.right
  assert dh._k9_blinker_side(_cs(), _cm(), True) == BLINKER_RIGHT
  assert dh._k9_blinker_side(_cs(right=True), _cm(), True) == BLINKER_RIGHT       # 같은 쪽 등(차가 켠 것 포함)은 그대로
  assert dh._k9_blinker_side(_cs(left=True), _cm(), True) == BLINKER_NONE         # 운전자가 반대쪽
  assert dh._k9_blinker_side(_cs(left=True, right=True), _cm(), True) == BLINKER_NONE   # 비상등
  dh.lane_change_state = LaneChangeState.preLaneChange                            # 대기 중(아직 안 움직임)에는 안 켬
  assert dh._k9_blinker_side(_cs(), _cm(), True) == BLINKER_NONE
  dh.lane_change_state = LaneChangeState.laneChangeStarting
  assert dh._k9_blinker_side(_cs(lat=False), _cm(), False) == BLINKER_NONE        # 핸들 보조 꺼짐
  assert dh._k9_blinker_side(_cs(), _cm(), False) == BLINKER_RIGHT                # 오토크루즈만 꺼짐(핸들 보조는 켜짐)
  assert _dh(0)._k9_blinker_side(_cs(), _cm("turn left", 10.0), True) == BLINKER_NONE   # 설정 끔


def test_turn_starts_near_and_holds_until_wheel_returns():
  dh = _dh()
  assert dh._k9_blinker_side(_cs(v=14.0), _cm("turn right", 200.0), True) == BLINKER_NONE   # 아직 멂
  assert dh._k9_blinker_side(_cs(v=14.0), _cm("turn right", 55.0), True) == BLINKER_RIGHT   # 4초 거리(56m) 안
  assert dh._k9_blinker_side(_cs(v=0.0), _cm("turn right", 30.0), True) == BLINKER_RIGHT    # 빨간불 정차(로그: 20~34m)
  out = [dh._k9_blinker_side(_cs(v=0.0), _cm("turn right prepare", 30.0), True) for _ in range(14)]
  assert out[-1] == BLINKER_NONE   # 준비 안내는 지시 아님 → 0.5초 뒤 끝
  dh = _dh()
  assert dh._k9_blinker_side(_cs(v=3.0), _cm("turn left", 20.0), True) == BLINKER_LEFT
  assert dh._k9_blinker_side(_cs(v=4.0, angle=120.0), _cm("turn left", -5.0), True) == BLINKER_LEFT
  # 내비가 먼저 다음 안내(직진·반대쪽 회전)로 넘어가도 핸들이 풀릴 때까지 유지
  assert dh._k9_blinker_side(_cs(v=5.0, angle=90.0), _cm("none", 300.0), True) == BLINKER_LEFT
  assert dh._k9_blinker_side(_cs(v=5.0, angle=60.0), _cm("turn right", 30.0), True) == BLINKER_LEFT
  assert dh._k9_blinker_side(_cs(v=6.0, angle=20.0), _cm("none", 300.0), True) == BLINKER_NONE
  assert dh._k9_blinker_side(_cs(v=6.0, angle=5.0), _cm("none", 300.0), True) == BLINKER_NONE
  # 회전 지점을 지난 뒤 핸들이 풀려 꺼졌으면, 안내가 아직 남아 있어도 다시 켜지 않음(로그 재생에서 깜빡임 발견)
  dh = _dh()
  assert dh._k9_blinker_side(_cs(v=3.0), _cm("turn right", 20.0), True) == BLINKER_RIGHT
  assert dh._k9_blinker_side(_cs(v=4.0, angle=-90.0), _cm("turn right", -5.0), True) == BLINKER_RIGHT
  assert dh._k9_blinker_side(_cs(v=5.0, angle=-20.0), _cm("turn right", -13.0), True) == BLINKER_NONE
  assert dh._k9_blinker_side(_cs(v=5.0, angle=-18.0), _cm("turn right", -13.0), True) == BLINKER_NONE
  # 돌지 않고 안내가 사라지면 0.5초 뒤 끔(거리 값이 한 번 튀는 것으로는 안 꺼짐)
  dh = _dh()
  assert dh._k9_blinker_side(_cs(), _cm("atc left", 30.0), True) == BLINKER_LEFT
  assert dh._k9_blinker_side(_cs(), _cm("atc left", 300.0), True) == BLINKER_LEFT
  assert dh._k9_blinker_side(_cs(), _cm("atc left", 30.0), True) == BLINKER_LEFT
  out = [dh._k9_blinker_side(_cs(), _cm("none", 0.0), True) for _ in range(14)]
  assert out[0] == BLINKER_LEFT and out[-1] == BLINKER_NONE
  # 경로 안내가 끊겼거나, 진욱님이 경로 지시를 물린 뒤에는 새로 켜지 않음
  dh = _dh()
  assert dh._k9_blinker_side(_cs(), _cm("turn left", 20.0), True, False) == BLINKER_NONE
  dh.atc_active = 2
  assert dh._k9_blinker_side(_cs(), _cm("turn left", 20.0), True, True) == BLINKER_NONE
  dh.atc_active, dh.blinker_ignore = 1, True
  assert dh._k9_blinker_side(_cs(), _cm("fork right", 50.0), True, True) == BLINKER_NONE
  # 핸들이 계속 꺾인 채 안내가 끝난 지 15초가 넘으면 끔(끝없이 켜 두지 않음)
  dh = _dh()
  dh._k9_blinker_side(_cs(angle=-100.0), _cm("turn right", 5.0), True)
  for _ in range(int(15.0 / DT_MDL) - 2):
    assert dh._k9_blinker_side(_cs(angle=-100.0), _cm("none", 0.0), True) == BLINKER_RIGHT
  for _ in range(4):
    dh._k9_blinker_side(_cs(angle=-100.0), _cm("none", 0.0), True)
  assert dh._k9_blinker_side(_cs(angle=-100.0), _cm("none", 0.0), True) == BLINKER_NONE
  # 운전자가 반대쪽을 켜면 안 켬
  dh = _dh()
  assert dh._k9_blinker_side(_cs(left=True), _cm("turn right", 20.0), True) == BLINKER_NONE
  # 회전 지점을 지나 직진해 버렸는데 안내가 남아 있으면 8초 뒤 끔(교차검증 12-22)
  dh = _dh()
  assert dh._k9_blinker_side(_cs(), _cm("turn left", 10.0), True) == BLINKER_LEFT
  out = [dh._k9_blinker_side(_cs(), _cm("turn left", -10.0), True) for _ in range(int(9.0 / DT_MDL))]
  assert out[int(7.0 / DT_MDL)] == BLINKER_LEFT and out[-1] == BLINKER_NONE


def test_fork_near_the_split_only():
  dh = _dh()
  assert dh._k9_blinker_side(_cs(v=27.8), _cm("fork right", 300.0), True) == BLINKER_NONE
  assert dh._k9_blinker_side(_cs(v=27.8), _cm("fork right", 110.0), True) == BLINKER_RIGHT
  assert dh._k9_blinker_side(_cs(v=27.8), _cm("fork right prepare", 110.0), True) == BLINKER_NONE
  assert dh._k9_blinker_side(_cs(v=27.8), _cm("fork left", 50.0), True) == BLINKER_LEFT
  assert dh._k9_blinker_side(_cs(v=27.8), _cm("fork left", -3.0), True) == BLINKER_NONE


def test_controlsd_uses_only_the_mark():
  cc = NS(leftBlinker=True, rightBlinker=True)
  set_k9_blinkers(cc, NS(desireLog="x |K9OT:1 |K9BL:R |K9XM:a"), True)
  assert (cc.leftBlinker, cc.rightBlinker) == (False, True)
  set_k9_blinkers(cc, NS(desireLog="x |K9BL:L"), True)
  assert (cc.leftBlinker, cc.rightBlinker) == (True, False)
  set_k9_blinkers(cc, NS(desireLog="x |K9BL:L"), False)        # 모델 신호가 끊기면 끔
  assert (cc.leftBlinker, cc.rightBlinker) == (False, False)
  cc = NS(leftBlinker=True, rightBlinker=False)                # 운전자 깜빡이로 대기 중인 상태(표시 없음)는 요청 아님
  set_k9_blinkers(cc, NS(desireLog="x"), True)
  assert (cc.leftBlinker, cc.rightBlinker) == (False, False)


# ---- 깜빡이만으로는 차로를 바꾸지 않음(K9BlinkerNoLaneChange): 차선변경 판단 전체를 돌려 확인 ----
def _fsm(nochange=1, blinker=None, on=(20, 200), torque=0.0, torque_on=(60, 70), atc="none", cmd_at=None, autobl=0, lamp=None, n=260, **side_kw):
  h = DesireHelper()
  h.k9ExitOnly = False      # 스스로 옮기는 원래 판단부 시험
  h._update_params_periodic = lambda: None
  h._process_sides = lambda *a: None
  h._check_desire_state = lambda *a: None
  h._k9_noo_observe = lambda *a: None
  h.laneChangeNeedTorque, h.laneChangeBsd = side_kw.pop("need_torque", 0), 0
  h.laneLineCheck = side_kw.pop("llc", 0)
  lane_exist = side_kw.pop("lane_exist", 40)
  h.k9BlinkerNoChange, h.k9AutoBlinker = nochange, autobl
  h.k9BlinkerChange = side_kw.pop("change", 0)
  hook = side_kw.pop("hook", None)
  starts, prev = [], LaneChangeState.off
  for i in range(n):
    for s in (h.left, h.right):
      s.lane_available = s.lane_change_available_geom = s.lane_change_available = True
      s.edge_available = s.side_object_detected = False
      s.dist_to_edge_far, s.bsd_hold_counter, s.lane_line_info_mod = 2.0, 0, 0
      s.lane_line_info_edge_detect = s.lane_change_available_released = s.lane_available_trigger = s.lane_appeared = False
      s.lane_exist_count.counter = lane_exist
      for k, val in side_kw.items():
        setattr(s, k, val(i) if callable(val) else val)
    h.k9_live_tracks = NS(points=[])
    lit = blinker is not None and on[0] <= i < on[1]
    lamp_l, lamp_r = lamp(i, h) if lamp else (lit and blinker == "left", lit and blinker == "right")
    push = torque if torque_on[0] <= i < torque_on[1] else 0.0
    cs = NS(canValid=True, leftBlinker=lamp_l, rightBlinker=lamp_r, vEgo=20.0, aEgo=0.0, trailerConnected=False, cruiseCancelState=False,
            steeringTorque=push, steeringPressed=push != 0.0, steeringAngleDeg=0.0, leftBlindspot=False, rightBlindspot=False,
            latEnabled=True, gearShifter='drive', steerFaultTemporary=False, steerFaultPermanent=False)
    idx = 1 if cmd_at is not None and i >= cmd_at else 0
    cm = NS(atcType=atc(i) if callable(atc) else atc, carrotCmdIndex=idx, carrotCmd="LANECHANGE" if idx else "", carrotArg="LEFT", xDistToTurn=300, nRoadLimitSpeed=30, xTurnInfo=0)
    if hook:
      hook(h)
    h.update(cs, NS(), True, 0.0, cm, NS(leadsLeft=[], leadsRight=[]))
    if h.lane_change_state == LaneChangeState.laneChangeStarting and prev != LaneChangeState.laneChangeStarting:
      starts.append(i)
    prev = h.lane_change_state
  return starts


def test_blinker_alone_no_longer_changes_lanes():
  assert _fsm(0, "left")                                   # 원래: 깜빡이만으로 옮김
  assert _fsm(1, "left") == [] and _fsm(1, "right") == []
  assert _fsm(1, "left", lane_line_info_edge_detect=True) == []
  assert _fsm(1, "left", lane_change_available_released=lambda i: i > 60) == []
  assert _fsm(1, "left", llc=2, lane_change_available_geom=False, lane_change_available=False) == []
  assert _fsm(1, "left", need_torque=1) == []
  assert len(_fsm(1, "left", torque=1.0)) == 1             # 깜빡이 + 그쪽으로 핸들
  assert len(_fsm(1, "right", torque=-1.0)) == 1
  assert _fsm(1, "left", torque=-1.0) == []                # 반대쪽으로 밀면 안 옮김


def test_same_side_blinker_does_not_change_automatic_moves():
  base = _fsm(1, None, cmd_at=60)
  assert len(base) == 1
  same = _fsm(1, "left", cmd_at=60)                        # 같은 쪽 깜빡이: 깜빡이 없을 때와 같은 때 시작(대기 상태가 미리 돼 있어 1주기 차이)
  assert len(same) == 1 and abs(same[0] - base[0]) <= 1
  assert _fsm(1, "right", cmd_at=60) == []                 # 반대쪽 깜빡이: 안 옮김
  a, b = _fsm(1, "right", atc="fork right", **_EXIT), _fsm(1, None, atc="fork right", **_EXIT)
  assert len(b) >= 1 and len(a) == len(b) and all(abs(x - y) <= 1 for x, y in zip(a, b))


def test_own_lamp_seen_as_blinker_cannot_chain_lane_changes():
  """차가 켠 등이 운전자 깜빡이처럼 보이더라도(가림이 실패한 최악의 경우) 깜빡이만으로는 다음 차로로 넘어가지 않음."""
  st = {"last": None}

  def lamp(i, h):
    if "K9BL:L" in h.desireLog:
      st["last"] = i
    return (st["last"] is not None and i - st["last"] <= 110), False
  assert len(_fsm(1, None, cmd_at=60, autobl=1, lamp=lamp, n=500)) == 1


# ---- 깜빡이 먼저 켜고 2초 본 뒤 옮김(추월·복귀·NOO·경로), 제한속도 80 도로 ----
def _ov(limit=100, prompt="slow:laneLeft", autobl=1, motorway=None, onc_t=0.0, navi_cat=None, navi_age=1.0):
  dh = DesireHelper()
  dh.k9ExitOnly = False
  dh.k9LeadAvoidMode, dh.k9OvertakeBusBlock, dh.k9AutoBlinker, dh.k9BlinkerNoChange = 4, 0, autobl, 1
  dh.k9Prompt, dh._k9_prompt_frames = prompt, int(8.0 / DT_MDL)
  dh._k9_onc_t = onc_t
  if navi_cat is not None:
    import time
    dh.k9_navi_lane = NS(meta=NS(present=True, receivedMonoTimeNanos=int((time.monotonic() - navi_age) * 1e9)),
                         roadCategoryValid=navi_cat >= 0, roadCategory=max(navi_cat, 0), visible=False)
  for s in (dh.left, dh.right):
    s.lane_line_info_raw, s.lane_available, s.lane_change_available = 0, True, True
    s.side_object_detected, s.bsd_hold_counter = False, 0
    s.lane_exist_count.counter = 100
  cs = NS(vEgo=25.0, steeringPressed=False, leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False,
          cruiseCancelState=False, steeringAngleDeg=0.0, latEnabled=True, canValid=True, vehicleNaviControlledAccessRoad=bool(motorway))
  cm = NS(nRoadLimitSpeed=limit, atcType="none", xDistToTurn=0.0, xTurnInfo=0)
  none = NS(status=False, dRel=0.0, vLead=0.0, vRel=0.0, modelProb=0.0)
  rs = NS(leadsLeft=[], leadsRight=[], leadOne=none, leadLeft=none, leadRight=none,
          radarErrors=NS(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False))
  return dh, cs, cm, rs


def _ov_run(dh, cs, cm, rs, n):
  out = []
  for _ in range(n):
    r = dh._k9_avoid_auto(cs, cm, rs, True)
    out.append((r, dh._k9_blinker_side(cs, cm, True)))
    if r:
      break
  return out


def test_blinker_first_then_overtake_after_two_seconds():
  dh, cs, cm, rs = _ov()
  out = _ov_run(dh, cs, cm, rs, 200)
  assert out[0] == (None, BLINKER_LEFT)                       # 바로 깜빡이부터
  assert out[-1][0] == 'laneLeft' and abs(len(out) * DT_MDL - 2.0) <= 0.1   # 2초 계속 안전하면 옮김
  # 중간에 사각지대에 차가 들어오면 깜빡이를 끄고(0.5초 안) 처음부터 다시 2초
  dh, cs, cm, rs = _ov()
  _ov_run(dh, cs, cm, rs, 30)
  cs.leftBlindspot = True
  out = _ov_run(dh, cs, cm, rs, 12)
  assert all(r is None for r, _ in out) and out[-1][1] == BLINKER_NONE
  cs.leftBlindspot = False
  out = _ov_run(dh, cs, cm, rs, 200)
  assert out[-1][0] == 'laneLeft' and len(out) * DT_MDL >= 1.9
  # 안전 조건이 자꾸 끊기면: 깜빡이는 이어서 6초까지만, 그 뒤 30초는 깜빡이도 추월도 안 함(깜빡이 없이 옮기지 않음)
  dh, cs, cm, rs = _ov()
  lit, moved = [], []
  for i in range(int(40.0 / DT_MDL)):
    cs.leftBlindspot = i % 30 == 29 and i < int(10.0 / DT_MDL)       # 1.5초마다 한 번 끊김(10초까지)
    moved.append(dh._k9_avoid_auto(cs, cm, rs, True))
    dh.k9Prompt, dh._k9_prompt_frames = "slow:laneLeft", int(8.0 / DT_MDL)
    lit.append(dh._k9_blinker_side(cs, cm, True) == BLINKER_LEFT)
  t0, t1 = int(7.0 / DT_MDL), int(35.0 / DT_MDL)
  assert sum(lit[:t0]) * DT_MDL <= 6.2 and not any(lit[t0:t1]) and not any(moved[:t1])
  assert any(moved[t1:])                                      # 30초 쉰 뒤에는 다시 깜빡이 2초 → 옮김
  # 알림이 없는 동안에도 쉬는 시간은 줄어듦(교차검증)
  dh, cs, cm, rs = _ov()
  dh._k9_bl_pre_block, dh._k9_prompt_frames = 30.0, 0
  for _ in range(int(31.0 / DT_MDL)):
    dh._k9_avoid_auto(cs, cm, rs, True)
  assert dh._k9_bl_pre_block == 0.0
  # 복귀도 2초, 정지 차량 회피는 1초
  dh, cs, cm, rs = _ov(prompt="return:laneRight")
  out = _ov_run(dh, cs, cm, rs, 200)
  assert out[0][1] == BLINKER_RIGHT and out[-1][0] == 'laneRight' and abs(len(out) * DT_MDL - 2.0) <= 0.1
  dh, cs, cm, rs = _ov(prompt="stopped:laneLeft")
  out = _ov_run(dh, cs, cm, rs, 200)
  assert out[-1][0] == 'laneLeft' and abs(len(out) * DT_MDL - 1.0) <= 0.1
  # 차가 미리 켠 깜빡이가 운전자 깜빡이로 보여도 시간을 줄이지 않음
  dh, cs, cm, rs = _ov()
  out = []
  for i in range(200):
    cs.leftBlinker = i > 3
    r = dh._k9_avoid_auto(cs, cm, rs, True)
    out.append(r)
    if r:
      break
  assert len(out) * DT_MDL >= 1.9
  # 깜빡이 자동이 꺼져 있으면 원래대로(미리 켜지 않고, 알림 5초 뒤 1초 확인)
  dh, cs, cm, rs = _ov(autobl=0)
  assert _ov_run(dh, cs, cm, rs, 60)[-1][0] is None           # 알림이 뜬 지 5초가 안 됨
  dh._k9_prompt_frames = int(2.0 / DT_MDL)                    # 알림 6초째
  out = _ov_run(dh, cs, cm, rs, 200)
  assert all(b == BLINKER_NONE for _, b in out) and out[-1][0] == 'laneLeft'


def test_roads_80_to_99_only_when_motorway():
  cases = ((100, None, None, 0.0, True),      # 고속도로(제한 100 이상)는 원래대로
           (80, None, None, 0.0, False),      # 도로 종류를 모름
           (80, None, True, 0.0, True),       # 차 내비: 자동차전용도로
           (80, 1, False, 0.0, True),         # 티맵: 도시고속도로
           (80, 0, False, 0.0, True),
           (80, 4, True, 0.0, False),         # 티맵이 일반도로라고 하면 차 내비보다 우선
           (80, -1, True, 0.0, True),         # 티맵 도로 종류 값이 없으면 차 내비
           (90, 1, None, 5.0, False),         # 마주 오는 차를 방금 봄
           (70, 1, True, 0.0, False))         # 80 미만은 안 함
  for limit, cat, mw, onc, ok in cases:
    for prompt, want in (("slow:laneLeft", 'laneLeft'), ("stopped:laneRight", 'laneRight')):
      dh, cs, cm, rs = _ov(limit=limit, prompt=prompt, motorway=mw, navi_cat=cat, onc_t=onc)
      out = _ov_run(dh, cs, cm, rs, 100)
      assert (out[-1][0] == want) is ok, (limit, cat, mw, onc, prompt)
      assert (out[0][1] != BLINKER_NONE) is ok                # 조건이 안 되면 깜빡이도 안 켬
  dh, cs, cm, rs = _ov(limit=80, navi_cat=1, navi_age=30.0)          # 30초 전에 받은 도로 종류는 안 믿음
  assert _ov_run(dh, cs, cm, rs, 100)[-1][0] is None
  dh, cs, cm, rs = _ov(limit=60, prompt="return:laneRight")           # 추월 뒤 오른쪽 복귀는 도로 종류와 상관없이
  assert _ov_run(dh, cs, cm, rs, 100)[-1][0] == 'laneRight'


# 오른쪽 출구 차로가 80번째 주기에 열림
_EXIT = dict(lane_line_info_raw=0, edge_available=True, dist_to_edge=lambda i: 2.0 if i < 80 else 3.6,
             lane_change_available_geom=lambda i: i >= 80, lane_change_available=lambda i: i >= 80, lane_available=lambda i: i >= 80,
             lane_available_trigger=lambda i: 80 <= i < 84, lane_appeared=lambda i: 80 <= i < 84, lane_exist=0)


def test_route_lane_change_signals_two_seconds_first():
  """경로 차로 변경(분기 오른쪽): 시작 조건이 맞은 뒤 깜빡이 2초 → 옮김. 깜빡이 자동이 꺼져 있으면 바로."""
  base = _fsm(1, None, atc="fork right", **_EXIT)
  late = _fsm(1, None, atc="fork right", autobl=1, **_EXIT)
  assert len(base) >= 1 and len(late) >= 1 and abs((late[0] - base[0]) * DT_MDL - 2.0) <= 0.15
  # 2초 사이에 옆에 차가 나타나면 옮기지 않음
  kw = dict(_EXIT, lane_change_available=lambda i: 80 <= i < base[0] + 10, side_object_detected=lambda i: i >= base[0] + 10)
  assert _fsm(1, None, atc="fork right", autobl=1, n=base[0] + 60, **kw) == []
  # 진욱님이 그쪽으로 핸들을 밀면 기다리지 않음
  push = _fsm(1, None, atc="fork right", autobl=1, torque=-1.0, torque_on=(base[0], base[0] + 10), **_EXIT)
  assert push and push[0] - base[0] <= 3


def test_route_wait_does_not_carry_over_or_skip_gates():
  """교차검증(12-22): 2초 세던 것이 다른 안내·다른 쪽으로 넘어가거나, 끊겼다가 이어지지 않음. 분기 직전에는 시작하지 않음."""
  base = _fsm(1, None, atc="fork right", **_EXIT)[0]
  # 1초 세다가 안내가 왼쪽 분기로 바뀜 → 왼쪽은 원래 운전자 확인이 필요하므로 시작하지 않음
  flip = lambda i: "fork right" if i < base + 20 else "fork left"   # noqa: E731
  assert _fsm(1, None, atc=flip, autobl=1, n=base + 200, **_EXIT) == []
  # 1.5초 세다가 안내가 5초 끊겼다 돌아옴 → 이어서 세지 않고, 시작 신호(차로 열림)가 다시 없으면 시작하지 않음
  gap = lambda i: "none" if base + 30 <= i < base + 130 else "fork right"   # noqa: E731
  again = _fsm(1, None, atc=gap, autobl=1, n=base + 150, **_EXIT)
  assert again == [] or again[0] >= base + 130 + 38


def test_blinker_first_only_when_the_lamp_is_really_sent():
  """교차검증(12-22): 주차 시험 전(또는 차가 등 표시를 안 한 경우)에는 깜빡이 자동을 꺼진 것으로 봄 → 깜빡이 없이 2초 만에 옮기지 않음."""
  class P:
    def __init__(self, **kw):
      self.kw = kw

    def get_int(self, k):
      return self.kw.get(k, 0)

    def __getattr__(self, n):
      return lambda *a, **k: 0
  for auto, park, nochange, want in ((1, 0, 1, (0, 1)), (1, 2, 0, (0, 0)), (1, 1, 0, (1, 1)), (2, 2, 0, (2, 1)), (2, 0, 0, (0, 0)), (0, 1, 1, (0, 1))):
    dh = DesireHelper()
    dh.k9ExitOnly = False
    dh.params = P(K9AutoBlinker=auto, K9BlinkerParkOk=park, K9BlinkerNoLaneChange=nochange)
    dh.frame = 0
    for name in ("params_count", "_params_frame", "param_read_counter"):
      if hasattr(dh, name):
        setattr(dh, name, 0)
    for _ in range(400):
      dh._update_params_periodic()
    assert (dh.k9AutoBlinker, dh.k9BlinkerNoChange) == want, (auto, park, nochange)


def test_side_cam_request_is_separate_from_blinker():
  dh = _dh(0)
  dh.k9SideCam = 1
  dh.lane_change_state, dh.lane_change_direction = LaneChangeState.laneChangeStarting, LaneChangeDirection.left
  assert dh._k9_blinker_side(_cs(), _cm(), True) == BLINKER_LEFT
  dh.k9SideCam = 0
  assert dh._k9_blinker_side(_cs(), _cm(), True) == BLINKER_NONE
  for prompt, want in (("return:laneRight", BLINKER_RIGHT), ("slow:laneLeft", BLINKER_LEFT), ("", BLINKER_NONE)):
    dh.k9Prompt, dh._k9_prompt_frames = prompt, 10
    assert dh._k9_cam_prompt_side(True) == want
    assert dh._k9_cam_prompt_side(False) == BLINKER_NONE
  cc = NS(leftBlinker=False, rightBlinker=False)
  set_k9_blinkers(cc, NS(desireLog="x |K9SC:R |K9XM:a"), True)
  assert (cc.leftBlinker, cc.rightBlinker) == (False, True)


def test_blinker_lane_change_is_back_as_an_option():
  """K9BlinkerLaneChange: 0이면 지금처럼 반응 없음, 1이면 깜빡이만으로 옛날과 같은 때 한 번 옮김."""
  old = _fsm(0, "left")
  assert _fsm(1, "left", change=0) == []
  assert _fsm(1, "left", change=1) == old and _fsm(1, "right", change=1) == _fsm(0, "right")
  assert len(_fsm(1, "left", change=1, on=(20, 900), n=900)) == 1               # 계속 켜 둬도 한 차로만
  assert _fsm(1, "left", change=1, lane_change_available=False, lane_change_available_geom=False) == []
  assert _fsm(1, "left", change=1, need_torque=1) == []

  def highway(h):                                                               # 12-25: 2면 추월을 하지 않는 도로에서만
    h._k9_lead_avoid = lambda *a: setattr(h, "_k9_road_ok", True)
  assert _fsm(1, "left", change=2) == old and _fsm(1, "right", change=2) == _fsm(0, "right")
  assert _fsm(1, "left", change=2, hook=highway) == [] and _fsm(1, "right", change=2, hook=highway) == []
  assert _fsm(1, "left", change=1, hook=highway) == old

  def waiting(h):                                                               # 추월을 기다리는 중: 추월 쪽 확인을 따름
    h._k9_lead_avoid = h._k9_avoid_auto = lambda *a: None
    h.k9Prompt, h._k9_prompt_frames = "slow:laneLeft", 50
  assert _fsm(1, "left", change=1, hook=waiting) == []

  def slow_lead(h):                                                             # 알림이 아직 없어도 느린 앞차가 있으면 추월로 봄
    h._k9_lead_avoid = lambda *a: setattr(h, "_k9_lever_wait", True)
  assert _fsm(1, "left", change=1, hook=slow_lead) == []

  def gave_up(h):                                                               # 합류를 포기해도 그 깜빡이로는 그냥 옮기지 않음
    h._k9_merge_lamp = h._k9_merge_lamp or h.left.lane_exist_count.counter > 0
  assert _fsm(1, "left", change=1, hook=gave_up) == []


def test_blinker_lane_change_param():
  class P:
    def __init__(self, **kw):
      self.kw = kw

    def get_int(self, k):
      return self.kw.get(k, 0)

    def __getattr__(self, n):
      return lambda *a, **k: 0
  for kw, want in ((dict(), 0), (dict(K9BlinkerLaneChange=2), 2), (dict(K9BlinkerLaneChange=1), 1), (dict(K9BlinkerLaneChange=1, K9OvertakeLever=1), 1),
                   (dict(K9BlinkerLaneChange=1, K9AutoBlinker=2, K9BlinkerParkOk=2), 0)):
    dh = DesireHelper()
    dh.k9ExitOnly = False
    dh.params, dh.frame = P(**kw), 0
    dh._update_params_periodic()
    assert dh.k9BlinkerChange == want, kw


# ---- 12-25 진욱님 "오른쪽 분기는 그냥 자동으로, 왼쪽 분기는 내가 깜빡이 넣으면 차선 변경" ----
def _road(late=0, noo=2, llc=0):
  def hook(h):
    h.k9NooMode, h._k9_road_ok, h.k9ForkLateCut, h.laneLineCheck = noo, True, late, llc
  return hook


def test_left_fork_waits_for_my_blinker():
  auto = dict(lane_line_info_edge_detect=True, lane_change_available_released=True, lane_available_trigger=True, lane_line_info_raw=0)
  for atc in ("fork left", "fork left prepare"):
    assert _fsm(1, None, atc=atc, hook=_road(), **auto) == []                                   # 스스로는 안 옮김
    assert _fsm(1, None, atc=atc, hook=_road(), torque=1.0, **auto) == []                       # 밀기만 해도 안 옮김
    got = _fsm(1, "left", atc=atc, change=2, hook=_road(), n=400, on=(20, 400), **auto)
    assert len(got) == 1 and got[0] <= 25, (atc, got)                                           # 고속도로에서 깜빡이만으로 바로, 한 번에 한 차로
    assert _fsm(1, "right", atc=atc, change=2, hook=_road(), **auto) == []


def test_left_fork_blinker_keeps_every_safety_check():
  run = lambda **kw: _fsm(1, "left", atc="fork left", change=2, **{"hook": _road(), **kw})   # noqa: E731
  assert run()
  assert run(bsd_hold_counter=5) == []                                                          # 사각지대
  assert run(lane_change_available=False, side_object_detected=True) == []                      # 옆 차
  assert run(hook=_road(llc=2), lane_change_available_geom=False, lane_change_available=False) == []   # 실선
  assert run(hook=_road(late=160)) == []                                                        # 분기점 바로 앞(300m < 16초)
  assert _fsm(1, "left", atc="none", change=2, hook=_road()) == []                              # 분기가 아니면 고속도로 깜빡이는 전처럼 추월 쪽에서


def test_right_fork_still_moves_by_itself():
  base = _fsm(1, None, atc="fork right", **_EXIT)
  assert base and _fsm(1, None, atc="fork right", hook=lambda h: setattr(h, "k9NooMode", 2), **_EXIT) == base


def test_keep_lane_blocks_only_the_forks_own_automatic_move():
  """교차검증 12-25: '그대로 가기'가 합류·원격 요청(왼쪽)이나 진욱님 깜빡이까지 막지 않음."""
  def hook(h):
    h.k9NooMode, h.k9NooNavi = 2, 1
    h._k9_lane_hold = lambda left, dist: "STAY"
  assert _fsm(1, None, atc="fork right", hook=hook, **_EXIT) == []
  assert _fsm(1, "right", atc="fork right", hook=hook, **_EXIT)
  assert _fsm(1, None, atc="fork right", cmd_at=60, hook=hook)            # 왼쪽 원격 요청


def test_each_new_blinker_moves_one_more_lane_at_left_fork():
  """교차검증 12-25: 'fork left' 단계에서 두 번째 깜빡이가 안 먹던 것."""
  lamp = lambda i, h: ((20 <= i < 120) or (200 <= i < 300), False)   # noqa: E731
  for atc in ("fork left", "fork left prepare", lambda i: "fork left prepare" if i < 60 else "fork left"):
    got = _fsm(1, None, atc=atc, change=2, hook=_road(), n=400, lamp=lamp)
    assert len(got) == 2 and 20 <= got[0] <= 25 and 200 <= got[1] <= 206, got
