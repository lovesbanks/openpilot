"""K9 합류 차 비켜 주기·카메라 흐림 알림(12-24): 판단부와 desire_helper 전체 흐름."""
from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.desire_lib.k9_merge_yield import CamPoor, MergeYield

DT = 0.05
POS = (35.0, 126.0, 0.0)
CAR = [(7, 50.0, 22.0)]
A = dict(road_ok=True, v_ego=25.0, pos=POS, lc="off", right_p=0.05, right_w=3.5, right_gap=2.0, right_std=0.2, objs=[], own_ids=[], quiet=False,
         left_ok=True, right_ok=True, crossed_left=False)


def run(m, sec, **kw):
  a, r = {**A, **kw}, []
  for _ in range(round(sec / DT)):
    g = m.update(DT, **a)
    if g:
      r.append(g)
  return r


def opened(objs=CAR, **kw):
  m = MergeYield()
  run(m, 4.0, **kw)
  return m, run(m, 5.0, right_p=0.7, right_gap=5.5, objs=objs, **kw)


def test_moves_only_for_a_merging_car():
  m, r = opened()
  assert r == ["laneLeft"] and m.state in ("MOVE", "") and len(m.p) == 1 and m.dirty
  assert opened(objs=[])[1] == [] and opened(objs=[])[0].p == []              # 차로만 생기고 차가 없음(나가는 길·주차대)
  assert opened(objs=[(7, 50.0, 40.0)])[1] == []                              # 훨씬 빠른 차
  assert opened(objs=[(7, 50.0, 2.0)])[1] == []                               # 서 있는 물체
  assert opened(own_ids=[7])[1] == []                                         # 내 차로에서 나간 차
  assert opened(quiet=True)[1] == [] and opened(road_ok=False)[1] == [] and opened(v_ego=15.0)[1] == []
  assert opened(left_ok=False)[1] == []
  m = MergeYield()
  assert run(m, 9.0, right_p=0.7, right_gap=5.5, objs=CAR) == []              # 처음부터 오른쪽에 차로가 있던 길


def test_returns_after_the_merge():
  m, _ = opened()
  m.state, m.left_m = "MOVE", 600.0
  far = dict(right_p=0.7, right_gap=5.5)                                      # 비켜 준 뒤에는 오른쪽에 차로가 있음
  run(m, 2.0, lc="left")
  assert m.state == "MOVE"
  run(m, 1.0, lc="left", crossed_left=True)
  assert m.state == "OUT"
  assert run(m, 5.0, **far) == []
  assert run(m, 30.0, right_ok=False, **far) == []
  assert run(m, 3.0, **far) == ["laneRight"]
  run(m, 3.0, lc="right")
  run(m, 0.1)
  assert m.state == ""
  m, _ = opened()
  m.state, m.left_m = "OUT", 600.0
  assert run(m, 120.0, right_ok=False, **far) == [] and m.state == ""                # 못 돌아오면 그대로 둠
  for kw in ({"lc": "right"}, {"quiet": True}, {"road_ok": False}):
    m.state = "OUT"
    m.left_m = 500.0
    assert run(m, 0.1, **kw) == [] and m.state == "", kw


def test_driver_changes_lane_by_hand():
  """교차검증: 비켜 준 뒤 손으로 차로를 옮겼으면 나중에 오른쪽으로 가지 않음."""
  opening = dict(right_p=0.7, right_gap=5.5)
  for kw in ({}, {"line_near": 0.4}, {"lc": "left"}):       # 맨 오른쪽으로 돌아옴 / 손으로 선을 넘음 / 왼쪽으로 한 차로 더
    m = opened()[0]
    m.state, m.left_m, m.settled = "OUT", 600.0, False
    run(m, 1.0, lc="left", right_gap=5.5, right_p=0.7)      # 비켜 준 차로 변경의 마무리
    assert m.state == "OUT"
    run(m, 1.0, **opening)
    run(m, 1.5, **({**opening, **kw} if kw else {}))
    assert m.state == "", kw
    assert run(m, 80.0, **opening) == [], kw


def test_rightmost_time_does_not_pile_up():
  m = MergeYield()
  for _ in range(20):
    run(m, 0.3)
    run(m, 30.0, right_gap=5.5, right_p=0.7)
  assert run(m, 5.0, right_p=0.7, right_gap=5.5, objs=CAR) == [] and m.p == []


def test_remembers_the_spot():
  m, _ = opened()
  data = m.dumps()
  near = (35.0 - 800 / 111320.0, 126.0, 2.0)
  n = MergeYield(data)
  assert run(n, 6.0, pos=near) == ["laneLeft"]
  assert run(MergeYield(data), 6.0, pos=near, right_gap=5.5, right_p=0.7) == []      # 맨 오른쪽 차로가 아님
  assert run(MergeYield(data), 6.0, pos=(near[0], 126.0, 180.0)) == []               # 반대 방향
  assert run(MergeYield(data), 6.0, pos=(35.0 + 500 / 111320.0, 126.0, 0.0)) == []   # 이미 지남
  assert run(MergeYield(data), 6.0, pos=(near[0], 126.004, 0.0)) == []               # 옆 길
  for bad in ("", "x", "{}", "[[1]]", '[["a",2,3,4]]', "[[NaN,126,0,1]]"):
    assert MergeYield(bad).p == []


def test_camera_alert():
  def go(c, sec, p, use=True, v=25.0):
    for _ in range(round(sec / DT)):
      c.update(DT, use, v, p)
    return c.low, c.alert
  c = CamPoor()
  assert go(c, 1.8, 0.1) == (False, False) and go(c, 0.4, 0.1) == (True, True)
  assert go(c, 4.0, 0.1) == (True, False) and go(c, 1.0, 0.9) == (True, False) and go(c, 1.2, 0.9) == (False, False)
  assert go(c, 5.0, 0.1) == (False, False)                                    # 곧바로 다시 울리지 않음
  assert go(CamPoor(), 5.0, 0.1, use=False) == (False, False) and go(CamPoor(), 5.0, 0.1, v=14.0) == (False, False)
  c = CamPoor()
  assert go(c, 30.0, 0.1)[0] is False                                         # 20초까지만


def _full(mode=2, cam=2, prob=0.95, n=700, blind=lambda i, st: False, against=None, turn=(-1, 0), ask=None):
  """desire_helper.update 전체: 맨 오른쪽 차로 → 새 차로와 합류 차 → 왼쪽으로 → 돌아옴."""
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  S, D = dh.LaneChangeState, dh.LaneChangeDirection
  h = dh.DesireHelper()
  h._update_params_periodic = lambda: None
  h._process_sides = lambda *a: None
  h._check_desire_state = lambda *a: None
  h.laneChangeNeedTorque, h.laneChangeBsd, h.laneLineCheck = 0, 0, 2
  h.k9BlinkerNoChange, h.k9AutoBlinker, h.k9MergeYieldMode, h.k9CamPoorMode = 1, 1, mode, cam
  if ask:                                     # K9OvertakeLever: 답하지 않은 추월 알림을 흉내 냄
    h.k9OvertakeLever, h.k9AutoBlinker, h._k9_lead_avoid = 1, 0, lambda *a: None
  starts, logs, prev, began = [], [], S.off, 0
  for i in range(n):
    st = h.lane_change_state
    b = blind(i, st)
    if ask and ask(i, st):
      h.k9Prompt, h._k9_prompt_frames = "slow:laneLeft", 5
      h.k9_lead_avoid.ret = {'phase': 'going', 'dir': 'laneLeft', 'gap': 50.0, 'vlead': 22.0, 't': 0.0}
    for s in (h.left, h.right):
      s.lane_available, s.edge_available, s.side_object_detected = True, False, False
      s.bsd_hold_counter = 1 if b else 0
      s.lane_change_available_geom, s.lane_change_available = True, not b
      s.dist_to_edge_far, s.lane_line_info_mod, s.lane_line_info_raw = 2.0, 0, 0
      s.lane_line_info_edge_detect = s.lane_change_available_released = s.lane_available_trigger = s.lane_appeared = False
      s.lane_exist_count.counter = 40
    h.k9_live_tracks = NS(points=[])
    tq = -100.0 if against and against(st) else 0.0
    cs = NS(canValid=True, leftBlinker=False, rightBlinker=False, vEgo=25.0, aEgo=0.0, trailerConnected=False, cruiseCancelState=False,
            steeringTorque=tq, steeringPressed=tq != 0.0, steeringAngleDeg=0.0, leftBlindspot=b, rightBlindspot=False,
            latEnabled=True, gearShifter='drive', steerFaultTemporary=False, steerFaultPermanent=False)
    cm = NS(atcType="none", carrotCmdIndex=0, carrotCmd="", carrotArg="", xDistToTurn=turn[1], nRoadLimitSpeed=100, xTurnInfo=turn[0],
            szPosRoadName="서해안 고속도로", vTurnSpeed=200, xPosLat=35.0, xPosLon=126.0, xPosAngle=0.0, k9Tunnel=False)
    new = 80 <= i < 300
    md = NS(laneLines=[NS(x=[0.0], y=[y]) for y in (-5.2, -1.7, 1.7, 5.2)], laneLineProbs=[0.8, prob, prob, 0.8 if new else 0.05],
            roadEdges=[NS(y=[-8.0]), NS(y=[7.5 if new else 3.7])], roadEdgeStds=[.2, .2], leadsV3=[])
    if len(starts) == 1:                      # 비켜 준 뒤: 오른쪽에 차로가 보임
      md.laneLineProbs[3], md.roadEdges[1].y[0] = 0.8, 7.5
    car = [NS(status=True, dRel=50.0, yRel=-3.5, vLead=22.0, vRel=-3.0, vLat=0.0, radarTrackId=7, aLeadK=0.0)] if 90 <= i < 200 else []
    began = began + 1 if st in (S.laneChangeStarting, S.laneChangeFinishing) else 0
    h.update(cs, md, True, 0.0 if began > 40 else 0.5, cm, NS(
      leadsLeft=[], leadsRight=car, leadsRight2=[], leadsLeft2=[], leadsCenter=[], leadOne=NS(status=False), leadTwo=NS(status=False),
      leadLeft=NS(status=False), leadRight=NS(status=False),
      radarErrors=NS(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False)))
    assert "ERR" not in h.desireLog, h.desireLog
    logs.append(h.desireLog)
    if h.lane_change_state == S.laneChangeStarting and prev != S.laneChangeStarting:
      starts.append((i, 'L' if h.lane_change_direction == D.left else 'R'))
    prev = h.lane_change_state
  return starts, logs, h


def test_full_flow():
  st, logs, _ = _full()
  assert [s for _, s in st] == ['L', 'R'] and 100 <= st[0][0] <= 170, st
  assert any("K9BL:L" in q for q in logs[:st[0][0]])                         # 깜빡이 먼저
  assert any(" |K9NOOP:L" in q for q in logs) and any(" |K9NOOP:R" in q for q in logs)
  assert _full(mode=1)[0] == [] and any("WOULD:laneLeft" in q for q in _full(mode=1)[1])
  assert _full(mode=0)[0] == [] and not any("K9MY" in q for q in _full(mode=0)[1])
  assert _full(turn=(4, 2000))[0] == []                                      # 내 출구가 2km 앞: 오른쪽 차로를 지킴
  assert _full(blind=lambda i, s: True)[0] == []


def test_unanswered_overtake_prompt_does_not_stop_yield():
  """K9OvertakeLever: 깜빡이로 답하지 않은 추월 알림이 떠 있어도 비켜 주고, 돌아옴. 비켜 준 것을 추월로 세지 않음."""
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  off = dh.LaneChangeState.off
  base = _full()[0]
  st, _, h = _full(ask=lambda i, s: 80 <= i < 160 and s == off)               # 비켜 주기 직전에 알림
  assert [d for _, d in st] == ['L', 'R'] and st[0][0] <= base[0][0] + 5, (base, st)
  assert h.k9_lead_avoid.ret is None and h.k9_lead_avoid.pending is None and h.k9_lead_avoid.slow_cool > 0.0
  st, _, _ = _full(ask=lambda i, s: 260 <= i < 460 and s == off)              # 왼쪽 차로에 있는 동안 알림
  assert [d for _, d in st] == ['L', 'R'], st


def test_full_stops_for_a_car_or_the_driver():
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  S = dh.LaneChangeState
  st, _, h = _full(blind=lambda i, s: s == S.laneChangeStarting, n=260)
  assert st and h.lane_change_state == S.off and h._k9_yield_own == ""
  st, _, h = _full(against=lambda s: s == S.laneChangeStarting, n=200)
  assert len(st) == 1 and h.lane_change_state == S.off


def test_full_camera_alert_and_event():
  _, logs, _ = _full(prob=0.1, mode=0, n=200)
  assert any(" |K9CAM:LOW" in q for q in logs) and any(" |K9CAMP:1" in q for q in logs)
  assert not any("K9CAM" in q for q in _full(prob=0.1, mode=0, cam=0, n=100)[1])
  assert not any("K9CAM" in q for q in _full(prob=0.1, mode=0, n=200, against=lambda s: True)[1])    # 진욱님이 핸들을 미는 중(손으로 차로 변경)
  from openpilot.cereal import log
  from openpilot.selfdrive.selfdrived.events import ET, EVENTS
  assert ET.PERMANENT in EVENTS[log.OnroadEvent.EventName.k9CamPoor]


def test_cancelled_turn_lane_change_stays_cancelled():
  """교차검증: 진욱님이 취소한 회전 차로 옮기기는 '기다림'이 끼어도 같은 회전에서는 다시 하지 않음. 다음 회전은 새로."""
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  h = dh.DesireHelper()
  h.k9ExitOnly = False

  def step(kind, dist):
    cm = NS(atcType=kind, xDistToTurn=dist, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    h._update_atc_blinker(cm, dh.BLINKER_NONE)
    return h._update_atc_blinker(cm, dh.BLINKER_NONE)[1]
  assert step("atc right", 800)
  h.atc_active = 2
  assert not step("atc right", 780) and not step("turn right prepare", 700) and not step("atc right", 400)
  step("turn right", 20)
  step("turn right prepare", 900)                                             # 다음 회전
  assert step("atc right", 700)
  h.atc_active = 2
  step("turn left prepare", 690)
  assert h.atc_active == 0


def test_exiting_car_is_not_a_merging_car():
  """12-25 로그 00000207 2425초: 내 차로에서 새로 열린 오른쪽 출구 차로로 빠지는 차(처음에 선에 걸쳐 보임)에는 비켜 주지 않음."""
  assert opened(objs=[(7, 50.0, 22.0, -2.5)])[1] == []                        # 처음에 내 차로 쪽(옆 2.5m)
  assert opened(objs=[(7, 50.0, 22.0, -3.6)])[1] == ["laneLeft"]              # 처음부터 옆 차로에 있는 차 = 합류 차
  m = MergeYield()
  run(m, 4.0)
  out = []
  for k in range(100):                                                        # 옆 차로에 있다가 바깥으로 멀어짐 = 나가는 차
    out += run(m, DT, right_p=0.7, right_gap=5.5, objs=[(7, 50.0, 22.0, -3.0 - 0.05 * k)])
  assert out == []


def test_camera_alert_keeps_slowing_when_the_driver_takes_the_wheel():
  """교차검증(12-25): 흐림 알림을 보고 핸들을 잡아도(손 힘 150 넘음) 감속은 이어짐."""
  n = [0]

  def grab(s):
    n[0] += 1
    return 60 <= n[0] < 70
  logs = _full(prob=0.1, mode=0, n=100, against=grab)[1]
  assert " |K9CAM:LOW" in logs[-1]
