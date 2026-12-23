"""K9 고속도로 합류: 램프 끝에서만 켜지고, 밀어야 옮기고, 거절·시간 제한이 듣는지."""
from openpilot.selfdrive.controls.lib.desire_lib.k9_merge import MergeAssist

DT = 0.05
BASE = dict(mode=2, highway=True, limit=50, passed_m=600.0, v_ego=20.0, angle=0.0, edge_left=8.0, line_far_p=0.7, line_near_p=0.95, lane_w=3.5,
            lateral=True, lc_off=True, lc_left_moving=False, clear=True, dashed=True, push_left=False, push_right=False, side_objs=[])


def _run(m, sec, **kw):
  a = {**BASE, **kw}
  n = 0
  for _ in range(round(sec / DT)):
    n += m.update(DT, **a) == "go"
  return n


def _ramp(m, **kw):
  _run(m, 8.0, angle=-15.0, edge_left=4.0, line_far_p=0.03, **kw)


def _open(**kw):
  m = MergeAssist()
  _ramp(m, **kw)
  _run(m, 1.0, **kw)
  return m


def test_opens_only_after_a_ramp():
  m = _open()
  assert m.state == "OPEN" and m.lamp and m.log().startswith("K9MG:OPEN")
  assert _open(mode=1).state == "OPEN" and not _open(mode=1).lamp            # 기록만: 깜빡이 없음
  for kw in ({"highway": False}, {"limit": 110}, {"passed_m": None}, {"passed_m": 4000.0}, {"v_ego": 8.0}, {"lateral": False}, {"mode": 0}):
    assert _open(**kw).state == "", kw
  m = MergeAssist()
  _run(m, 30.0)                                                              # 램프 없이 본선
  assert m.state == ""
  m = MergeAssist()
  _run(m, 8.0, edge_left=4.0, line_far_p=0.03)                               # 굽지 않은 길
  _run(m, 2.0)
  assert m.state == ""


def test_mode2_needs_a_new_push_and_clear_side():
  m = _open()
  assert _run(m, 5.0) == 0                                                   # 밀지 않으면 옮기지 않음
  assert _run(m, 0.1, push_left=True) == 0 and _run(m, 0.3, push_left=True) == 1
  assert _run(m, 2.0, push_left=True) == 0                                   # 막혔는데 계속 밀고 있어도 연달아 요청하지 않음
  m = _open()
  assert _run(m, 11.0, push_left=True) == 0                                  # 처음부터 밀고 있던 힘(커브 뒤 남은 힘)은 승낙이 아님
  m = _open()
  _run(m, 3.0)
  assert _run(m, 3.0, push_left=True, clear=False) == 0 and m.why == "SIDE"
  assert _run(m, 3.0, push_left=True) == 0                                   # 옆에 차가 있을 때부터 밀던 힘: 비어도 안 옮김
  _run(m, 0.2)
  assert _run(m, 0.3, push_left=True) == 1                                   # 놓았다가 새로 밀면 옮김
  m = _open()
  assert _run(m, 8.0, lamp_ok=False) == 0 and _run(m, 1.0, lamp_ok=False, push_left=True) == 0 and m.why == "LAMP"   # 깜빡이가 못 켜지면 안 함


def test_prompt_is_shown_once():
  m = _open()
  n = on = 0
  for k in range(200):
    m.update(DT, **{**BASE, "clear": (k // 25) % 3 != 2})
    n += m.prompt and not on
    on = m.prompt
  assert n == 1


def test_mode1_never_moves():
  m = _open(mode=1)
  assert _run(m, 11.0, mode=1, push_left=True) == 0


def test_mode3_conditions():
  assert _run(_open(mode=3), 4.0, mode=3) > 0
  assert _run(_open(mode=3), 11.0, mode=3, v_ego=18.0) == 0                  # 시속 65
  assert _run(_open(mode=3), 11.0, mode=3, dashed=False) == 0
  m = _open(mode=3)
  _run(m, 0.2, mode=3, side_objs=[(20.0, 9.0)])                              # 빠른 차가 방금 지나감
  assert _run(m, 7.0, mode=3) == 0 and _run(m, 2.0, mode=3) > 0


def test_ends():
  m = _open()
  _run(m, 0.5)
  assert m.speed and ":SPD" in m.log()
  for kw, sec in (({"push_right": True}, 0.1), ({}, 12.5), ({"limit": 100}, 2.5), ({"angle": -25.0}, 1.2), ({"edge_left": 4.0}, 1.2), ({"passed_m": None}, 0.1)):
    m = _open()
    _run(m, sec, **kw)
    assert m.state == "" and not m.lamp and not m.speed, kw                  # 거절·12초·이미 본선·다시 굽은 길·왼쪽 닫힘·새 안내: 속도도 끝
  m = _open()
  _run(m, 1.5, limit=100)
  assert m.lamp
  m = _open()
  _run(m, 0.1, lc_off=False, lc_left_moving=True)
  assert m.state == "MOVE" and m.speed and not m.lamp                        # 옮기는 중에는 속도 유지
  _run(m, 0.1)
  assert m.state == "" and not m.speed                                       # 선을 넘기 전에 멈추면 바로 끝(속도 되돌림)
  m = _open()
  _run(m, 0.1, lc_off=False, lc_left_moving=True)
  _run(m, 0.1, lc_off=False, lc_left_moving=True, crossed=True)
  assert m.state == "HOLD" and m.speed
  _run(m, 0.1, limit=110)
  assert m.state == ""                                                       # 본선 제한속도로 바뀌면 끝
  m = _open()
  _run(m, 0.1, lc_off=False, lc_left_moving=True)
  _run(m, 0.1, lc_off=False, lc_left_moving=True, crossed=True)
  _run(m, 26.0)
  assert m.state == ""


def test_limit_release_in_carrot_serv():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.carrot.carrot_serv import CarrotServ

  class SM(dict):
    alive = {"modelV2": True}
  sm = SM(modelV2=NS(meta=NS(desireLog="x |K9MG:OPEN:1:WAIT:SPD |K9BL:L")))
  f = CarrotServ._k9_merge_limit
  assert f(NS(k9MergeMode=2, nRoadLimitSpeed=50), sm, 50) == 80
  assert f(NS(k9MergeMode=1, nRoadLimitSpeed=50), sm, 50) == 50
  assert f(NS(k9MergeMode=2, nRoadLimitSpeed=100), sm, 100) == 100
  assert f(NS(k9MergeMode=2, nRoadLimitSpeed=50), SM(modelV2=NS(meta=NS(desireLog=""))), 50) == 50


def test_desire_helper_wiring(monkeypatch):
  """실제 메시지 모양으로 desire_helper 연결부: 램프 → 열림 → 밀면 True, 오류가 조용히 숨지 않는지."""
  from types import SimpleNamespace as NS
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  monkeypatch.setattr(dh, "target_gap_clear", lambda *a: True)
  monkeypatch.setattr(dh, "target_front_clear", lambda *a, **k: True)
  d = dh.DesireHelper()
  d.k9MergeMode, d.k9AutoBlinker = 2, 1
  L = d.left
  L.lane_available, L.side_object_detected, L.bsd_hold_counter, L.lane_line_info_raw = True, False, 0, 0
  rs = NS(leadsLeft=[])

  def step(sec, edge, far, ang, push=0.0, kind="none", bsd=False):
    cs = NS(vEgo=20.0, steeringAngleDeg=ang, steeringPressed=push != 0, steeringTorque=push, leftBlindspot=bsd, rightBlindspot=False,
            leftBlinker=False, rightBlinker=False)
    cm = NS(szPosRoadName="서해안 고속도로 route=1", xDistToTurn=-700, atcType=kind, nRoadLimitSpeed=50)
    md = NS(laneLines=[NS(y=[y]) for y in (-5.2, -1.7, 1.7, 5.0)], laneLineProbs=[far, 0.95, 0.95, 0.1], roadEdges=[NS(y=[-edge]), NS(y=[4.0])])
    r = 0
    for _ in range(round(sec / DT)):
      r += d._k9_merge_update(cs, cm, rs, md, True)
    return r, d._k9_blinker_side(cs, cm, True)
  step(8.0, 4.0, 0.03, -15.0)
  assert step(3.0, 8.0, 0.8, 0.0) == (0, dh.BLINKER_LEFT) and d.k9_merge.state == "OPEN"
  assert step(0.5, 8.0, 0.8, 0.0, push=100.0, bsd=True)[0] == 0
  step(1.5, 8.0, 0.8, 0.0)
  assert step(0.5, 8.0, 0.8, 0.0, push=100.0)[0] == 1 and "ERR" not in d.k9AvoidLog


def _full(push=(100, 112), bsd=lambda i, st: False, obj=lambda i, st: False, against=None, solid=False, n=400, prob=None):
  """desire_helper.update 전체(차선변경 상태기계 포함). (시작 주기들, 상태 기록)"""
  from types import SimpleNamespace as NS
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  S = dh.LaneChangeState
  h = dh.DesireHelper()
  h._update_params_periodic = lambda: None
  h._process_sides = lambda *a: None
  h._check_desire_state = lambda *a: None
  h.laneChangeNeedTorque, h.laneChangeBsd, h.laneLineCheck = 0, 0, 2         # 진욱님 차의 실제 값
  h.k9BlinkerNoChange, h.k9AutoBlinker, h.k9MergeMode = 1, 1, 2
  h.k9_merge.state = "OPEN"
  starts, hist, prev = [], [], S.off
  for i in range(n):
    st = h.lane_change_state
    blind = bsd(i, st)
    for s in (h.left, h.right):
      s.lane_available = True
      s.edge_available = False
      s.side_object_detected = obj(i, st)
      s.bsd_hold_counter = 1 if blind else 0
      s.lane_change_available_geom = not solid
      s.lane_change_available = not solid and not blind and not s.side_object_detected
      s.dist_to_edge_far, s.lane_line_info_mod, s.lane_line_info_raw = 2.0, int(solid), int(solid)
      s.lane_line_info_edge_detect = s.lane_change_available_released = s.lane_available_trigger = s.lane_appeared = False
      s.lane_exist_count.counter = 40
    h.k9_live_tracks = NS(points=[])
    tq = 100.0 if push[0] <= i < push[1] else -100.0 if against and against[0] <= i < against[1] else 0.0
    cs = NS(canValid=True, leftBlinker=False, rightBlinker=False, vEgo=20.0, aEgo=0.0, trailerConnected=False, cruiseCancelState=False,
            steeringTorque=tq, steeringPressed=tq != 0.0, steeringAngleDeg=0.0, leftBlindspot=blind, rightBlindspot=False,
            latEnabled=True, gearShifter='drive', steerFaultTemporary=False, steerFaultPermanent=False)
    cm = NS(atcType="none", carrotCmdIndex=0, carrotCmd="", carrotArg="", xDistToTurn=-700, nRoadLimitSpeed=50, xTurnInfo=-1,
            szPosRoadName="서해안 고속도로", vTurnSpeed=200, xPosLat=0.0, xPosLon=0.0, xPosAngle=0.0)
    md = NS(laneLines=[NS(x=[0.0], y=[y]) for y in (-5.2, -1.7, 1.7, 5.0)], laneLineProbs=[0.8, 0.95, 0.95, 0.1],
            roadEdges=[NS(y=[-8.0]), NS(y=[4.0])], leadsV3=[])
    h.update(cs, md, True, prob(i) if prob else 0.5, cm, NS(
      leadsLeft=[], leadsRight=[], leadOne=NS(status=False), leadLeft=NS(status=False), leadRight=NS(status=False),
      radarErrors=NS(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False)))
    if h.lane_change_state == S.laneChangeStarting and prev != S.laneChangeStarting:
      starts.append(i)
      assert h.lane_change_direction == dh.LaneChangeDirection.left
    prev = h.lane_change_state
    hist.append(prev)
  return starts, hist, h


def test_full_lane_change_starts_only_after_push():
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  S = dh.LaneChangeState
  assert _full(push=(0, 0))[0] == []                                         # 밀지 않으면 안 옮김
  st, _, _ = _full()
  assert len(st) == 1 and 104 <= st[0] <= 110
  assert len(_full(solid=True)[0]) == 1                                      # 가속 차로 선을 실선으로 읽어도 밀면 옮김(원래 규칙과 같음)
  _, hist, h = _full(prob=lambda i: 0.0 if i > 140 else 0.5)
  assert S.laneChangeFinishing in hist and hist[-1] == S.off and not h._k9_merge_own   # 끝나면 정상으로 돌아가고 다음 차로 변경에 관여 안 함


def test_full_blocks_when_a_car_appears_at_the_start():
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  S = dh.LaneChangeState
  for solid in (False, True):
    for kw in ({"bsd": lambda i, st: st == S.preLaneChange}, {"obj": lambda i, st: st == S.preLaneChange}):
      assert _full(solid=solid, push=(100, 140), **kw)[0] == [], (solid, kw)   # 요청 직후 옆에 차: 밀고 있어도 시작하지 않음


def test_full_aborts_before_crossing():
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  S = dh.LaneChangeState
  st, hist, h = _full(bsd=lambda i, s: s == S.laneChangeStarting)
  assert h.k9_merge.state == "" and not h.k9_merge.speed and not h._k9_merge_own
  assert len(st) == 1 and hist[st[0] + 4] == S.off                           # 시작한 뒤 사각지대에 차: 0.1초 만에 멈춤
  st, hist, _ = _full(against=(115, 130))
  assert len(st) == 1 and S.off in hist[115:122]                             # 반대로 밀면 멈춤


def test_cruise_set_speed_rises_and_returns():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.car.cruise import VCruiseCarrot as C

  def go(on, v, sec, pause=False, me=None):
    me = me or NS()
    me._pause_auto_speed_up = pause
    for k in range(round(sec / 0.01)):
      me.k9_merge_on = on
      v = C._k9_merge_speed(me, v)
    return v, me
  v, me = go("OPEN", 50.0, 2.0)
  assert 65.0 < v < 67.0                                                     # 초당 8km/h
  assert go("", v, 0.1, me=me)[0] == 50.0                                    # 옮기지 않고 끝나면 되돌림
  v, me = go("OPEN", 50.0, 10.0)
  assert v == 80.0
  v, me = go("HOLD", v, 1.0, me=me)
  assert go("", v, 0.1, me=me)[0] == 80.0                                    # 옮겼으면 유지
  assert go("OPEN", 100.0, 2.0)[0] == 100.0 and go("OPEN", 50.0, 2.0, pause=True)[0] == 50.0 and go("", 50.0, 2.0)[0] == 50.0
  v, me = go("OPEN", 50.0, 2.0)
  assert go("OPEN", v + 10, 1.0, me=me)[0] == v + 10 and go("", v + 10, 0.1, me=me)[0] == v + 10   # 진욱님이 버튼으로 바꾸면 그 값 존중


def test_cruise_restores_after_abort_and_brake():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.car.cruise import VCruiseCarrot as C

  def run(me, on, v, sec, pause=False):
    me._pause_auto_speed_up = pause
    for _ in range(round(sec / 0.01)):
      me.k9_merge_on = on
      v = C._k9_merge_speed(me, v)
    return v
  me = NS(_v_cruise_kph_at_brake=0)
  v = run(me, "MOVE", run(me, "OPEN", 50.0, 2.0), 1.0)
  assert v > 70.0 and run(me, "", v, 0.1) == 50.0                            # 도중에 멈춘 합류: 되돌림
  me = NS(_v_cruise_kph_at_brake=0)
  v = run(me, "OPEN", 50.0, 2.0)
  me._v_cruise_kph_at_brake = v                                              # 브레이크: 그 순간 설정 속도가 저장됨
  assert run(me, "OPEN", v, 0.1, pause=True) == 50.0 and me._v_cruise_kph_at_brake == 50.0


def test_cruise_reads_only_the_speed_mark():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.car.cruise import VCruiseCarrot as C

  class SM(dict):
    alive = {"modelV2": True}
  for text, want in (("a |K9MG:OPEN:3:WAIT:SPD |K9BL:L", "OPEN"), ("a |K9MG:MOVE:5:SPD", "MOVE"), ("a |K9MG:HOLD:5:SPD", "HOLD"), ("a |K9MG:OPEN:3", ""), ("a", "")):
    me = NS()
    C._update_k9_merge(me, SM(modelV2=NS(meta=NS(desireLog=text)), carControl=NS(enabled=True)))
    assert me.k9_merge_on == want
    C._update_k9_merge(me, SM(modelV2=NS(meta=NS(desireLog=text)), carControl=NS(enabled=False)))
    assert me.k9_merge_on == ""                                              # 속도 제어가 꺼져 있으면 설정 속도를 건드리지 않음
