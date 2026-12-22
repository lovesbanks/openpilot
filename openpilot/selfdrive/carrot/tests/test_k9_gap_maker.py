"""K9 틈 만들기(12-23): 옆 차로 차가 있을 때 속도 맞추기 판단과, 간단한 두 차 움직임으로 실제로 틈이 나는지."""
from openpilot.selfdrive.carrot.k9_exit_assist import GapMaker, noo_wait

DT = 0.1


def _run(g, sec, objs, v=100.0, **kw):
  a = {"allowed": True, "waiting": True, "ready": False, "lc_running": False, "dist_to_turn": 1200.0, "blind": False}
  a.update(kw)
  t = None
  for _ in range(round(sec / DT)):
    t = g.update(DT, a["allowed"], a["waiting"], a["ready"], a["lc_running"], objs, v, a["dist_to_turn"], blind=a["blind"])
  return t


def test_reads_noo_reason():
  assert noo_wait("x |K9NOO:R:900:SIDE:T", 'R') == "SIDE"
  assert noo_wait("x |K9NOO:R:900:BSD |K9BL:R", 'R') == "BSD"
  assert noo_wait("x |K9NOO:R:900:GO", 'R') == "READY"
  assert noo_wait("x |K9NOO:R:900:SOLID", 'R') == ""
  assert noo_wait("x |K9NOO:R:900:SIDE", 'L') == ""
  assert noo_wait("x |K9NOO:L:900:SIDE |K9ONC:L", 'L') == ""     # 마주 오는 차로
  assert noo_wait("", 'R') == ""
  assert noo_wait("x |K9NOO:R:600:LC:T:WAIT |K9BL:R", 'R') == "SIDE"     # 차선변경 대기 중 옆 차
  assert noo_wait("x |K9NOO:R:600:COOL:RDY", 'R') == "READY"
  assert noo_wait("x |K9NOO:R:600:LC", 'R') == ""                        # 실선 등 다른 이유
  assert noo_wait("x |K9NOO:L:600:ONC", 'L') == ""


def test_slows_gently_and_within_limits():
  g = GapMaker()
  assert _run(g, 1.8, [(8.0, 0.0)]) is None
  first = _run(g, 0.4, [(8.0, 0.0)])
  assert first is not None and first > 99.0                      # 갑자기 줄이지 않음
  t = _run(g, 8.0, [(8.0, 0.0)])
  assert 88.0 <= t <= 92.0
  g = GapMaker()
  assert _run(g, 12.0, [(8.0, 0.0)], v=64.0) == 60.0
  g = GapMaker()
  assert _run(g, 12.0, [(8.0, 0.0)], v=61.0) is None
  assert _run(GapMaker(), 12.0, [(8.0, -1.6)], v=66.0) is None   # 옆 차가 시속 60: 최저 60까지 줄여도 뒤로 못 감


def test_does_not_slow_when_not_needed():
  assert _run(GapMaker(), 5.0, []) is None                       # 차 없음
  g = GapMaker()
  assert _run(g, 5.0, [(5.0, -4.0)]) is None and g.state == 'pass'       # 느린 차: 곧 지나침
  assert _run(GapMaker(), 5.0, [(15.0, 4.0)]) is None            # 앞에서 멀어지는 차
  assert _run(GapMaker(), 5.0, [(8.0, -27.0)]) is None           # 서 있는 물체(가드레일)
  assert _run(GapMaker(), 5.0, [(5.0, -4.0), (45.0, -4.0)]) is None  # 12km/h 줄여도 그 차들보다 빠름: 줄이면 옆에 묶이기만 함
  assert _run(GapMaker(), 5.0, [(5.0, -1.0), (45.0, -1.0)]) is not None
  for kw in ({"allowed": False}, {"waiting": False}, {"lc_running": True}, {"dist_to_turn": 2500.0}, {"dist_to_turn": 100.0}):
    assert _run(GapMaker(), 5.0, [(8.0, 0.0)], **kw) is None
  assert _run(GapMaker(), 5.0, [], blind=True) is not None       # 레이더에 없고 사각지대에만 있음


def test_releases():
  for kw in ({"allowed": False}, {"lc_running": True}, {"dist_to_turn": 100.0}):
    g = GapMaker()
    assert _run(g, 4.0, [(8.0, 0.0)]) is not None
    assert _run(g, 0.1, [(8.0, 0.0)], **kw) is None              # 브레이크·가속 페달·차로 변경 시작·분기 직전: 즉시
    assert _run(g, 15.0, [(8.0, 0.0)]) is None                   # 20초 쉼
  g = GapMaker()
  assert _run(g, 21.9, [(8.0, 0.0)]) is not None or g.state == 'done'
  assert _run(g, 1.0, [(8.0, 0.0)]) is None                      # 20초 상한
  g = GapMaker()
  _run(g, 4.0, [(8.0, 0.0)])
  assert _run(g, 3.0, [], waiting=False, ready=True) is not None  # 깜빡이 2초 확인 동안 낮춘 속도 유지
  assert _run(g, 3.0, [], waiting=False, ready=True) is None


def test_gap_opens_in_simple_motion():
  """나란히 달리는 차(앞 6m, 같은 속도). 틈 만들기가 있으면 20초 안에 1.2초 간격이 열리고, 없으면 열리지 않는다."""
  def sim(on):
    g, v, cruise, d, vs = GapMaker(), 100 / 3.6, 100 / 3.6, 6.0, 100 / 3.6
    for k in range(round(22 / DT)):
      t = g.update(DT, True, True, False, False, [(d, vs - v)], v * 3.6, 1500.0)
      want = min(cruise, t / 3.6 if on and t is not None else cruise)
      v += max(-0.8 * DT, min(0.5 * DT, 0.8 * (want - v) * DT))
      d += (vs - v) * DT
      if d >= max(25.0, 1.2 * v):
        return k * DT
    return None
  assert sim(False) is None
  assert sim(True) is not None and sim(True) < 20.0


def test_connected_to_speed_in_carrot_serv():
  """carrot_serv 연결부: NOO가 옆 차로 기다리면 상한이 내려가고, 페달·모드 1·다른 안내면 250(영향 없음)."""
  from types import SimpleNamespace as NS
  from openpilot.cereal import log
  from openpilot.selfdrive.carrot.carrot_serv import CarrotServ
  S, D = log.LaneChangeState, log.LaneChangeDirection

  class SM(dict):
    alive = {'modelV2': True, 'radarState': True, 'carState': True}

  def go(mode=2, atc="fork right prepare", dlog=" |K9NOO:R:1500:SIDE:T", lc=S.off, gas=False, limit=100, dist=1500, sec=6.0, left=False):
    me = NS(k9AtcGapMode=mode, atcType=atc, nRoadLimitSpeed=limit, xDistToTurn=dist)
    cs = NS(gasPressed=gas, brakePressed=False, leftBlindspot=False, rightBlindspot=False)
    objs = [NS(dRel=8.0, vRel=0.0)]
    sm = SM(carState=cs, modelV2=NS(meta=NS(desireLog=dlog, laneChangeState=lc, laneChangeDirection=D.right)),
            radarState=NS(leadsLeft=objs if left else [], leadsRight=[] if left else objs))
    v = 250
    for k in range(round(sec / 0.1)):
      v = CarrotServ._k9_gap_cap(me, sm, cs, 100.0, False, 100.0 + k * 0.1)
    return v
  assert 90.0 <= go() < 98.0
  assert 90.0 <= go(atc="fork left prepare", dlog=" |K9NOO:L:1500:FRONT", left=True) < 98.0
  assert 90.0 <= go(atc="fork right", dlog=" |K9NOO:R:500:LC:WAIT", lc=S.preLaneChange, dist=500) < 98.0
  for kw in ({"mode": 1}, {"mode": 0}, {"atc": "turn right"}, {"atc": "fork right canceled"}, {"gas": True}, {"limit": 60},
             {"dlog": ""}, {"dlog": " |K9NOO:R:1500:SOLID"}, {"lc": S.laneChangeStarting},
             {"atc": "fork right", "dlog": " |K9NOO:R:500:LC", "lc": S.preLaneChange}):
    assert go(**kw) == 250, kw


def test_desire_helper_tells_why_it_waits(monkeypatch):
  """desire_helper → 기록 → noo_wait 연결: 옆 차/실선/마주 오는 차로/깜빡이 확인 중을 구분."""
  from types import SimpleNamespace as NS
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  H, S, D = dh.DesireHelper, dh.LaneChangeState, dh.LaneChangeDirection
  monkeypatch.setattr(dh, "target_front_clear", lambda rs, left: True)
  monkeypatch.setattr(H, "_is_last_lane", staticmethod(lambda side: False))
  rs = NS(leadsLeft=[], leadsRight=[], leadOne=NS(status=False))

  def why(left=False, bsd=False, line=0, onc=0.0, pre=None):
    d = H()
    d.k9NooMode, d.k9NooNavi = 2, 0
    d._k9_noo_moves = lambda *a, **k: 0.0
    d._k9_onc_t = onc
    for s in (d.left, d.right):
      s.lane_exist_count.counter, s.lane_available, s.lane_change_available, s.lane_line_info_raw = 40, True, True, line
    if pre is not None:
      d.lane_change_state, d.lane_change_direction = S.preLaneChange, pre
    cs = NS(vEgo=27.8, steeringPressed=False, steeringTorque=0.0, steeringAngleDeg=0.0, cruiseCancelState=False,
            leftBlinker=False, rightBlinker=False, leftBlindspot=bsd, rightBlindspot=bsd)
    side = "left" if left else "right"
    d._k9_noo_observe(cs, NS(atcType=f"fork {side} prepare", xDistToTurn=1000, nRoadLimitSpeed=100), rs, True, False)
    assert d.k9_noo.log
    return noo_wait(" |" + d.k9_noo.log, 'L' if left else 'R')
  assert why(bsd=True) == "BSD" and why() == "READY"
  assert why(left=True, bsd=True) == "BSD"
  assert why(left=True, bsd=True, onc=5.0) == "" and why(left=True, onc=5.0) == ""
  assert why(bsd=True, pre=D.right) == "SIDE" and why(pre=D.right) == "READY"
  assert why(bsd=True, pre=D.left) == ""                 # 반대쪽으로 옮기려 기다리는 중
  assert why(bsd=True, line=1, pre=D.right) == ""        # 실선


def test_left_hug_caller(monkeypatch):
  """desire_helper._k9_exit_hug: 왼쪽은 '준비' 단계부터, 취소·마주 오는 차로·핸들 힘이면 0. 오른쪽 준비 단계는 전처럼 0."""
  from types import SimpleNamespace as NS
  import openpilot.selfdrive.controls.lib.desire_helper as dh

  def go(atc, dist=380, onc=0.0, press=False):
    d = dh.DesireHelper()
    d.k9ExitHugMode, d.atc_type, d._k9_onc_t = 2, atc, onc
    for s in (d.left, d.right):
      s.side_object_detected = False
    x = [0.0, 10.0, 30.0]
    md = NS(laneLines=[NS(x=x, y=[y] * 3) for y in (-5.2, -1.75, 1.75, 5.2)], laneLineProbs=[0.9] * 4)
    cs = NS(vEgo=22.0, steeringPressed=press, leftBlindspot=False, rightBlindspot=False)
    r = 0.0
    for _ in range(30):
      r = d._k9_exit_hug(cs, md, True, NS(xDistToTurn=dist))
    return r
  assert go("fork left prepare") > 0.0 and go("fork left", 220) > 0.0
  assert go("fork left canceled") == 0.0 and go("fork left prepare", onc=5.0) == 0.0 and go("fork left", press=True) == 0.0
  assert go("fork right prepare", 300) == 0.0 and go("fork right", 380) == 0.0 and go("fork right", 300) < 0.0
