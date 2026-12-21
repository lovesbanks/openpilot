"""K9(12-21) NOO 손 힘 방향·출구 차로 지키기: desire_helper 연결 시험."""
from types import SimpleNamespace as N

from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper


def _dh():
  d = DesireHelper()
  d.k9NooMode = 2
  d.k9NooNavi = 0
  d._k9_noo_moves = lambda *a, **k: 0.0
  for s in (d.left, d.right):
    s.lane_exist_count.counter = 40
    s.lane_available = True
    s.lane_change_available = True
    s.lane_line_info_raw = 0
  return d


def _cs(torque=0.0, pressed=False, angle=0.0):
  return N(vEgo=100 / 3.6, steeringPressed=pressed, steeringTorque=torque, steeringAngleDeg=angle,
           cruiseCancelState=False, leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False)


CM = N(atcType="fork right prepare", xDistToTurn=1800, nRoadLimitSpeed=100)
RS = N(leadsLeft=[], leadsRight=[], leadOne=N(status=False))


def _step(d, cs, n=1):
  r = None
  for _ in range(n):
    r = d._k9_noo_observe(cs, CM, RS, True, False)
  return r


def test_toward_torque_starts_without_notice(monkeypatch):
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  monkeypatch.setattr(dh, "target_front_clear", lambda rs, left: True)
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: False))
  d = _dh()
  # 오른쪽 분기 + 오른쪽으로 미는 힘(음수) 1초 → 바로 시작, 화면 알림도 켬
  out, notes = [], []
  for _ in range(24):
    out.append(_step(d, _cs(torque=-1.0, pressed=True)))
    notes.append(d.k9_noo.notice)
  i = out.index("laneRight")
  assert 19 <= i <= 23 and all(notes[i:])                   # 시작한 뒤 2초 동안 화면 알림
  # 계속 밀고 있으면 쉬는 시간이 끝나도 다시 시작 안 함(손을 뗐다가 다시 밀어야)
  d.k9_noo.cool_t = 0.0
  out = [_step(d, _cs(torque=-1.0, pressed=True)) for _ in range(120)]
  assert "laneRight" not in out and d.k9_noo.log.split(":")[3] == "HAND"   # 계속 밀면 멈춤(6초)
  for _ in range(3):
    _step(d, _cs())                               # 0.15초만 떼면 아직 안 풀림
  out = [_step(d, _cs(torque=-1.0, pressed=True)) for _ in range(40)]
  assert "laneRight" not in out
  for _ in range(10):
    _step(d, _cs())                               # 0.5초 뗌 → 다시 인정
  d.k9_noo.cool_t = 0.0
  out = [_step(d, _cs(torque=-1.0, pressed=True)) for _ in range(24)]
  assert "laneRight" in out


def test_toward_on_curve_or_left_fork(monkeypatch):
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  monkeypatch.setattr(dh, "target_front_clear", lambda rs, left: True)
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: False))
  d = _dh()
  out = [_step(d, _cs(torque=-1.0, pressed=True, angle=8.0)) for _ in range(30)]
  assert "laneRight" not in out                 # 커브(각도 5도 넘음)에서 미는 힘은 신호로 안 봄
  global CM
  saved, CM = CM, N(atcType="fork left prepare", xDistToTurn=1500, nRoadLimitSpeed=100)
  try:
    d = _dh()
    out = [_step(d, _cs(torque=1.0, pressed=True)) for _ in range(24)]
    assert "laneLeft" in out                    # 왼쪽 분기 + 왼쪽(양수) 힘
  finally:
    CM = saved


def test_far_band_needs_beyond_lane(monkeypatch):
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  monkeypatch.setattr(dh, "target_front_clear", lambda rs, left: True)
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: False))
  global CM, RS
  saved, CM = CM, N(atcType="fork right prepare", xDistToTurn=4000, nRoadLimitSpeed=100)
  rs_saved = RS
  try:
    d = _dh()
    out = [_step(d, _cs()) for _ in range(80)]
    assert "laneRight" not in out and d.k9_noo.log.endswith(":FAR")
    # 레이더 차는 증거로 안 씀
    RS = N(leadsLeft=[], leadsRight=[N(yRel=-8.0, dPath=-7.5, dRel=30.0, vLead=25.0)], leadOne=N(status=False))
    d = _dh()
    out = [_step(d, _cs()) for _ in range(80)]
    assert "laneRight" not in out
    RS = rs_saved
    d = _dh()
    d.right.dist_to_edge = d.right.dist_to_edge_far = 9.0   # 도로 끝까지 두 차로 넘게 보임(1초 넘게)
    out = [_step(d, _cs()) for _ in range(100)]
    assert "laneRight" in out
  finally:
    CM, RS = saved, rs_saved


def test_far_band_needs_fast_road(monkeypatch):
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  monkeypatch.setattr(dh, "target_front_clear", lambda rs, left: True)
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: False))
  global CM
  saved, CM = CM, N(atcType="fork right prepare", xDistToTurn=4000, nRoadLimitSpeed=60)
  try:
    d = _dh()
    out = [_step(d, _cs()) for _ in range(80)]
    assert "laneRight" not in out and d.k9_noo.log == ""
  finally:
    CM = saved


def test_against_torque_blocks(monkeypatch):
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  monkeypatch.setattr(dh, "target_front_clear", lambda rs, left: True)
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: False))
  d = _dh()
  out = [_step(d, _cs(torque=1.0, pressed=True)) for _ in range(100)]
  assert "laneRight" not in out and d.k9_noo.log.endswith(":HAND")


def test_no_hand_waits_for_notice(monkeypatch):
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  monkeypatch.setattr(dh, "target_front_clear", lambda rs, left: True)
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: False))
  d = _dh()
  out = [_step(d, _cs()) for _ in range(70)]
  assert "laneRight" not in out[:55] and "laneRight" in out      # 1초 확인 + 2초 예고 뒤


def test_exit_keep_only_when_in_exit_lane(monkeypatch):
  d = _dh()
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: side is d.right))
  assert d._k9_exit_keep(CM, True)           # 오른쪽 출구 끝 차로: 왼쪽 추월 막음
  assert not d._k9_exit_keep(CM, False)
  d.k9NooMode = 1
  assert not d._k9_exit_keep(CM, True)       # NOO 모드 2 미만이면 원래대로
  d.k9NooMode = 2
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: False))
  assert not d._k9_exit_keep(CM, True)


def test_keep_clears_judge_pending():
  """출구 차로에서 느린 앞차 추월을 막은 뒤에도 정지 차량 회피는 바로 판단돼야 함(교차검증 12-21)."""
  from dataclasses import replace
  from openpilot.selfdrive.controls.lib.desire_lib.lead_avoid import AvoidConfig, AvoidInput, LeadAvoidJudge, KPH
  x = AvoidInput(dt=0.05, v_ego=90 * KPH, v_cruise=110 * KPH, road_limit_kph=100, dist_to_turn_m=99999.0, v_turn=99.0,
                 lead_status=True, lead_drel=50.0, lead_vlead=70 * KPH, lead_prob=0.9,
                 left_ok=True, left_dashed=True, right_dashed=True, left_lead_status=False, left_lead_drel=0.0,
                 left_lead_vlead=0.0, right_ok=True, lane_change_idle=True, lane_change_done=False, driver_override=False)
  j = LeadAvoidJudge(AvoidConfig(mode=4))
  out = None
  for _ in range(200):
    out = j.update(x) or out
    if out:
      break
  assert j.reason == "slow:laneLeft" and j.pending is not None
  j.pending, j.pending_t, j.ret = None, 0.0, None          # desire_helper가 KEEP 때 하는 것과 같음
  stopped = replace(x, lead_vlead=0.0, lead_drel=120.0)
  got = None
  for _ in range(100):
    r = j.update(stopped)
    if r:
      got = j.reason
      break
  assert got is not None and got.startswith("stopped:")


def test_curve_car_in_target_lane_is_not_beyond(monkeypatch):
  """커브에서 옮길 차로의 앞차는 yRel이 6~9m로 보여도 증거 아님. 도로 끝 폭은 먼 쪽도 넓어야(교차검증 2차)."""
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  monkeypatch.setattr(dh, "target_front_clear", lambda rs, left: True)
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: False))
  global CM, RS
  saved, rs_saved = CM, RS
  CM = N(atcType="fork right prepare", xDistToTurn=4000, nRoadLimitSpeed=100)
  RS = N(leadsLeft=[], leadsRight=[N(yRel=-8.0, dPath=-3.5, dRel=50.0, vLead=25.0)], leadOne=N(status=False))
  try:
    d = _dh()
    out = [_step(d, _cs()) for _ in range(80)]
    assert "laneRight" not in out and d.k9_noo.log.endswith(":FAR")
    d = _dh()
    d.right.dist_to_edge = d.right.dist_to_edge_far = 9.0
    d.right.dist_to_edge_far = 7.0                    # 먼 쪽이 좁으면 증거 아님
    out = [_step(d, _cs()) for _ in range(100)]
    assert "laneRight" not in out
  finally:
    CM, RS = saved, rs_saved


def test_hand_notice_does_not_leak(monkeypatch):
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  monkeypatch.setattr(dh, "target_front_clear", lambda rs, left: True)
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: False))
  global CM
  d = _dh()
  out = [_step(d, _cs(torque=-1.0, pressed=True)) for _ in range(24)]
  assert "laneRight" in out and d.k9_noo.hand_notice_t > 0
  saved = CM
  try:
    CM = N(atcType="none", xDistToTurn=0, nRoadLimitSpeed=100)
    _step(d, _cs())
    assert d.k9_noo.hand_notice_t == 0.0
  finally:
    CM = saved


def test_edge_evidence_restarts_after_lane_change(monkeypatch):
  """도로 끝 폭 증거: 차로를 옮기는 중엔 0, 옮긴 뒤 다시 1초(교차검증 3차)."""
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  monkeypatch.setattr(dh, "target_front_clear", lambda rs, left: True)
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: False))
  global CM
  saved, CM = CM, N(atcType="fork right prepare", xDistToTurn=4000, nRoadLimitSpeed=100)
  try:
    d = _dh()
    d.right.dist_to_edge = d.right.dist_to_edge_far = 9.0
    for _ in range(30):
      _step(d, _cs())
    assert d._k9_noo_edge_t >= 1.0
    d.lane_change_state = dh.LaneChangeState.laneChangeStarting
    _step(d, _cs())
    assert d._k9_noo_edge_t == 0.0 and d.k9_noo.beyond_t == 0.0
    d.lane_change_state = dh.LaneChangeState.off
    _step(d, _cs())
    assert d.k9_noo.beyond_t == 0.0                  # 옮긴 직후 한 번으로는 증거 안 됨
  finally:
    CM = saved
