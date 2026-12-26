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
    assert not any(out) and not d.k9_noo.notice and d.k9_noo.log.endswith(":LAMP")   # 12-25 진욱님: 왼쪽 분기는 깜빡이를 켰을 때만
    assert not any(_step(d, _cs()) for _ in range(200))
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


def test_no_hand_starts_without_waiting(monkeypatch):
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  monkeypatch.setattr(dh, "target_front_clear", lambda rs, left: True)
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: False))
  d = _dh()
  out = [_step(d, _cs()) for _ in range(70)]
  assert 18 <= out.index("laneRight") <= 22 and out.count("laneRight") == 1      # 1초 확인 뒤 바로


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


def test_works_the_same_with_cruise_cancelled(monkeypatch):
  """K9(12-22 진욱님): 오토크루즈를 취소해도 켜졌을 때와 똑같이 작동. 핸들 보조가 꺼졌거나 반대쪽으로 밀면 시작 안 함."""
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  monkeypatch.setattr(dh, "target_front_clear", lambda rs, left: True)
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: False))

  def run(cancel, n=70, lat=True, **k):
    c, d = _cs(**k), _dh()
    c.cruiseCancelState = cancel
    return ["laneRight" == d._k9_noo_observe(c, CM, RS, lat, False) for _ in range(n)]

  on, off = run(False), run(True)
  assert on == off and 18 <= off.index(True) <= 22                    # 1초 확인 뒤 바로
  assert run(True, torque=-1.0, pressed=True) == run(False, torque=-1.0, pressed=True)
  assert not any(run(True, 200, torque=1.0, pressed=True))            # 반대쪽(왼쪽) 힘
  assert not any(run(True, 200, lat=False))                           # 핸들 보조 꺼짐


def test_notice_is_shown_when_cruise_is_off():
  """시작 알림은 오토크루즈가 꺼진 상태(selfdrived disabled)에서도 화면·소리로 나와야 함."""
  from openpilot.cereal import log
  from openpilot.selfdrive.selfdrived.events import EVENTS, ET
  from openpilot.selfdrive.selfdrived.state import StateMachine
  shown_when_disabled = StateMachine().current_alert_types
  name = log.OnroadEvent.EventName
  for ev in (name.k9NooLeft, name.k9NooRight):
    types = [t for t in EVENTS[ev] if t in shown_when_disabled]
    assert types == [ET.PERMANENT]
    assert EVENTS[ev][ET.PERMANENT].audible_alert != 0


def _full(monkeypatch, torque_after=None, frames=99, atc="fork right prepare"):
  """update() 전체를 돌려 NOO 요청 → 차선변경 시작 → (반대쪽 힘) 을 확인."""
  from openpilot.cereal import log
  S, D = log.LaneChangeState, log.LaneChangeDirection
  h = DesireHelper()
  h.k9ExitOnly = False
  h._update_params_periodic = lambda: None
  h._process_sides = lambda *a: None
  h._check_desire_state = lambda *a: None
  h.laneChangeNeedTorque = h.laneChangeBsd = h.laneLineCheck = 0
  s = h.right
  s.lane_available = s.lane_change_available_geom = s.lane_change_available = True
  s.edge_available = s.side_object_detected = False
  s.dist_to_edge_far, s.bsd_hold_counter, s.lane_line_info_mod = 2.0, 0, 0
  s.lane_line_info_edge_detect = s.lane_change_available_released = s.lane_available_trigger = s.lane_appeared = False
  s.lane_exist_count.counter = 40
  req = iter([None] * 5 + ["laneRight"])
  h._k9_noo_observe = lambda *a: next(req, None)
  cm = N(atcType=atc, carrotCmdIndex=0, carrotCmd="", carrotArg="", xDistToTurn=1500, nRoadLimitSpeed=100)
  out = []
  for i in range(60):
    t = torque_after if torque_after is not None and 25 <= i < 25 + frames else 0.0
    cs = N(canValid=True, leftBlinker=False, rightBlinker=False, vEgo=25.0, aEgo=0.0, trailerConnected=False, cruiseCancelState=True,
           brakePressed=False, steeringTorque=t, steeringPressed=t != 0.0, steeringAngleDeg=0.0, leftBlindspot=False, rightBlindspot=False)
    h.update(cs, N(), True, 0.5, cm, N())
    out.append(h.lane_change_state)
  return out, S, D, h


def test_noo_move_runs_and_opposite_torque_aborts_when_cancelled(monkeypatch):
  out, S, D, h = _full(monkeypatch)
  assert out[24] == S.laneChangeStarting and out[-1] == S.laneChangeStarting
  out, S, D, h = _full(monkeypatch, torque_after=1.0)       # 오른쪽으로 가는 중 왼쪽(양수)으로 밂
  assert out[24] == S.laneChangeStarting and all(x == S.off for x in out[29:])
  assert h.lane_change_direction == D.none and h.k9_noo.cool_t > 0
  out, S, D, h = _full(monkeypatch, torque_after=-1.0)      # 같은 쪽으로 미는 힘은 멈추지 않음
  assert out[-1] == S.laneChangeStarting
  out, S, D, h = _full(monkeypatch, torque_after=1.0, frames=2)   # 0.1초 스친 힘은 무시
  assert out[-1] == S.laneChangeStarting


def test_opposite_push_during_alert_cools_and_pre_state_does_not_eat_confirm(monkeypatch):
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  from openpilot.cereal import log
  monkeypatch.setattr(dh, "target_front_clear", lambda rs, left: True)
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: False))
  d = _dh()
  assert any(_step(d, _cs()) for _ in range(30)) and d.k9_noo.notice
  _step(d, _cs(torque=1.0, pressed=True), 5)
  assert not any(_step(d, _cs()) for _ in range(180))     # 9초 동안 다시 시작 안 함
  d = _dh()
  d.lane_change_state = log.LaneChangeState.preLaneChange
  _step(d, _cs(), 60)
  assert not d.k9_noo.notice and not d.k9_noo.start
  d.lane_change_state = log.LaneChangeState.off
  out = [(_step(d, _cs()), d.k9_noo.notice) for _ in range(70)]
  i = [x[0] for x in out].index("laneRight")
  assert 18 <= i <= 22 and all(x[1] for x in out[i:i + 38])   # 대기가 풀린 뒤 1초 확인을 처음부터, 알림은 시작부터 약 2초


def test_atc_cancel_by_opposite_push_also_rests(monkeypatch):
  """분기 단계(ATC)에서 반대로 짧게 밀어 멈춰도 NOO가 1초 만에 다시 옮기지 않아야 함(교차검증 12-22)."""
  out, S, D, h = _full(monkeypatch, torque_after=1.0, frames=2, atc="fork right")
  assert out[24] == S.laneChangeStarting and S.off in out[25:]
  assert h.k9_noo.cool_t >= 9.0


def test_no_start_after_driver_moves_away_from_fork(monkeypatch):
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  from openpilot.cereal import log
  monkeypatch.setattr(dh, "target_front_clear", lambda rs, left: True)
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: False))
  d = _dh()
  d.lane_change_state, d.lane_change_direction = log.LaneChangeState.laneChangeStarting, log.LaneChangeDirection.left
  _step(d, _cs(), 60)
  d.lane_change_state, d.lane_change_direction = log.LaneChangeState.off, log.LaneChangeDirection.none
  assert not any(_step(d, _cs()) for _ in range(190))      # 끝난 뒤 9.5초
  assert any(_step(d, _cs()) for _ in range(40))


def test_oncoming_left_lane_blocks_start_unless_pushed(monkeypatch):
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  monkeypatch.setattr(dh, "target_front_clear", lambda rs, left: True)
  monkeypatch.setattr(DesireHelper, "_is_last_lane", staticmethod(lambda side: False))
  cm = N(atcType="atc left", xDistToTurn=1800, nRoadLimitSpeed=100)   # 왼쪽 분기(fork left)는 12-25부터 깜빡이로만

  def run(d, cs, n=60):
    return any(d._k9_noo_observe(cs, cm, RS, True, False) for _ in range(n))

  d = _dh(); d._k9_onc_t = 5.0
  assert not run(d, _cs()) and d.k9_noo.cool_t == 0.0      # 시작·알림·쉬는 시간 없음
  d._k9_onc_t = 0.0
  assert run(d, _cs())
  d = _dh(); d._k9_onc_t = 5.0
  assert run(d, _cs(torque=1.0, pressed=True))             # 왼쪽으로 밀면 운전자 뜻


def test_alert_only_while_really_moving_that_way():
  from openpilot.cereal import log
  S, D = log.LaneChangeState, log.LaneChangeDirection
  d = _dh()
  d.k9_noo.notice, d.k9_noo.side = True, 'R'
  for st, di, want in ((S.off, D.none, False), (S.preLaneChange, D.none, False), (S.laneChangeStarting, D.right, True),
                       (S.laneChangeFinishing, D.right, True), (S.laneChangeStarting, D.left, False)):
    d.lane_change_state, d.lane_change_direction = st, di
    assert d._k9_noo_alert() is want
  d.k9NooMode, d.lane_change_state, d.lane_change_direction = 1, S.laneChangeStarting, D.right
  assert not d._k9_noo_alert()
