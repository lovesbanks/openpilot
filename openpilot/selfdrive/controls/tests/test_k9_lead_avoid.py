"""K9 느린 앞차 추월 판단(lead_avoid) 시험 (2026-12-19)."""
from dataclasses import replace

from openpilot.selfdrive.controls.lib.desire_lib.lead_avoid import AvoidConfig, AvoidInput, LeadAvoidJudge, KPH

DT = 0.05


def base(**kw):
  x = AvoidInput(dt=DT, v_ego=90 * KPH, v_cruise=110 * KPH, road_limit_kph=100, dist_to_turn_m=99999.0, v_turn=99.0,
                 lead_status=True, lead_drel=50.0, lead_vlead=70 * KPH, lead_prob=0.9,
                 left_ok=True, left_dashed=True, right_dashed=True, left_lead_status=False, left_lead_drel=0.0,
                 left_lead_vlead=0.0, right_ok=True, lane_change_idle=True, lane_change_done=False, driver_override=False)
  return replace(x, **kw)


def run(j, x, sec):
  """처음 나온 요청 방향을 돌려주고, 그때의 판단 이유를 j.first_reason 에 남긴다."""
  out = None
  j.first_reason = ''
  for _ in range(int(sec / DT)):
    o = j.update(x)
    if o and out is None:
      out, j.first_reason = o, j.reason
  return out


def test_slow_lead_overtakes_left():
  j = LeadAvoidJudge(AvoidConfig(mode=4))
  assert run(j, base(), 10.0) == 'laneLeft'
  assert j.first_reason == 'slow:laneLeft'


def test_reference_is_road_limit_not_higher_cruise():
  # 설정 110이지만 제한 80: 앞차 70은 제한보다 10만 느림 → 추월 안 함(제한속도 넘는 추월 금지)
  j = LeadAvoidJudge(AvoidConfig(mode=4))
  assert run(j, base(road_limit_kph=90, lead_vlead=75 * KPH), 12.0) is None


def test_no_overtake_within_2km_of_exit():
  j = LeadAvoidJudge(AvoidConfig(mode=4))
  assert run(j, base(dist_to_turn_m=1800.0), 12.0) is None
  assert j.reason == 'near_turn'


def test_return_after_passing():
  j = LeadAvoidJudge(AvoidConfig(mode=4))
  assert run(j, base(), 10.0) == 'laneLeft'
  j.update(base(lane_change_idle=False))
  j.update(base(lane_change_done=True))
  # 우리 100, 앞차 70 → 50m 뒤에서 50m 앞서려면 100m / 8.3m/s ≈ 12초
  assert run(j, base(v_ego=100 * KPH), 16.0) == 'laneRight'
  assert j.first_reason == 'return:laneRight'


def test_cancel_when_lead_keeps_pace():
  j = LeadAvoidJudge(AvoidConfig(mode=4))
  assert run(j, base(), 10.0) == 'laneLeft'
  j.update(base(lane_change_idle=False))
  j.update(base(lane_change_done=True))
  # 앞차가 같이 빨라져 차이가 줄지 않음(우리 72, 추월 시작 때 앞차 70) → 15초 뒤 취소하고 복귀
  assert run(j, base(v_ego=72 * KPH), 16.0) == 'laneRight'
  assert j.first_reason == 'cancel:laneRight'


def test_overtake_accel_tag_parse():
  # 종방향 계획이 읽는 형식: " |K9OT:<제한속도>:<가속x0.01>"
  log = "L:ALC=1 |K9OT:110:120 |K9NOO:L:900:OK"
  lim, acc = log.split(" |K9OT:", 1)[1].split(" |", 1)[0].split(":")[:2]
  assert (int(lim), int(acc) * 0.01) == (110, 1.2)


def test_keeps_passing_when_more_slow_cars_in_right_lane():
  j = LeadAvoidJudge(AvoidConfig(mode=4))
  assert run(j, base(), 10.0) == 'laneLeft'
  j.update(base(lane_change_idle=False))
  j.update(base(lane_change_done=True))
  # 첫 차는 지났지만 오른쪽 차로 60m 앞에 시속 75 차가 또 있음 → 복귀하지 않음
  more = base(v_ego=100 * KPH, right_lead_status=True, right_lead_drel=60.0, right_lead_vlead=75 * KPH)
  assert run(j, more, 16.0) is None
  # 그 차도 지나 오른쪽 앞이 비면 복귀
  assert run(j, base(v_ego=100 * KPH), 2.0) == 'laneRight'


def passing(**kw):
  """왼쪽 추월을 끝내고 왼쪽 차로에 있는 상태."""
  j = LeadAvoidJudge(AvoidConfig(mode=4))
  assert run(j, base(), 10.0) == 'laneLeft'
  j.update(base(lane_change_idle=False))
  j.update(base(lane_change_done=True, lane_change_dir='laneLeft', **kw))
  assert j.ret['phase'] == 'passing'
  return j


FAST = dict(v_ego=100 * KPH, lead_status=False)


def test_brief_touch_does_not_forget_return():
  for sec, want in ((0.05, 'laneRight'), (0.9, 'laneRight'), (1.05, None)):
    j = passing()
    run(j, base(**FAST), 2.0)
    run(j, base(driver_override=True, **FAST), sec)
    assert run(j, base(**FAST), 20.0) == want, sec
  j = passing()                       # 스친 것이 여러 번이어도 더하지 않음
  for _ in range(4):
    run(j, base(driver_override=True, **FAST), 0.5); run(j, base(**FAST), 0.5)
  assert run(j, base(**FAST), 20.0) == 'laneRight'
  j = passing()                       # 손이 닿아 있는 동안에는 복귀를 시작하지 않음
  run(j, base(**FAST), 11.5)
  assert run(j, base(driver_override=True, **FAST), 0.9) is None


def test_already_returned_does_not_move_again():
  j = passing()
  run(j, base(**FAST), 2.0)
  run(j, base(lane_change_idle=False, **FAST), 5.0)
  j.update(base(lane_change_done=True, lane_change_dir='laneRight', **FAST))
  assert j.ret is None and run(j, base(**FAST), 200.0) is None
  j = passing()                       # 왼쪽으로 한 번 더 간 것은 복귀가 아님
  j.update(base(lane_change_done=True, lane_change_dir='laneLeft', **FAST))
  assert run(j, base(**FAST), 20.0) == 'laneRight'


def test_no_keep_passing_near_right_exit():
  slow = dict(right_lead_status=True, right_lead_drel=60.0, right_lead_vlead=75 * KPH, **FAST)
  j = passing()
  assert run(j, base(dist_to_turn_m=5000.0, **slow), 16.0) is None          # 멀면 지금처럼 계속 추월
  assert run(j, base(dist_to_turn_m=1900.0, exit_right=True, **slow), 1.0) == 'laneRight'    # 2km 안이면 돌아감
  j = passing()
  assert run(j, base(dist_to_turn_m=1900.0, **slow), 16.0) is None   # 왼쪽 분기·톨게이트면 오른쪽으로 서두르지 않음
  j = passing()
  assert run(j, base(dist_to_turn_m=1900.0, exit_right=True, **{**slow, 'right_ok': False}), 16.0) is None   # 옆이 막혔으면 기다림


def test_blocked_return_is_retried_and_aborted_overtake_is_cleared():
  j = passing()
  n, stopped = 0, None
  for _ in range(int(600 / DT)):                                            # 10분 내내 막혀 있음
    n += bool(j.update(base(**FAST)))
  assert 3 <= n <= 10 and j.ret is None                                     # 끝없이 되풀이하지 않음(3분 한도)
  j = passing()
  run(j, base(right_ok=False, **FAST), 60.0)
  assert run(j, base(right_ok=False, v_ego=100 * KPH, lead_drel=150.0, lead_vlead=0.0), 5.0) == 'laneLeft'   # 추월 중에도 정지 차량 회피
  j = passing()                                                             # 요청했지만 움직이기 전에 막힘 → 다시
  run(j, base(**FAST), 11.9)
  while j.ret['phase'] != 'returning':
    j.update(base(**FAST))
  j.update(base(lane_change_idle=False, **FAST)); j.update(base(**FAST))
  assert j.ret['phase'] == 'passing' and run(j, base(**FAST), 11.0) == 'laneRight'
  j.update(base(lane_change_idle=False, lane_change_moving=True, **FAST)); j.update(base(**FAST))
  assert j.ret is None and j.slow_cool == 0.0                               # 돌아오다 멈춘 것은 다시 하지 않음
  j = LeadAvoidJudge(AvoidConfig(mode=4))
  assert run(j, base(), 10.0) == 'laneLeft'
  run(j, base(lane_change_idle=False), 1.0)
  j.update(base())                                                          # 끝나지 않고 취소됨
  assert j.ret is None and j.slow_cool > 25.0 and j.cooldown == 0.0
  j = passing()
  for _ in range(19):
    j.manual(DT)
  assert j.ret is not None
  j.manual(DT)
  assert j.ret is None                                                      # 핸들 보조를 끄고 1초 넘게 직접 운전
  j = passing()                                                             # 요청 뒤 손을 1초 대면 요청도 거둠
  while j.ret['phase'] != 'returning':
    j.update(base(**FAST))
  run(j, base(driver_override=True, **FAST), 1.1)
  assert j.ret is None and j.pending is None and run(j, base(**FAST), 100.0) is None


def _helper(phase='passing'):
  from types import SimpleNamespace as N
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
  d = DesireHelper()
  d.k9LeadAvoidMode, d.k9OvertakeBusBlock = 4, 0
  d.k9_lead_avoid.ret = {'phase': phase, 'dir': 'laneLeft', 'gap': 0.0, 'vlead': 20.0, 't': 0.0, 'wait': 0.0}
  cs = N(vEgo=27.0, vCruise=100.0, steeringPressed=False, steeringTorque=0.0, brakePressed=False, leftBlinker=False, rightBlinker=False,
         leftBlindspot=False, rightBlindspot=False)
  cm = N(xDistToTurn=1500, xTurnInfo=4, vTurnSpeed=0, nRoadLimitSpeed=100, atcType='fork right prepare')
  rs = N(leadsLeft=[], leadsRight=[], leadOne=N(status=False, dRel=0.0, vLead=0.0, modelProb=0.0))
  return d, lambda lat=True: d._k9_lead_avoid(cs, cm, rs, lat, 0)


def test_helper_reports_change_end_and_drops_prompt():
  from openpilot.cereal import log
  S, D = log.LaneChangeState, log.LaneChangeDirection
  for states, crossed, gone in (((S.laneChangeStarting, S.laneChangeFinishing, S.off), True, True),
                                ((S.laneChangeStarting, S.laneChangeFinishing, S.preLaneChange), True, True),   # 깜빡이가 켜진 채 끝남
                                ((S.laneChangeStarting, S.off), True, True),                                    # 넘은 뒤 취소
                                ((S.laneChangeStarting, S.off), False, False)):                                 # 넘기 전에 취소
    d, step = _helper()
    for st in states:
      d.lane_change_state = st
      d.lane_change_direction = D.right if st in (S.laneChangeStarting, S.laneChangeFinishing) else D.none
      d.crossing.since = 0.5 if crossed else -1.0
      step()
      assert not d.k9AvoidLog.startswith('K9AV:ERR')
    assert (d.k9_lead_avoid.ret is None) is gone, states
  d, step = _helper()                        # 끝나는 순간 핸들 보조가 잠깐 끊겨도 끝남을 잊지 않음
  for st, lat in ((S.laneChangeFinishing, True), (S.off, False), (S.off, True)):
    d.lane_change_state, d.lane_change_direction = st, D.right if st == S.laneChangeFinishing else D.none
    step(lat)
  assert d.k9_lead_avoid.ret is None
  d, step = _helper('returning')             # 복귀 알림 중 핸들 보조를 1초 넘게 끄면 알림도 거둠
  d.k9_lead_avoid.pending, d.k9Prompt, d._k9_prompt_frames = 'laneRight', 'return:laneRight', 160
  for _ in range(25):
    step(False)
  assert d._k9_prompt_frames == 0 and d.k9_lead_avoid.pending is None


def test_rejected_overtake_does_not_return_again():
  j = LeadAvoidJudge(AvoidConfig(mode=4))
  assert run(j, base(), 10.0) == 'laneLeft'
  run(j, base(lane_change_idle=False, lane_change_moving=True), 3.0)
  j.update(base(lane_change_done=True, lane_change_dir='laneLeft', lane_change_cancelled=True))
  assert j.ret is None and run(j, base(**FAST), 200.0) is None


def test_return_retry_does_not_block_stopped_car():
  stop = base(v_ego=100 * KPH, lead_drel=150.0, lead_vlead=0.0)
  j = passing()
  run(j, base(right_ok=False, **FAST), 62.0)
  assert run(j, base(**FAST), 1.0) == 'laneRight' and j.pending == 'laneRight'
  assert run(j, stop, 1.5) == 'laneLeft' and j.first_reason == 'stopped:laneLeft'      # 복귀 대기 중에도 먼저
  j = passing()
  run(j, base(right_ok=False, **FAST), 62.0)
  run(j, base(**FAST), 11.0)                                                            # 복귀가 10초 만에 만료
  assert j.cooldown == 0.0 and run(j, stop, 1.5) == 'laneLeft'
  j = passing()                                                                         # 왼쪽으로 한 번 더 옮긴 뒤에도 막힌 복귀는 재시도
  run(j, base(lane_change_idle=False, lane_change_moving=True, **FAST), 3.0)
  j.update(base(lane_change_done=True, lane_change_dir='laneLeft', **FAST))
  assert run(j, base(**FAST), 15.0) == 'laneRight'
  j.update(base(lane_change_idle=False, **FAST)); j.update(base(**FAST))
  assert j.ret is not None and j.ret['phase'] == 'passing'


def test_helper_exit_side_and_stale_done():
  from openpilot.cereal import log
  d, step = _helper()
  seen = []
  orig = d.k9_lead_avoid.update
  d.k9_lead_avoid.update = lambda x: (seen.append(x), orig(x))[1]
  cm = step.__closure__[[c for c in step.__code__.co_freevars].index('cm')].cell_contents
  for turn, dist, jt, js, jd, want in ((4, 1500, 0, 0, 0, True), (4, 1500, 2, 0, 800, True), (4, 1500, 1, 1, 800, True), (4, 3000, 2, 0, 800, False),
                                       (3, 1500, 0, 0, 0, False), (7, 1500, 0, 0, 0, False), (-1, 0, 1, 2, 900, True)):
    cm.xTurnInfo, cm.xDistToTurn, cm.vehicleNaviJunctionType, cm.vehicleNaviJunctionSide, cm.vehicleNaviJunctionDistance = turn, dist, jt, js, jd
    step()
    assert seen[-1].exit_right is want, (turn, dist, jt, js, jd)
  d._k9_prev_lc = log.LaneChangeState.laneChangeFinishing
  for _ in range(30):
    step(False)
  step()
  assert not seen[-1].lane_change_done


STOPPED = dict(v_ego=80 * KPH, lead_vlead=0.0, lead_drel=100.0, lead_status=True)


def test_tunnel_stops_overtake_but_not_stopped_car():
  j = LeadAvoidJudge(AvoidConfig(mode=4))
  assert run(j, base(tunnel=True), 20.0) is None and j.ret is None          # 터널 안 새 추월 없음
  assert run(j, base(**STOPPED, tunnel=True), 3.0) == 'laneLeft' and j.first_reason.startswith('stopped:')
  j = passing()
  assert run(j, base(**FAST, tunnel=True), 200.0) is None and j.ret['phase'] == 'passing'   # 복귀는 기다리고 잊지 않음
  j.cooldown = 0.0
  assert run(j, base(**STOPPED, tunnel=True), 3.0) and j.first_reason.startswith('stopped:')  # 추월 뒤에도 정지 차량은 피함
  j = passing()
  run(j, base(**FAST, tunnel=True), 60.0)
  assert run(j, base(**FAST), 3.0) == 'laneRight' and j.first_reason.startswith('return:')  # 나오면 돌아감


def test_tunnel_entry_drops_waiting_requests():
  j = LeadAvoidJudge(AvoidConfig(mode=4))
  assert run(j, base(), 10.0) == 'laneLeft'                                  # 추월 요청이 기다리는 중 터널 진입
  assert run(j, base(**STOPPED, tunnel=True), 3.0) == 'laneLeft' and j.first_reason.startswith('stopped:')
  j = passing()
  assert run(j, base(**FAST), 60.0) == 'laneRight' and j.ret['phase'] == 'returning'
  j.update(base(**FAST, tunnel=True))
  assert j.pending is None and j.ret['phase'] == 'passing'
  j = passing()
  j.cooldown = 0.0
  assert sum(bool(j.update(base(**STOPPED, tunnel=True))) for _ in range(int(3.0 / DT))) == 1   # 정지 차량 요청은 거두지 않음(한 번만 냄)


def test_wide_margin_before_return():
  """12-27 진욱님 "넉넉히 추월해서 거리 벌리고 들어가": 70m."""
  for gap, want in ((-60.0, None), (-69.0, None), (-71.0, 'laneRight')):
    j = LeadAvoidJudge(AvoidConfig(mode=4))
    run(j, base(lead_status=False), 9.0)
    j.ret = {'phase': 'passing', 'dir': 'laneLeft', 'gap': gap, 'vlead': 90 * KPH, 't': 0.0, 'wait': 0.0}
    assert j.update(base(lead_status=False)) == want, gap


def test_local_road_ignores_cars_stopped_at_a_light():
  stop = dict(v_ego=80 * KPH, lead_drel=110.0, lead_vlead=0.0)
  for local, want in ((False, 'laneLeft'), (True, None)):
    j = LeadAvoidJudge(AvoidConfig(mode=4, lever=True))
    run(j, base(lead_status=False), 9.0)
    assert run(j, base(local_road=local, **stop), 3.0) == want
  j = LeadAvoidJudge(AvoidConfig(mode=4, lever=True))
  assert run(j, base(local_road=True, cross_near=True), 20.0) is None        # 교차로 앞에서는 권하지 않음
  assert j.update(base(local_road=True, cross_near=True, blinker=True, lever_left=True)) == 'laneLeft'   # 직접 켜면 받음


def test_move_without_a_slow_lead_also_returns():
  """12-27 진욱님 "왼쪽 깜빡이 켜면 무조건 추월신호로 봐, 자동복귀도"."""
  for always, want in ((True, 'laneRight'), (False, None)):
    j = LeadAvoidJudge(AvoidConfig(mode=4, lever=True, lever_always=True, always_return=always))
    free = dict(lead_status=False)
    run(j, base(**free), 9.0)
    lit = dict(blinker=True, lever_left=True, **free)
    assert j.update(base(**lit)) == 'laneLeft'
    run(j, base(lane_change_idle=False, lane_change_moving=True, **lit), 3.0)
    j.update(base(lane_change_done=True, lane_change_dir='laneLeft', **lit))
    assert run(j, base(**free), 12.0) is None                                 # 바로 돌아가지 않음
    assert run(j, base(**free), 6.0) == want
