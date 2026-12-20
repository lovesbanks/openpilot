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
