"""K9(12-22) ssikssik 포크에서 가져온 것: 옮길 차로 간격 확인, 미리 추월, 속도별 조향비, 옆가속·저크 한도, 커브 진입 선행 조향."""
from types import SimpleNamespace as NS
import pytest
from openpilot.selfdrive.controls.lib.desire_lib.k9_gap import target_gap_clear
from openpilot.selfdrive.controls.lib.desire_lib.lead_avoid import AvoidConfig, AvoidInput, LeadAvoidJudge
from openpilot.selfdrive.controls.lib.steer_ratio import resolve_vehicle_model_steer_ratio
from openpilot.selfdrive.controls.lib import drive_helpers as dh

KPH = 1 / 3.6
OK = NS(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False)


def _radar(left=(), right=(), err=OK):
  mk = lambda t: NS(status=True, dRel=t[0], vRel=t[1], vLead=27.0 + t[1])   # noqa: E731
  none = NS(status=False, dRel=0.0, vRel=0.0, vLead=0.0)
  return NS(leadsLeft=[mk(t) for t in left], leadsRight=[mk(t) for t in right], leadLeft=none, leadRight=none, radarErrors=err)


def _model(leads=()):
  line = lambda y: NS(y=[y])   # noqa: E731
  return NS(laneLines=[line(-5.4), line(-1.8), line(1.8), line(5.4)],
            leadsV3=[NS(prob=p, x=[x], y=[y], v=[v]) for p, x, y, v in leads])


def test_gap_radar_rules():
  v = 27.0                                              # 시속 97: 필요한 앞 간격 max(25, 32.4) = 32.4m
  assert target_gap_clear(_radar(), _model(), v, True)
  assert not target_gap_clear(_radar(left=[(30.0, 0.0)]), _model(), v, True)       # 앞차가 32.4m 안
  assert target_gap_clear(_radar(left=[(40.0, 0.0)]), _model(), v, True)
  assert not target_gap_clear(_radar(left=[(40.0, -4.0)]), _model(), v, True)      # 3초 뒤 28m
  assert not target_gap_clear(_radar(left=[(60.0, -13.0)]), _model(), v, True)     # 따라잡는 시간 4.6초
  assert target_gap_clear(_radar(left=[(80.0, -13.0)]), _model(), v, True)         # 65m 밖 + 3초 뒤 41m
  assert not target_gap_clear(_radar(left=[(0.0, 0.0)]), _model(), v, True)        # 바로 옆
  assert not target_gap_clear(_radar(left=[(-10.0, -3.0)]), _model(), v, True)     # 바로 뒤
  assert not target_gap_clear(_radar(left=[(-20.0, 0.0)]), _model(), v, True)      # 뒤 20m, 멀어지지 않음
  assert target_gap_clear(_radar(left=[(-20.0, -2.0)]), _model(), v, True)         # 뒤 20m, 멀어지는 중
  assert target_gap_clear(_radar(left=[(-30.0, 3.0)]), _model(), v, True)          # 25m 밖(사각지대 경고가 맡음)
  assert target_gap_clear(_radar(right=[(10.0, 0.0)]), _model(), v, True)          # 반대쪽 차는 상관없음
  assert not target_gap_clear(_radar(right=[(10.0, 0.0)]), _model(), v, False)
  bad = NS(canError=False, radarFault=True, wrongConfig=False, radarUnavailableTemporary=False)
  assert not target_gap_clear(_radar(err=bad), _model(), v, True)                  # 레이더 오류면 안 옮김
  assert not target_gap_clear(None, _model(), v, True)                             # 자료가 없으면 안 옮김
  assert target_gap_clear(_radar(left=[(26.0, 0.0)]), _model(), 10.0, True)        # 느릴 때는 25m


def test_gap_camera_cross_check():
  v = 27.0
  assert not target_gap_clear(_radar(), _model([(0.9, 20.0, -3.6, 27.0)]), v, True)     # 카메라만 본 왼쪽 차로 앞차
  assert target_gap_clear(_radar(), _model([(0.9, 20.0, -3.6, 27.0)]), v, False)        # 오른쪽으로 갈 때는 상관없음
  assert target_gap_clear(_radar(), _model([(0.9, 20.0, 0.0, 27.0)]), v, True)          # 내 차로 앞차
  assert target_gap_clear(_radar(), _model([(0.2, 20.0, -3.6, 27.0)]), v, True)         # 확신이 낮은 것은 무시
  assert not target_gap_clear(_radar(), _model([(0.9, 20.0, 3.6, 27.0)]), v, False)
  assert target_gap_clear(_radar(), None, v, True)                                      # 모델 자료가 없으면 레이더만


def _x(**kw):
  d = dict(dt=0.05, v_ego=100 * KPH, v_cruise=110 * KPH, road_limit_kph=110, dist_to_turn_m=99999.0, v_turn=99.0,
           lead_status=True, lead_drel=110.0, lead_vlead=85 * KPH, lead_prob=0.9, left_ok=True, left_dashed=True, right_dashed=True,
           left_lead_status=False, left_lead_drel=0.0, left_lead_vlead=0.0, right_ok=True, lane_change_idle=True,
           lane_change_done=False, driver_override=False)
  d.update(kw)
  return AvoidInput(**d)


def test_early_overtake_needs_the_same_radar_car():
  j = LeadAvoidJudge(AvoidConfig(mode=4, fast_margin=20 * KPH))
  _run(j, _x(lead_status=False), 8.0)
  out = None
  for i in range(60):                                    # 0.5초마다 레이더 물체 번호가 바뀜 → 0.8초를 못 채움
    out = j.update(_x(lead_track=i // 10)) or out
  assert out is None


def test_gap_camera_uses_lane_position_at_the_lead():
  """왼쪽 커브: 60m 앞 내 차로 앞차는 옆으로 3.6m 치우쳐 보이지만 차선도 같이 휘어 있으므로 옆 차로 차로 세지 않음."""
  xs = [0.0, 30.0, 60.0, 90.0]
  line = lambda y0: NS(x=xs, y=[y0, y0 - 0.9, y0 - 3.6, y0 - 8.1])   # noqa: E731  왼쪽(-)으로 휘는 차선
  m = NS(laneLines=[line(-5.4), line(-1.8), line(1.8), line(5.4)], leadsV3=[NS(prob=0.9, x=[60.0], y=[-3.6], v=[14.0])])
  assert target_gap_clear(_radar(), m, 27.0, True)       # 내 차로 앞차(느려도 옆 차로 확인과 상관없음)
  m.leadsV3 = [NS(prob=0.9, x=[60.0], y=[-7.2], v=[14.0])]
  assert not target_gap_clear(_radar(), m, 27.0, True)   # 진짜 왼쪽 차로의 느린 차


def _run(j, x, sec):
  out = None
  for _ in range(int(sec / 0.05)):
    out = j.update(x) or out
  return out


def test_early_overtake_trigger():
  off = LeadAvoidJudge(AvoidConfig(mode=4))
  _run(off, _x(), 8.0)                                    # 점선 8초 확인이 끝난 상태로 만듦
  assert _run(off, _x(), 3.0) is None                     # 끔: 110m는 '막힌 상황'(90m)이 아니라 요청 없음
  on = LeadAvoidJudge(AvoidConfig(mode=4, fast_margin=20 * KPH))
  assert _run(on, _x(lead_status=False), 8.0) is None
  assert _run(on, _x(), 0.7) is None
  assert _run(on, _x(), 0.2) == 'laneLeft' and on.ret['phase'] == 'going'   # 0.8초
  for kw in (dict(lead_vlead=95 * KPH), dict(lead_radar=False), dict(lead_track=-1), dict(v_ego=70 * KPH),                   # 15km/h 차이: 미리 추월은 20부터
             dict(lead_drel=150.0), dict(lead_drel=20.0),
             dict(lead_alead=-2.5),                       # 앞차가 급감속 중
             dict(left_ok=False),
             dict(left_lead_status=True, left_lead_drel=60.0, left_lead_vlead=88 * KPH),   # 왼쪽도 느림
             dict(road_limit_kph=0)):                     # 도로 종류가 안 맞음(호출 쪽이 0을 넘김)
    j = LeadAvoidJudge(AvoidConfig(mode=4, fast_margin=20 * KPH))
    _run(j, _x(lead_status=False), 8.0)
    assert _run(j, _x(**kw), 3.0) is None, kw


def test_speed_based_steer_ratio():
  base = resolve_vehicle_model_steer_ratio(14.75, 100.0, 133.0)
  assert base == pytest.approx(13.3)
  assert resolve_vehicle_model_steer_ratio(14.75, 100.0, 133.0, 100.0, 30.0) == pytest.approx(13.3)      # 100 = 변화 없음
  assert resolve_vehicle_model_steer_ratio(14.75, 100.0, 133.0, 120.0, 40 * KPH) == pytest.approx(13.3)   # 시속 40 이하 그대로
  assert resolve_vehicle_model_steer_ratio(14.75, 100.0, 133.0, 120.0, 95 * KPH) == pytest.approx(13.3 * 1.1)
  assert resolve_vehicle_model_steer_ratio(14.75, 100.0, 133.0, 120.0, 200 * KPH) == pytest.approx(13.3 * 1.2)
  assert resolve_vehicle_model_steer_ratio(14.75, 100.0, 133.0, 80.0, 150 * KPH) == pytest.approx(13.3 * 0.8)
  for bad in (0.0, 40.0, 160.0, float('nan')):            # 범위 밖 값은 무시
    assert resolve_vehicle_model_steer_ratio(14.75, 100.0, 133.0, bad, 30.0) == pytest.approx(13.3)
  assert resolve_vehicle_model_steer_ratio(14.75, 80.0, 0.0, 120.0, 95 * KPH) == pytest.approx(11.8 * 1.1)


class P:
  def __init__(self, **kw):
    self.kw = kw

  def get_int(self, k):
    if k not in self.kw:
      raise KeyError(k)
    return self.kw[k]


def test_limits_default_is_unchanged_and_clamped():
  assert dh.read_lat_accel_limits(P(LatAccelMaxLow=45, LatAccelMaxHigh=30, LatJerkMax=50)) == (4.5, 3.0, 5.0)
  assert dh.read_lat_accel_limits(P()) == (4.5, 3.0, 5.0)                       # 키가 없으면 원래 상수
  assert dh.read_lat_accel_limits(P(LatAccelMaxLow=0, LatAccelMaxHigh=-3, LatJerkMax=0)) == (4.5, 3.0, 5.0)
  assert dh.read_lat_accel_limits(P(LatAccelMaxLow=500, LatAccelMaxHigh=500, LatJerkMax=500)) == (6.0, 4.0, 10.0)
  assert dh.read_lat_accel_limits(P(LatAccelMaxLow=1, LatAccelMaxHigh=1, LatJerkMax=1)) == (0.5, 0.5, 0.5)
  for v, prev, new in ((10.0, 0.0, 0.05), (20.0, 0.004, 0.02), (33.0, -0.001, -0.02), (27.0, 0.002, 0.0021)):
    assert dh.clip_curvature(v, prev, new, 0.0) == dh.clip_curvature(v, prev, new, 0.0, 4.5, 3.0, 5.0)
  a = dh.clip_curvature(20.0, 0.01, 0.02, 0.0)[0]
  b = dh.clip_curvature(20.0, 0.01, 0.02, 0.0, 4.5, 3.0, 8.0)[0]
  assert b > a                                            # 저크 한도를 올리면 한 주기에 더 많이 바뀜


def test_entry_lead():
  c = dh.EntryLeadCorrector(P(LatEntryLead=0))
  assert all(c.update(0.001 * i, 20.0, True) == 0.0 for i in range(60))        # 0이면 항상 0
  c = dh.EntryLeadCorrector(P(LatEntryLead=30))
  up = [c.update(0.0002 * i, 20.0, True) for i in range(60)]                    # 왼쪽 커브로 들어가는 중
  assert up[-1] > 0 and max(up) <= min(0.35 * 0.0002 * 59, 0.01) + 1e-9
  hold = [c.update(0.0002 * 59, 20.0, True) for _ in range(30)]                 # 일정한 커브
  assert hold[-1] == 0.0
  down = [c.update(0.0002 * (59 - i), 20.0, True) for i in range(30)]           # 빠져나오는 중
  assert all(x == 0.0 for x in down)
  c = dh.EntryLeadCorrector(P(LatEntryLead=30))
  neg = [c.update(-0.0002 * i, 20.0, True) for i in range(60)]
  assert neg[-1] < 0                                                             # 오른쪽 커브는 부호 반대
  c = dh.EntryLeadCorrector(P(LatEntryLead=30))
  assert all(c.update(0.0002 * i, 20.0, True, True) == 0.0 for i in range(60))   # 차선변경·깜빡이·핸들 조작 중
  assert all(c.update(0.0002 * i, 5.0, True) == 0.0 for i in range(60, 90))      # 느릴 때(시속 29 미만)
  c = dh.EntryLeadCorrector(P(LatEntryLead=5000))
  assert c._read_lead_time() == 0.5                                              # 설정 한도
  c = dh.EntryLeadCorrector(P())
  assert c._read_lead_time() == 0.0
