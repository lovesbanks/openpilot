"""K9OvertakeLever: 왼쪽 깜빡이를 켜면 상황을 보고 추월, 복귀는 깜빡이 없이 스스로."""
from types import SimpleNamespace as NS

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.desire_lib.lead_avoid import AvoidConfig, LeadAvoidJudge
from openpilot.selfdrive.controls.tests.test_k9_auto_blinker import _ov, _ov_run
from openpilot.selfdrive.controls.tests.test_k9_lead_avoid import FAST, KPH, base, run

LIT = dict(blinker=True, lever_left=True)
NEAR = dict(lead_vlead=90 * KPH)          # 제한 100보다 10 느림: 스스로 추월하는 기준(15)에는 못 미침


def judge(**kw):
  return LeadAvoidJudge(AvoidConfig(mode=4, lever=True, **kw))


def ready(**kw):
  j = judge()
  run(j, base(**{**NEAR, **kw}), 9.0)     # 왼쪽 점선 8초
  return j


def test_blinker_starts_overtake_only_when_clear():
  assert ready().ret is None
  assert ready().update(base(**NEAR, **LIT)) == 'laneLeft'
  assert ready().update(base(**NEAR, blinker=True)) is None                                   # 오른쪽 깜빡이·비상등
  for bad in (dict(left_ok=False), dict(dist_to_turn_m=1500.0), dict(road_limit_kph=60), dict(tunnel=True), dict(v_turn=10.0),
              dict(driver_override=True), dict(lead_status=False), dict(lead_vlead=107 * KPH), dict(lead_vlead=10 * KPH), dict(lead_drel=150.0)):
    assert ready().update(base(**{**NEAR, **LIT, **bad})) is None, bad
  j = LeadAvoidJudge(AvoidConfig(mode=4))                                                      # 설정을 끄면 원래대로
  run(j, base(**NEAR), 9.0)
  assert j.update(base(**NEAR, **LIT)) is None


def test_return_by_itself_after_blinker_off():
  j = ready()
  assert j.update(base(**NEAR, **LIT)) == 'laneLeft'
  run(j, base(lane_change_idle=False, lane_change_moving=True, **NEAR, **LIT), 3.0)
  j.update(base(lane_change_done=True, lane_change_dir='laneLeft', **NEAR, **LIT))
  assert j.ret['phase'] == 'passing'
  j.ret['gap'] = -60.0
  assert run(j, base(**{**FAST, **LIT}), 5.0) is None                                         # 깜빡이가 켜져 있으면 기다림
  assert run(j, base(**FAST), 1.0) == 'laneRight' and j.first_reason.startswith('return:')


def test_unanswered_prompt_does_not_block_stopped_car():
  j = judge()
  assert run(j, base(), 10.0) == 'laneLeft'
  run(j, base(), 11.0)
  assert j.ret is None and j.cooldown == 0.0 and j.slow_cool > 0.0
  assert j.update(base(**LIT)) == 'laneLeft'                                                  # 그 뒤에도 깜빡이를 켜면 추월


def test_request_is_dropped_when_reason_is_gone():
  wait = dict(lane_change_idle=False, **NEAR, **LIT)
  for bad in (dict(lead_status=False), dict(lead_vlead=120 * KPH), dict(dist_to_turn_m=1500.0), dict(v_turn=10.0), dict(tunnel=True)):
    j = ready()
    assert j.update(base(**NEAR, **LIT)) == 'laneLeft'
    assert run(j, base(**wait), 20.0) is None and j.ret['phase'] == 'going'                    # 옆이 비기를 기다리는 동안 유지
    assert run(j, base(**{**wait, **bad}), 0.4) is None and j.ret is None, bad                 # 이유가 사라지면 거둠
    assert run(j, base(**{**wait, **bad}), 5.0) is None


def test_stopped_car_goes_before_unanswered_prompt():
  j = judge()
  assert run(j, base(), 10.0) == 'laneLeft' and j.ret['phase'] == 'going'
  assert run(j, base(v_ego=80 * KPH, lead_vlead=0.0, lead_drel=130.0), 1.3) == 'laneLeft' and j.first_reason == 'stopped:laneLeft'


def test_late_blinker_is_answered_at_once():
  j = judge()
  assert run(j, base(), 10.0) == 'laneLeft'
  run(j, base(), 1.0)                                                                          # 알림에 답이 없다가
  assert j.update(base(lane_change_idle=False, **LIT)) == 'laneLeft'                           # 켜는 순간 새로 요청


def test_one_blinker_moves_once():
  j = ready()
  assert j.update(base(**NEAR, **LIT)) == 'laneLeft'
  run(j, base(lane_change_idle=False, lane_change_moving=True, **NEAR, **LIT), 2.0)
  held = dict(lane_change_idle=False, **NEAR, **LIT)
  j.update(base(lane_change_done=True, lane_change_dir='laneLeft', lane_change_cancelled=True, **held))
  assert j.ret is None and run(j, base(**held), 30.0) is None                                  # 물린 뒤 켜진 채면 다시 안 함
  j.update(base(**NEAR))
  assert run(j, base(**NEAR, **LIT), 1.0) == 'laneLeft'                                        # 껐다 켜면 다시


def test_no_right_lane_forgets_return_only_after_passing():
  side = dict(right_ok=False, right_lane=False, lead_status=False, v_ego=80 * KPH)
  j = ready()
  j.ret = {'phase': 'passing', 'dir': 'laneLeft', 'gap': 40.0, 'vlead': 70 * KPH, 't': 0.0, 'wait': 0.0}
  run(j, base(**side), 17.0)                                                                   # 긴 차 옆을 천천히 지나며 차선이 가려짐
  assert j.ret is not None and j.ret['gap'] > -10.0
  j.ret['gap'] = -60.0
  assert run(j, base(v_ego=80 * KPH, lead_status=False), 1.0) == 'laneRight'                   # 지나가고 차로가 보이면 복귀
  j.ret = {'phase': 'passing', 'dir': 'laneLeft', 'gap': -60.0, 'vlead': 70 * KPH, 't': 0.0, 'wait': 0.0}
  j.pending = None
  run(j, base(**side), 14.0)
  assert j.ret is not None
  run(j, base(**side), 1.5)
  assert j.ret is None                                                                         # 지나간 뒤에도 차로가 없으면(합류) 잊음


def test_no_overtake_without_driver_blinker():
  dh, cs, cm, rs = _ov(autobl=0)
  dh.k9OvertakeLever = 1
  for _ in range(int(20.0 / DT_MDL)):
    dh.k9Prompt, dh._k9_prompt_frames = "slow:laneLeft", max(1, dh._k9_prompt_frames - 1)
    assert dh._k9_avoid_auto(cs, cm, rs, True) is None
  dh, cs, cm, rs = _ov(autobl=0)
  dh.k9OvertakeLever = 1
  _ov_run(dh, cs, cm, rs, 40)
  cs.leftBlinker = True
  out = _ov_run(dh, cs, cm, rs, 100)
  assert out[-1][0] == 'laneLeft' and abs(len(out) * DT_MDL - 1.0) <= 0.1                     # 켠 뒤 1초 안전 확인
  for bad in ("leftBlindspot", "steeringPressed"):
    dh, cs, cm, rs = _ov(autobl=0)
    dh.k9OvertakeLever = 1
    cs.leftBlinker = True
    setattr(cs, bad, True)
    assert _ov_run(dh, cs, cm, rs, 100)[-1][0] is None
  dh, cs, cm, rs = _ov(autobl=0, prompt="return:laneRight")                                   # 복귀는 깜빡이 없이 1초 뒤
  dh.k9OvertakeLever = 1
  out = _ov_run(dh, cs, cm, rs, 100)
  assert out[-1][0] == 'laneRight' and abs(len(out) * DT_MDL - 1.0) <= 0.1


def test_params_turn_auto_blinker_off():
  class P:
    def __init__(self, **kw): self.v = kw
    def get_int(self, k): return self.v.get(k, 0)
    def get_bool(self, k): return bool(self.v.get(k, 0))
    def get_float(self, k): return float(self.v.get(k, 0))
    def get(self, k, *a, **kw): return None
  for lever, want in ((0, (1, 1)), (1, (0, 1))):
    dh = DesireHelper()
    dh.params, dh.frame = P(K9AutoBlinker=1, K9BlinkerParkOk=1, K9OvertakeLever=lever), 0
    dh._update_params_periodic()
    assert (dh.k9AutoBlinker, dh.k9BlinkerNoChange) == want and dh.k9OvertakeLever == lever


def test_helper_blinker_to_request():
  """판단부 → 알림 → 실행까지 이어서: 깜빡이를 켜 '대기' 상태가 돼도 요청이 나감."""
  from openpilot.cereal import log
  dh, cs, cm, rs = _ov(autobl=0, prompt="")
  dh.k9OvertakeLever, dh._k9_prompt_frames, dh.k9OvertakeColor = 1, 0, 0
  cs.vEgo, cs.vCruise, cs.steeringTorque, cs.brakePressed = 90 * KPH, 100.0, 0.0, False
  cm.vTurnSpeed = 0
  rs.leadOne = NS(status=True, dRel=45.0, vLead=88 * KPH, vRel=0.0, modelProb=0.99, aLeadK=0.0, radar=True, radarTrackId=3)
  for s in (dh.left, dh.right):
    s.lane_change_available_geom, s.lane_line_info_mod = True, 0

  def go(n):
    for i in range(n):
      dh._k9_lead_avoid(cs, cm, rs, True, 0)
      assert "ERR" not in dh.k9AvoidLog, dh.k9AvoidLog
      r = dh._k9_avoid_auto(cs, cm, rs, True)
      if r:
        return r, i * DT_MDL
    return None, n * DT_MDL
  assert go(int(30.0 / DT_MDL))[0] is None                  # 깜빡이를 안 켜면 끝까지 안 함
  # 되살린 '깜빡이만으로 차선변경'이 추월을 가로채지 않게: 느린 앞차가 있으면 옆이 막혀 알림이 없어도 추월로 표시
  cs.leftBlinker = cs.leftBlindspot = True
  dh._k9_lead_avoid(cs, cm, rs, True, 0)
  assert dh._k9_lever_wait
  rs.leadOne.vLead = 99 * KPH
  dh._k9_lead_avoid(cs, cm, rs, True, 0)
  assert not dh._k9_lever_wait
  rs.leadOne.vLead, cs.leftBlinker, cs.leftBlindspot = 88 * KPH, False, False
  dh.k9_lead_avoid = LeadAvoidJudge(AvoidConfig(mode=4))
  assert go(int(9.0 / DT_MDL))[0] is None
  cs.leftBlinker, dh.lane_change_state = True, log.LaneChangeState.preLaneChange
  r, t = go(int(5.0 / DT_MDL))
  assert r == 'laneLeft' and 0.8 <= t <= 1.3
  # 느린 앞차가 사라지면 켜 둔 깜빡이로 옮기지 않음(알림도 거둠)
  dh.k9_lead_avoid = LeadAvoidJudge(AvoidConfig(mode=4))
  cs.leftBlinker, dh.lane_change_state = False, log.LaneChangeState.off
  assert go(int(9.0 / DT_MDL))[0] is None
  cs.leftBlinker, cs.leftBlindspot, dh.lane_change_state = True, True, log.LaneChangeState.preLaneChange
  assert go(int(2.0 / DT_MDL))[0] is None
  rs.leadOne.status, cs.leftBlindspot = False, False
  assert go(int(10.0 / DT_MDL))[0] is None and dh._k9_prompt_frames == 0
  # 켜 두고 기다리다가 12초 뒤 옆이 비면 그때 옮김
  dh.k9_lead_avoid = LeadAvoidJudge(AvoidConfig(mode=4))
  rs.leadOne.status, cs.leftBlinker, dh.lane_change_state = True, False, log.LaneChangeState.off
  assert go(int(9.0 / DT_MDL))[0] is None
  cs.leftBlinker, dh.lane_change_state = True, log.LaneChangeState.preLaneChange
  dh._k9_lead_avoid(cs, cm, rs, True, 0)
  cs.leftBlindspot = True
  assert go(int(12.0 / DT_MDL))[0] is None
  cs.leftBlindspot = False
  assert go(int(3.0 / DT_MDL))[0] == 'laneLeft'


def test_flicker_does_not_repeat_prompt():
  j, n = LeadAvoidJudge(AvoidConfig(mode=4, lever=True, fast_margin=20 * KPH)), 0
  for i in range(int(80.0 / DT_MDL)):
    n += bool(j.update(base(v_turn=10.0 if i % 60 < 8 else 99.0)))
  assert n <= 3


def test_merge_blinker_is_not_an_overtake():
  dh, cs, cm, rs = _ov(autobl=0, prompt="")
  dh.k9OvertakeLever, dh.k9OvertakeColor, dh._k9_prompt_frames = 1, 0, 0
  cs.vEgo, cs.vCruise, cs.steeringTorque, cs.brakePressed = 90 * KPH, 100.0, 0.0, False
  cm.vTurnSpeed = 0
  rs.leadOne = NS(status=True, dRel=45.0, vLead=88 * KPH, vRel=0.0, modelProb=0.99, aLeadK=0.0, radar=True, radarTrackId=3)
  for s in (dh.left, dh.right):
    s.lane_change_available_geom, s.lane_line_info_mod = True, 0

  def ask(sec):
    for _ in range(int(sec / DT_MDL)):
      dh._k9_lead_avoid(cs, cm, rs, True, 0)
      assert "ERR" not in dh.k9AvoidLog, dh.k9AvoidLog
    return dh._k9_prompt_frames > 0
  assert not ask(9.0)
  dh.k9_merge.state, cs.leftBlinker = "OPEN", True
  assert not ask(3.0)
  dh.k9_merge.state = ""
  assert not ask(5.0)                       # 합류가 끝나도 켜진 채인 깜빡이는 추월 아님
  cs.leftBlinker = False
  ask(0.1)
  cs.leftBlinker = True
  assert ask(0.1)                           # 껐다 켜면 추월


def test_alert_text_follows_setting(monkeypatch):
  from openpilot.selfdrive.selfdrived import events
  for on, word in ((0, "자동"), (1, "추월합니다")):
    monkeypatch.setattr(events, "Params", lambda on=on: NS(get_int=lambda k: on))
    events._k9_lever[0] = -10.0
    assert word in events.k9_overtake_alert(None, None, None, True, 0, 0).alert_text_2
