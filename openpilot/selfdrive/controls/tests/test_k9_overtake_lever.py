"""K9OvertakeLever: 왼쪽 깜빡이를 켜면 상황을 보고 추월, 복귀도 오른쪽 깜빡이를 켜야만."""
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
  assert out[-1][0] == 'laneLeft' and abs(len(out) * DT_MDL - 0.5) <= 0.1                     # 켠 뒤 0.5초 안전 확인(12-25, 전 1초)
  for bad in ("leftBlindspot", "steeringPressed"):
    dh, cs, cm, rs = _ov(autobl=0)
    dh.k9OvertakeLever = 1
    cs.leftBlinker = True
    setattr(cs, bad, True)
    assert _ov_run(dh, cs, cm, rs, 100)[-1][0] is None
  for prompt in ("return:laneRight", "cancel:laneRight"):                                      # 복귀도 오른쪽 깜빡이를 켜야만(12-25)
    dh, cs, cm, rs = _ov(autobl=0, prompt=prompt)
    dh.k9OvertakeLever = 1
    assert _ov_run(dh, cs, cm, rs, 100)[-1][0] is None
    dh.k9Prompt, dh._k9_prompt_frames = prompt, 160
    cs.rightBlinker = True
    out = _ov_run(dh, cs, cm, rs, 100)
    assert out[-1][0] == 'laneRight' and abs(len(out) * DT_MDL - 1.0) <= 0.1
    dh, cs, cm, rs = _ov(autobl=0, prompt=prompt)
    dh.k9OvertakeLever, cs.rightBlinker, cs.rightBlindspot = 1, True, True
    assert _ov_run(dh, cs, cm, rs, 100)[-1][0] is None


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
  assert dh._k9_lever_wait                                  # 12-25: 고속도로에서는 앞차가 느리지 않아도 왼쪽 깜빡이 = 왼쪽으로
  rs.leadOne.vLead, cs.leftBlinker, cs.leftBlindspot = 88 * KPH, False, False
  dh.k9_lead_avoid = LeadAvoidJudge(AvoidConfig(mode=4))
  assert go(int(9.0 / DT_MDL))[0] is None
  cs.leftBlinker, dh.lane_change_state = True, log.LaneChangeState.preLaneChange
  r, t = go(int(5.0 / DT_MDL))
  assert r == 'laneLeft' and 0.4 <= t <= 0.8                # 12-25: 켜면 바로(전 1초)
  # 12-25: 느린 앞차가 사라져도 고속도로에서는 켜 둔 깜빡이로 옮김(옆이 비면). 지나갈 차가 없으니 복귀 추적은 없음
  dh.k9_lead_avoid = LeadAvoidJudge(AvoidConfig(mode=4))
  cs.leftBlinker, dh.lane_change_state = False, log.LaneChangeState.off
  assert go(int(9.0 / DT_MDL))[0] is None
  cs.leftBlinker, cs.leftBlindspot, dh.lane_change_state = True, True, log.LaneChangeState.preLaneChange
  assert go(int(2.0 / DT_MDL))[0] is None
  rs.leadOne.status, cs.leftBlindspot = False, False
  assert go(int(10.0 / DT_MDL))[0] == 'laneLeft' and dh.k9_lead_avoid.ret['plain']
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


def test_overtake_message_stays_until_blinker():
  """12-25: 8초 뜨고 32초 사라지던 안내를 깜빡이를 켤 때까지 유지. 소리 나는 알림(PROMPT)은 처음 8초만."""
  def setup():
    dh, cs, cm, rs = _ov(autobl=0, prompt="")
    dh.k9OvertakeLever, dh.k9OvertakeColor, dh._k9_prompt_frames = 1, 0, 0
    cs.vEgo, cs.vCruise, cs.steeringTorque, cs.brakePressed = 80 * KPH, 120.0, 0.0, False
    cm.vTurnSpeed = 0
    rs.leadOne = NS(status=True, dRel=62.0, vLead=79 * KPH, vRel=0.0, modelProb=0.99, aLeadK=0.0, radar=True, radarTrackId=3)
    for s in (dh.left, dh.right):
      s.lane_change_available_geom, s.lane_line_info_mod = True, 0

    def go(sec):
      seen = []
      for _ in range(int(sec / DT_MDL)):
        dh._k9_lead_avoid(cs, cm, rs, True, 0)
        assert "ERR" not in dh.k9AvoidLog, dh.k9AvoidLog
        loud = dh._k9_prompt_frames > 0 and not (dh._k9_ask and dh._k9_ask_t >= 8.0)
        seen.append("P" if loud else "A" if dh._k9_ask and dh._k9_ask_bad < 3.0 else "-")
      return "".join(seen)
    return dh, cs, cm, rs, go

  dh, cs, cm, rs, go = setup()
  s = go(120.0).lstrip("-")
  assert len(s) * DT_MDL > 105.0 and "-" not in s and 7.5 <= s.count("P") * DT_MDL <= 8.5 and s.rstrip("A").count("A") == 0
  cs.leftBlindspot = True                             # 뒤차가 지나가는 동안에도 유지
  assert set(go(20.0)) == {"A"}
  cs.leftBlindspot = False
  rs.leadOne.vLead = 119 * KPH                        # 앞차가 빨라짐: 3초 뒤 감춤, 20초 뒤 잊음
  s = go(25.0)
  assert s.rstrip("-").count("A") * DT_MDL <= 3.1 and not dh._k9_ask

  dh, cs, cm, rs, go = setup()
  go(60.0)
  cs.leftBlinker = True                               # 깜빡이를 켜면 안내는 끝나고 추월 요청으로
  go(0.2)
  assert not dh._k9_ask and dh._k9_prompt_frames > 0 and dh.k9_lead_avoid.ret['phase'] == 'going'

  for change in ("right", "off", "lever0"):
    dh, cs, cm, rs, go = setup()
    go(60.0)
    assert dh._k9_ask
    if change == "right":
      cs.rightBlinker = True
      go(0.1)
    elif change == "off":
      dh._k9_lead_avoid(cs, cm, rs, False, 0)
    else:
      dh.k9OvertakeLever = 0
      go(0.1)
    assert not dh._k9_ask, change


def test_quiet_message_has_no_sound(monkeypatch):
  from openpilot.selfdrive.selfdrived import events
  monkeypatch.setattr(events, "Params", lambda: NS(get_int=lambda k: 1))
  events._k9_lever[0] = -10.0
  events._k9_left_car[0] = -10.0
  a = lambda log, bsd=False: events.k9_overtake_alert(None, NS(leftBlindspot=bsd), {'modelV2': NS(meta=NS(desireLog=log))}, True, 0, 0)
  loud, quiet = a("x |K9AV:PROMPT:slow:laneLeft"), a("x |K9AV:ASK:slow:laneLeft")
  assert loud.audible_alert != events.AudibleAlert.none and quiet.audible_alert == events.AudibleAlert.none
  assert quiet.priority < loud.priority and quiet.alert_size == events.AlertSize.small and loud.alert_size == events.AlertSize.mid
  assert "왼쪽에 차" in a("x |K9AV:ASK:slow:laneLeft", True).alert_text_1
  assert "왼쪽에 차" in a("x |K9AV:ASK:slow:laneLeft").alert_text_1       # 경고가 꺼져도 2초는 같은 글
  events._k9_left_car[0] -= 3.0
  assert "깜빡이" in a("x |K9AV:ASK:slow:laneLeft").alert_text_1


def test_return_three_seconds_after_solid_line_ends():
  """12-25 로그 00000207: 50m 앞섰는데 실선이 잠깐 있어 점선 8초를 다시 세느라 120m 넘게 감."""
  def passed():
    j = ready()
    assert j.update(base(**NEAR, **LIT)) == 'laneLeft'
    run(j, base(lane_change_idle=False, lane_change_moving=True, **NEAR, **LIT), 3.0)
    j.update(base(lane_change_done=True, lane_change_dir='laneLeft', **NEAR, **LIT))
    j.ret['gap'] = -55.0
    j.rdash_t = 0.0
    return j
  j = passed()
  assert run(j, base(**{**FAST, 'right_dashed': False}), 5.0) is None        # 실선에서는 돌아오지 않음
  assert run(j, base(**FAST), 2.8) is None and run(j, base(**FAST), 0.4) == 'laneRight'
  j = passed()
  assert run(j, base(**{**FAST, 'tunnel': True}), 10.0) is None               # 터널에서는 쉼
  j = passed()
  assert run(j, base(**{**FAST, 'right_ok': False}), 10.0) is None            # 옆에 차가 있으면 안 돌아옴


def test_passing_lane_timer():
  """12-25: 1차로에 1분 넘게 머물고 앞과 오른쪽이 비면 한 번 요청. 조건이 안 맞으면 기다림."""
  from openpilot.selfdrive.controls.lib.desire_lib.lead_avoid import PassLaneTimer
  cfg = AvoidConfig(mode=4)
  free = dict(lead_status=False, right_lead_status=False)

  def go(sec, lane1=True, right_ok=True, busy=False, limit=60.0, t=None, **kw):
    t = t or PassLaneTimer()
    n = sum(t.update(DT_MDL, limit, lane1, base(**{**free, **kw}), right_ok, busy, cfg) for _ in range(int(sec / DT_MDL)))
    return n, t
  assert go(59.0)[0] == 0 and go(61.0)[0] == 1 and go(61.0, limit=0.0)[0] == 0
  assert go(95.0)[0] == 2                                                   # 안 옮겨졌으면 30초 뒤 다시
  for bad in (dict(lane1=False), dict(right_ok=False), dict(busy=True), dict(lead_status=True, lead_drel=80.0), dict(tunnel=True),
              dict(right_lead_status=True, right_lead_drel=60.0), dict(driver_override=True), dict(blinker=True), dict(v_turn=10.0),
              dict(road_limit_kph=60), dict(v_ego=50 * KPH), dict(lane_change_idle=False)):
    assert go(120.0, **bad)[0] == 0, bad
  n, t = go(50.0)
  go(4.0, lane1=False, t=t)                                                 # 차로를 잠깐 못 세도 이어서 셈
  assert go(9.0, t=t)[0] == 0 and go(2.0, t=t)[0] == 1
  n, t = go(50.0)
  go(6.0, lane1=False, t=t)                                                 # 5초 넘게 1차로가 아니면 처음부터
  assert go(30.0, t=t)[0] == 0
  n, t = go(50.0)
  go(0.1, lane_change_moving=True, t=t)
  assert go(30.0, t=t)[0] == 0
  n, t = go(120.0, right_ok=False)                                          # 오른쪽이 비는 순간 바로
  assert n == 0 and go(0.1, t=t)[0] == 1


def test_passing_lane_return_goes_through_normal_return_path():
  dh, cs, cm, rs = _ov(autobl=0, prompt="")
  dh.k9OvertakeLever, dh.k9OvertakeColor, dh._k9_prompt_frames, dh.k9PassLaneMin = 1, 0, 0, 1
  cs.vEgo, cs.vCruise, cs.steeringTorque, cs.brakePressed = 100 * KPH, 100.0, 0.0, False
  cm.vTurnSpeed = 0
  for s in (dh.left, dh.right):
    s.lane_change_available_geom, s.lane_line_info_mod = True, 0
  dh.left.lane_exist_count.counter, dh.left.lane_change_available_geom, dh.left.dist_to_edge = 0, False, 2.5   # 왼쪽은 끝
  dh.right.dist_to_edge = 6.0
  dh.k9_cam_lane.lane = 1
  moved = asked = None
  for i in range(int(70.0 / DT_MDL)):
    dh._k9_lead_avoid(cs, cm, rs, True, 0)
    assert "ERR" not in dh.k9AvoidLog, dh.k9AvoidLog
    if dh._k9_prompt_frames > 0 and str(dh.k9Prompt).startswith("return:"):
      asked = asked or i
      cs.rightBlinker = (i - asked) * DT_MDL > 2.0                          # 알림이 뜨고 2초 뒤 진욱님이 오른쪽 깜빡이를 켬
    r = dh._k9_avoid_auto(cs, cm, rs, True)
    assert r is None or cs.rightBlinker                                     # 깜빡이 없이는 안 옮김(12-25)
    moved = moved or r
    if moved:
      break
    assert i * DT_MDL < 64.5
  assert moved == 'laneRight' and 60.0 <= i * DT_MDL
  # 교차검증: 알림이 뜬 뒤 핸들을 대면 취소되고, 놓아도 30초 안에는 다시 하지 않음
  dh, cs, cm, rs = _ov(autobl=0, prompt="")
  dh.k9OvertakeLever, dh.k9OvertakeColor, dh._k9_prompt_frames, dh.k9PassLaneMin = 1, 0, 0, 1
  cs.vEgo, cs.vCruise, cs.steeringTorque, cs.brakePressed = 100 * KPH, 100.0, 0.0, False
  cm.vTurnSpeed = 0
  for s in (dh.left, dh.right):
    s.lane_change_available_geom, s.lane_line_info_mod = True, 0
  dh.left.lane_exist_count.counter, dh.left.lane_change_available_geom, dh.left.dist_to_edge = 0, False, 2.5
  dh.right.dist_to_edge, dh.k9_cam_lane.lane = 6.0, 1
  got, held = [], None
  for i in range(int(100.0 / DT_MDL)):
    dh._k9_lead_avoid(cs, cm, rs, True, 0)
    if held is None and dh._k9_kr_frames > 0:
      held = i
    cs.steeringPressed = held is not None and i - held < int(3.0 / DT_MDL)
    cs.rightBlinker = bool(held is not None and i > held and dh._k9_prompt_frames > 0)    # 알림이 뜰 때마다 깜빡이로 답함
    r = dh._k9_avoid_auto(cs, cm, rs, True)
    if r:
      got.append((i - held) * DT_MDL)
      break
  assert held is not None and got and got[0] >= 30.0, got
  dh = DesireHelper()
  assert dh.k9PassLaneMin == 0                                              # 기본은 꺼짐(설정 묶음이 1로 켬)


def test_highway_blinker_always_moves_left():
  """12-25: 고속도로에서는 느린 앞차가 없어도 왼쪽 깜빡이면 왼쪽으로. 지나갈 차가 없으니 복귀 추적은 하지 않음."""
  for kw in (dict(lead_status=False), dict(lead_vlead=108 * KPH), dict(lead_drel=190.0)):
    j = LeadAvoidJudge(AvoidConfig(mode=4, lever=True))
    assert not any(j.update(base(**LIT, **kw)) for _ in range(40)), kw          # 예전 방식(설정 없음): 그냥 켠 깜빡이
    j = LeadAvoidJudge(AvoidConfig(mode=4, lever=True, lever_always=True))
    out = [j.update(base(**kw)) for _ in range(200)] + [j.update(base(**LIT, **kw))]
    assert out[-1] == 'laneLeft' and not any(out[:-1]) and j.ret['plain'], kw
    j.update(base(**LIT, **kw, lane_change_idle=False, lane_change_moving=True))
    j.update(base(**LIT, **kw, lane_change_done=True, lane_change_dir='laneLeft'))
    assert j.ret is None
    assert not any(j.update(base(**kw)) for _ in range(int(120 / DT_MDL)))      # 돌아오지 않음(1차로 1분 규칙이 따로 맡음)
  for bad in (dict(tunnel=True), dict(road_limit_kph=60), dict(left_ok=False), dict(v_turn=10.0), dict(left_dashed=False)):
    j = LeadAvoidJudge(AvoidConfig(mode=4, lever=True, lever_always=True))
    assert not any(j.update(base(**{**LIT, 'lead_status': False, **bad})) for _ in range(300)), bad
  j = LeadAvoidJudge(AvoidConfig(mode=4, lever=True, lever_always=True))         # 느린 앞차가 있으면 전과 같이 추월(복귀 추적)
  [j.update(base()) for _ in range(200)]
  assert j.update(base(**LIT)) == 'laneLeft' and not j.ret['plain']


def test_stay_in_middle_lane_after_overtake():
  """12-25: 3차로 → 2차로로 추월했으면 2차로로 계속. 맨 왼쪽 차로면 전과 같이 복귀."""
  def passed(stay, pass_lane):
    j = LeadAvoidJudge(AvoidConfig(mode=4, lever=True, stay_mid=stay))
    [j.update(base()) for _ in range(200)]
    assert j.update(base(**LIT)) == 'laneLeft'
    j.update(base(**LIT, lane_change_idle=False, lane_change_moving=True))
    j.update(base(lane_change_done=True, lane_change_dir='laneLeft', pass_lane=pass_lane))
    out = [j.update(base(lead_status=False, v_ego=110 * KPH, pass_lane=pass_lane)) for _ in range(int(40 / DT_MDL))]
    return out, j
  out, j = passed(True, True)
  assert 'laneRight' in out
  out, j = passed(False, False)
  assert 'laneRight' in out
  out, j = passed(True, False)
  assert not any(out) and j.ret is None


def test_own_blinker_beats_exit_lane_keeping():
  """12-25 로그 00000207 4018초: 오른쪽 출구 4.5km 전, 느린 앞차를 깜빡이로 추월하려 했는데 '출구 차로 지키기'가 막음."""
  def go(blinker):
    dh, cs, cm, rs = _ov(autobl=0, prompt="")
    dh.k9OvertakeLever, dh._k9_prompt_frames, dh.k9OvertakeColor = 1, 0, 0
    dh._k9_exit_keep = lambda *a: True
    cs.vEgo, cs.vCruise, cs.steeringTorque, cs.brakePressed = 90 * KPH, 100.0, 0.0, False
    cm.vTurnSpeed = 0
    rs.leadOne = NS(status=True, dRel=45.0, vLead=79 * KPH, vRel=0.0, modelProb=0.99, aLeadK=0.0, radar=True, radarTrackId=3)
    for s in (dh.left, dh.right):
      s.lane_change_available_geom, s.lane_line_info_mod = True, 0
    from openpilot.cereal import log
    for i in range(int(14.0 / DT_MDL)):
      if i == int(9.0 / DT_MDL) and blinker:
        cs.leftBlinker, dh.lane_change_state = True, log.LaneChangeState.preLaneChange
      dh._k9_lead_avoid(cs, cm, rs, True, 0)
      r = dh._k9_avoid_auto(cs, cm, rs, True)
      if r:
        return r
    return None
  assert go(True) == 'laneLeft' and go(False) is None


def test_new_blinker_while_passing_moves_left_again():
  """12-25: 추월 뒤 복귀를 기다리는 중에 깜빡이를 새로 켜면 한 차로 더 왼쪽으로. 켜 둔 채인 깜빡이로는 안 함."""
  from openpilot.selfdrive.controls.lib.desire_lib.lead_avoid import AvoidConfig, LeadAvoidJudge
  for used, want in ((False, 'laneLeft'), (True, None)):
    j = LeadAvoidJudge(AvoidConfig(mode=4, lever=True, lever_always=True))
    j.ldash_t = 5.0
    j.ret = {'phase': 'passing', 'dir': 'laneLeft', 'gap': 40.0, 't': 1.0, 'vlead': 20.0, 'wait': 0.0}
    j.lever_prev, j.lever_used = used, used
    out = j.update(base(left_ok=False, lever_ok=True, lever_left=True, blinker=True, v_ego=100 * KPH))
    assert out == want


def test_aborted_second_move_restores_return_tracking():
  """교차검증(12-25): 추월 뒤 새로 켠 깜빡이 이동이 시작도 못 하고 끝나면 앞 추월의 복귀 추적이 남아 있어야 함."""
  from openpilot.selfdrive.controls.lib.desire_lib.lead_avoid import AvoidConfig, LeadAvoidJudge
  j = LeadAvoidJudge(AvoidConfig(mode=4, lever=True, lever_always=True))
  j.ldash_t = 5.0
  j.ret = {'phase': 'passing', 'dir': 'laneLeft', 'gap': 40.0, 't': 1.0, 'vlead': 20.0, 'wait': 0.0}
  assert j.update(base(left_ok=False, lever_ok=True, lever_left=True, blinker=True, v_ego=100 * KPH)) == 'laneLeft'
  assert j.ret['phase'] == 'going' and j.saved
  j.ret = j.pending = None
  j.update(base(left_ok=False, v_ego=100 * KPH))
  assert j.ret['phase'] == 'passing' and j.ret['gap'] < 40.0 and j.saved is None
  # 1초 넘게 직접 운전하면 되살리지 않음
  j.saved, j.ret = dict(j.ret), None
  for _ in range(int(1.2 / DT_MDL)):
    j.manual(DT_MDL)
  assert j.saved is None
