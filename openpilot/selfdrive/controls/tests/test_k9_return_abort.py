"""추월 뒤 자동 복귀(12-25 로그 0000020b 2501초·00000204 1113초): 옮기는 중 옆에 차가 오거나 반대로 밀면 멈춤."""
import inspect


def test_auto_return_uses_the_same_stops():
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  src = inspect.getsource(dh.DesireHelper.update)
  part = src.split("remote = k9_avoid_remote", 1)[1].split("if k9_noo_remote", 1)[0]
  assert "self._k9_noo_move = True" in part and "self._k9_yield_own" in part


def _run(bsd_at=None, push_at=None, n=160):
  import openpilot.selfdrive.controls.tests.test_k9_merge_yield as m
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  S = dh.LaneChangeState
  first = [None]

  def since(i, st):
    if first[0] is None and st == S.laneChangeStarting:
      first[0] = i
    return -1 if first[0] is None else i - first[0]
  orig = dh.DesireHelper._k9_avoid_auto
  asked = [0]

  def auto(self, *a):
    asked[0] += 1
    return "laneLeft" if 60 <= asked[0] < 63 else None
  dh.DesireHelper._k9_avoid_auto = auto
  seen = []

  def blind(i, st):
    k = since(i, st)
    seen.append((k, st))
    return bsd_at is not None and k >= bsd_at
  try:
    m._full(mode=0, cam=0, n=n, blind=blind, against=(lambda st: push_at is not None and first[0] is not None and seen[-1][0] >= push_at))
  finally:
    dh.DesireHelper._k9_avoid_auto = orig
  return first[0], [k for k, st in seen if st == S.laneChangeStarting], S


def test_stops_for_a_car_or_a_push():
  f, on, _ = _run()
  assert f is not None and max(on) > 20                    # 아무 일 없으면 계속 옮김
  assert max(_run(bsd_at=2)[1]) <= 7                       # 사각지대에 차: 0.3초 안에 멈춤
  assert max(_run(push_at=5)[1]) <= 12                     # 반대로 밀기: 0.4초 안에 멈춤


def test_return_alert_text():
  from types import SimpleNamespace as NS
  from openpilot.cereal import log
  from openpilot.selfdrive.selfdrived import events as E
  f = E.EVENTS[log.OnroadEvent.EventName.k9ReturnRight][E.ET.PERMANENT]
  a = lambda t: f(None, None, {'modelV2': NS(meta=NS(desireLog=t))}, True, 0, None)
  assert "오른쪽 깜빡이를 켜고 복귀하세요" == a("").alert_text_1
  assert a("x |K9AV:PROMPT:return:laneRight |K9RT:3 |y").alert_text_2.startswith("3초 뒤 스스로")
  assert "비면" in a("x |K9RT:0").alert_text_2
  assert "5초" in f(None, None, None, True, 0, None).alert_text_2


def _helper(phase="passing", gap=-80.0):
  from openpilot.selfdrive.controls.tests.test_k9_overtake_lever import _ov
  dh, cs, cm, rs = _ov(autobl=0, prompt="")
  dh.k9OvertakeLever, dh._k9_prompt_frames = 1, 0
  j = dh.k9_lead_avoid
  j.cfg.lever = True
  dh._k9_ret_auto_ok = True
  j.ret = {'phase': phase, 'dir': 'laneLeft', 'gap': gap, 'vlead': 22.0, 't': 5.0, 'wait': 0.0}
  return dh, cs, cm, rs, j


def _go(dh, cs, cm, rs, j, sec, n0=0):
  for i in range(int(sec * 20)):
    dh._k9_prompt_frames = max(0, dh._k9_prompt_frames - 1)
    dh._k9_return_lamp(j, cs, False)
    r = dh._k9_avoid_auto(cs, cm, rs, True)
    if r:
      return r, (i + 1) / 20
  return None, sec


def test_right_lamp_after_the_prompt_is_gone():
  a = _helper()
  assert _go(*a, 3.0)[0] is None
  a[1].rightBlinker = True
  r, t = _go(*a, 3.0)
  assert r == "laneRight" and t <= 1.2
  a = _helper()
  a[1].rightBlinker = a[1].rightBlindspot = True
  assert _go(*a, 15.0)[0] is None                          # 옆에 차: 켜 두는 동안 기다림
  a[1].rightBlindspot = False
  assert _go(*a, 3.0)[0] == "laneRight"
  a = _helper(gap=10.0)                                    # 아직 다 못 지나감
  a[1].rightBlinker = True
  assert _go(*a, 5.0)[0] is None


def test_left_lamp_cancels_the_return_question():
  dh, cs, cm, rs, j = _helper(phase="returning")
  j.pending, dh.k9Prompt, dh._k9_prompt_frames = "laneRight", "return:laneRight", 100
  cs.leftBlinker = True
  dh._k9_return_lamp(j, cs, False)
  assert j.ret is None and j.pending is None and dh._k9_prompt_frames == 0       # 12-27: 이번 복귀는 하지 않음(전에는 곧바로 다시 물음)


def _ask(**kw):
  a = _helper(phase="returning")
  a[4].pending, a[0].k9Prompt, a[0]._k9_prompt_frames = "laneRight", "return:laneRight", 160
  for k, v in kw.items():
    setattr(a[1], k, v)
  return a


def test_returns_by_itself_five_seconds_after_the_notice():
  """12-27 진욱님: 반응이 없으면 5초 뒤 오른쪽 차로를 보고 자동복귀."""
  r, t = _go(*_ask(), 12.0)
  assert r == "laneRight" and 5.0 <= t <= 5.2
  a = _ask()
  assert _go(*a, 2.0)[0] is None
  a[1].rightBlinker = True
  r, t = _go(*a, 3.0)
  assert r == "laneRight" and t <= 1.2                     # 깜빡이를 켜면 바로


def test_automatic_return_waits_while_the_right_is_not_clear():
  a = _ask(rightBlindspot=True)
  assert _go(*a, 7.0)[0] is None
  a[1].rightBlindspot = False
  r, t = _go(*a, 4.0)
  assert r == "laneRight" and t >= 0.9                     # 빈 것을 1초 다시 확인
  assert _go(*_ask(rightBlindspot=True), 30.0)[0] is None
  a = _ask()
  a[0].k9_ret_rear = True                                  # 막 앞지른 차가 아직 가까움
  assert _go(*a, 30.0)[0] is None
  a = _ask()
  a[0].k9_ret_stay = True                                  # 오른쪽 앞에 느린 차: 그 차까지 추월
  assert _go(*a, 30.0)[0] is None
  a = _ask()
  a[0].right.lane_line_info_raw = 1                        # 실선: 스스로는 넘지 않음
  assert _go(*a, 30.0)[0] is None
  assert _go(*_ask(vEgo=12.0), 30.0)[0] is None            # 정체
  a = _ask()
  a[0]._k9_ret_auto_ok = False                             # 멈춘 차·교차로·커브·버스차로 등
  assert _go(*a, 30.0)[0] is None
  a[1].rightBlinker, a[0].k9Prompt, a[0]._k9_prompt_frames = True, "return:laneRight", 160
  assert _go(*a, 3.0)[0] == "laneRight"                    # 직접 켜면 전과 같은 확인으로
  a = _ask()
  a[0].k9Prompt, a[0].k9_ret_stay = "cancel:laneRight", True
  assert _go(*a, 30.0)[0] is None                          # 못 따라잡아 취소할 때도 느린 차 뒤로는 안 들어감
  assert _go(*_ask(brakePressed=True), 30.0)[0] is None


def test_pushing_left_cancels_the_return():
  a = _ask()
  assert _go(*a, 1.0)[0] is None
  a[1].steeringPressed, a[1].steeringTorque = True, 200.0
  assert _go(*a, 0.5)[0] is None
  a[1].steeringPressed, a[1].steeringTorque = False, 0.0
  assert a[4].ret is None and _go(*a, 20.0)[0] is None


def test_return_stopped_by_a_car_is_asked_again():
  dh, cs, cm, rs, j = _helper(phase="returning")
  j.ret["moved"], dh._k9_ret_again = True, True
  dh._k9_return_lamp(j, cs, True)
  assert j.ret["moved"]
  dh._k9_return_lamp(j, cs, False)
  assert not j.ret["moved"] and not dh._k9_ret_again


def test_one_touch_lamp_tail_does_not_start_a_return():
  a = _helper()
  a[1].rightBlinker, a[0]._k9_lamp_tr = True, 4.5
  assert _go(*a, 3.0)[0] is None


def test_after_a_stop_the_lamp_must_be_switched_again():
  dh, cs, cm, rs, j = _helper(phase="returning")
  j.ret["moved"], dh._k9_ret_again, cs.rightBlinker = True, True, True
  assert _go(dh, cs, cm, rs, j, 10.0)[0] is None and dh._k9_prompt_frames == 0
  cs.rightBlinker = False
  _go(dh, cs, cm, rs, j, 0.2)
  j.ret["phase"] = "passing"
  cs.rightBlinker = True
  assert _go(dh, cs, cm, rs, j, 3.0)[0] == "laneRight"


def test_stopped_car_warning_is_not_overwritten():
  dh, cs, cm, rs, j = _helper()
  dh.k9Prompt, dh._k9_prompt_frames, cs.rightBlinker = "stopped:laneLeft", 100, True
  dh._k9_return_lamp(j, cs, False)
  assert dh.k9Prompt == "stopped:laneLeft" and j.ret["phase"] == "passing"
