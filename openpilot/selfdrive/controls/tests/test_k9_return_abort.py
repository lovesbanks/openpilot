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
  from openpilot.cereal import log
  from openpilot.selfdrive.selfdrived import events as E
  f = E.EVENTS[log.OnroadEvent.EventName.k9ReturnRight][E.ET.WARNING]
  keep = list(E._k9_lever)
  try:
    for lever, want in ((True, "돌아갈까요"), (False, "돌아갑니다")):
      E._k9_lever[0], E._k9_lever[1] = E.time.monotonic(), lever
      assert want in f(None, None, None, True, 0, None).alert_text_1
  finally:
    E._k9_lever[:] = keep


def _helper(phase="passing", gap=-60.0):
  from openpilot.selfdrive.controls.tests.test_k9_overtake_lever import _ov
  dh, cs, cm, rs = _ov(autobl=0, prompt="")
  dh.k9OvertakeLever, dh._k9_prompt_frames = 1, 0
  j = dh.k9_lead_avoid
  j.cfg.lever = True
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
  assert _go(*a, 3.0)[0] is None                           # 깜빡이 없이는 안 옮김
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
  assert j.ret["phase"] == "passing" and j.pending is None and dh._k9_prompt_frames == 0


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
