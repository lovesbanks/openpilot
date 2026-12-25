"""K9 깜빡이 주차 시험이 차 제어 프로그램(card)을 죽이지 않는지: 빈 상태 첫 프레임부터 실제 인터페이스로 돌려 본다."""
import pytest

from opendbc.car import structs
from openpilot.common.params import Params
from opendbc.car.hyundai.values import CAR, HyundaiSafetyFlags
from opendbc.car.hyundai.k9_blinker_test import CGW1

IDLE = bytes.fromhex("03 00 80 88 c0 00 00 05")


@pytest.fixture(autouse=True)
def _all_param_keys():
  """클라우드 시험용 가짜 Params는 '} }'처럼 띄어 쓴 줄의 키를 못 읽는다. 그런 키도 기본값으로 읽히게 채운다(실제 기기는 해당 없음)."""
  try:
    import os
    import re
    import params_stub
  except ImportError:
    yield
    return
  txt = open(os.path.join(params_stub.ROOT, 'openpilot/common/params_keys.h')).read()
  added = []
  for m in re.finditer(r'\{"(\w+)",\s*\{([^{}]*)\}\s*\}', txt):
    if m.group(1) not in params_stub.KEYS:
      parts = [x.strip() for x in m.group(2).split(',')]
      typ = next((x for x in parts if x in ('STRING', 'BOOL', 'INT', 'FLOAT', 'TIME', 'JSON', 'BYTES')), 'STRING')
      dm = re.search(r'"((?:[^"\\]|\\.)*)"\s*$', m.group(2).strip())
      params_stub.KEYS[m.group(1)] = (typ, dm.group(1) if dm else None)
      added.append(m.group(1))
  old = params_stub.STORE.get("FingerPrints")
  params_stub.STORE["FingerPrints"] = "{0:{},1:{},2:{},3:{}}"   # 기기에서는 card가 미리 채움
  yield
  for k in added:
    params_stub.KEYS.pop(k, None)
  if old is None:
    params_stub.STORE.pop("FingerPrints", None)
  else:
    params_stub.STORE["FingerPrints"] = old


def _interface(car):
  from opendbc.car.car_helpers import interfaces
  CI = interfaces[car]
  CP = CI.get_non_essential_params(car)
  return CI(CP), CP


@pytest.mark.parametrize("car", (CAR.KIA_K9, CAR.HYUNDAI_SONATA))
def test_first_frames_do_not_raise(car):
  ci, CP = _interface(car)
  for i in range(3):
    ci.update([(i * 10_000_000, [])])
    ci.apply(structs.CarControl().as_reader(), i * 10_000_000)
  is_k9 = car == CAR.KIA_K9
  assert (ci.CC.k9_blinker_test is not None) is is_k9


def test_flag_only_on_k9_legacy():
  _, CP = _interface(CAR.KIA_K9)
  assert CP.safetyConfigs[0].safetyParam & HyundaiSafetyFlags.K9_BLINKER_TEST
  _, CP = _interface(CAR.HYUNDAI_SONATA)
  assert not any(c.safetyParam & HyundaiSafetyFlags.K9_BLINKER_TEST for c in CP.safetyConfigs)


def _run(gear, wheel=0, select=2, engaged=False, echo=False):
  ci, _ = _interface(CAR.KIA_K9)
  c = structs.CarControl()
  c.enabled = engaged
  cc = c.as_reader()
  t, sent = 0, []
  for i in range(500):
    t += 10_000_000
    msgs = [(0x386, wheel.to_bytes(2, 'little') * 4, 0)]
    if i % 2 == 0 and gear is not None:
      msgs.append((0x367, bytes([0, 0, 0, 0, gear, 0, 0, 0]), 0))
    if i % 10 == 0:
      stock = bytearray(IDLE)
      if echo and sent and (i // 35) % 2 == 0:
        stock[7] |= 0x40           # 차가 우리 신호를 따라 오른쪽 등을 켰다고 표시
      msgs.append((CGW1, bytes(stock), 0))
    ci.update([(t, msgs)])
    if i == 60:
      Params().put_int("K9BlinkerTest", select)      # 차 쪽은 0.5초마다 설정을 다시 읽음
    _, out = ci.apply(cc, t)
    assert all(m[0] != CGW1 or m[2] == 0 for m in out)
    sent += [i for m in out if m[0] == CGW1]
  Params().put_int("K9BlinkerTest", 0)
  return sent


def test_k9_sends_three_seconds_only_when_parked():
  sent = _run(0)
  assert sent and 60 <= sent[0] <= 111 and sent[-1] - sent[0] <= 291 and 40 <= len(sent) <= 50
  assert _run(0, select=0) == []
  assert _run(5) == [] and _run(7) == [] and _run(6) == []      # D, R, N
  assert _run(None) == []                                        # 기어 신호가 없으면 안 보냄
  assert _run(0, wheel=20) == []                                 # 바퀴가 구르면 안 보냄
  assert _run(0, engaged=True) == []                             # 자율주행 켜짐
  for sel, n in ((3, range(40, 51)), (4, range(5, 7))):          # 옆 카메라 시험: P단에서만
    assert len(_run(0, select=sel)) in n and _run(5, select=sel) == []


def _drive(left, right, park_ok=1, auto=1, gear=5, lever=False, stop=400, tail=0):
  """D단 주행 중: carControl이 깜빡이를 요청하면 차 쪽이 보내는지, carState 깜빡이는 어떻게 보이는지."""
  Params().put_int("K9BlinkerParkOk", park_ok)
  Params().put_int("K9AutoBlinker", auto)
  ci, _ = _interface(CAR.KIA_K9)
  c = structs.CarControl()
  c.leftBlinker, c.rightBlinker = left, right
  cc, none = c.as_reader(), structs.CarControl().as_reader()
  drive = bytes.fromhex("03 04 80 88 c0 00 10 05")
  t, sent, seen = 0, 0, False
  for i in range(400 + tail):
    t += 10_000_000
    msgs = [(0x386, (900).to_bytes(2, 'little') * 4, 0)]
    if i % 2 == 0:
      msgs.append((0x367, bytes([0, 0, 0, 0, gear, 0, 0, 0]), 0))
    if i % 10 == 0:
      stock = bytearray(drive)
      if sent and (i // 35) % 2 == 0 and (i < stop + tail):
        stock[2] |= 0x08            # 차가 우리 신호를 따라 왼쪽 등을 켬(멈춘 뒤에도 tail 동안 계속 깜빡임)
      if lever:
        stock[5] |= 0x04
        stock[2] |= 0x08
      msgs.append((CGW1, bytes(stock), 0))
    cs = ci.update([(t, msgs)])
    seen = seen or bool(cs.leftBlinker)
    _, out = ci.apply(cc if i < stop else none, t)
    sent += sum(m[0] == CGW1 for m in out)
  Params().put_int("K9BlinkerParkOk", 0)
  Params().put_int("K9AutoBlinker", 0)
  return sent, seen


def test_k9_auto_blinker_while_driving():
  sent, seen = _drive(True, False)
  assert sent > 30 and not seen                    # 보내고, 차가 켠 등은 운전자 깜빡이로 안 보임
  assert _drive(False, False)[0] == 0              # 요청 없음
  assert _drive(True, True)[0] == 0                # 양쪽 요청은 무시
  assert _drive(True, False, park_ok=0)[0] == 0    # 주차 시험을 아직 안 함
  assert _drive(True, False, park_ok=2)[0] == 0    # 주차 시험에서 차가 등을 켰다고 표시하지 않았음
  assert _drive(True, False, park_ok=2, auto=2)[0] > 30   # 진욱님이 눈으로 확인하고 2로 켬
  assert _drive(True, False, park_ok=0, auto=2)[0] == 0   # 시험을 한 번도 안 했으면 2여도 안 됨
  sent, seen = _drive(True, False, stop=330, tail=500)    # 요청이 끝난 뒤에도 등이 5초 더 깜빡여도 운전자 깜빡이로 안 보임
  assert sent > 5 and not seen
  assert _drive(True, False, auto=0)[0] == 0       # 설정 끔
  assert _drive(True, False, gear=7)[0] == 0 and _drive(True, False, gear=0)[0] == 0   # R, P
  sent, seen = _drive(True, False, lever=True)
  assert sent == 0 and seen                        # 운전자가 레버를 올리면 안 보내고, 운전자 깜빡이로 보임


def test_parked_test_result_decides_auto_blinker():
  Params().put_int("K9BlinkerParkOk", 0)
  assert _run(0)                                             # 끝까지 보냈지만 차가 등 표시를 안 함
  assert Params().get_int("K9BlinkerParkOk") == 2
  assert _run(0, echo=True)                                  # 차가 등을 켰다고 표시함
  assert Params().get_int("K9BlinkerParkOk") == 1
  assert _run(0)                                             # 한 번 확인됐으면 유지
  assert Params().get_int("K9BlinkerParkOk") == 1
  Params().put_int("K9BlinkerParkOk", 0)
  assert _run(0, wheel=20) == [] and Params().get_int("K9BlinkerParkOk") == 0


def _side_cam(mode, gear=5, left=False, lever=False, blind=False, auto=0, park_ok=0, wheel=900):
  """실제 차 인터페이스로: (0x4BA로 보낸 첫 바이트들, 깜빡이 신호 수)."""
  P = Params()
  P.put_int("K9SideCam", mode)
  P.put_int("K9AutoBlinker", auto)
  P.put_int("K9BlinkerParkOk", park_ok)
  CI = _interface(CAR.KIA_K9)[0].__class__
  CP = CI.get_non_essential_params(CAR.KIA_K9)
  CP.enableBsm = True
  ci = CI(CP)
  c = structs.CarControl()
  c.leftBlinker = left
  cc, t, cam, lamp = c.as_reader(), 0, [], 0
  for i in range(300):
    t += 10_000_000
    msgs = [(0x386, wheel.to_bytes(2, 'little') * 4, 0), (0x367, bytes([0, 0, 0, 0, gear, 0, 0, 0]), 0)]
    if i % 5 == 0:
      msgs.append((0x58b, bytes([0, 1 if blind else 0]) + bytes(6), 0))
    if i % 10 == 0:
      stock = bytearray(IDLE)
      if lever:
        stock[5] |= 0x04
        stock[2] |= 0x08
      msgs.append((CGW1, bytes(stock), 0))
    ci.update([(t, msgs)])
    _, out = ci.apply(cc, t)
    cam += [m[1][0] for m in out if m[0] == 0x4BA]
    lamp += sum(m[0] == CGW1 for m in out)
  for k in ("K9SideCam", "K9AutoBlinker", "K9BlinkerParkOk"):
    P.put_int(k, 0)
  return cam, lamp


def test_side_cam_never_sends_the_turn_signal():
  assert _side_cam(0, left=True) == ([], 0)
  cam, lamp = _side_cam(1, left=True, auto=2, park_ok=2)      # 깜빡이 자동이 켜져 있어도 카메라만
  assert len(cam) > 20 and set(cam) == {2} and lamp == 0
  assert _side_cam(1) == ([], 0)
  assert set(_side_cam(2)[0]) == {2} and set(_side_cam(3)[0]) == {3}
  assert set(_side_cam(2, gear=0, wheel=0)[0]) == {2}         # P단에서 확인
  assert len(_side_cam(2, gear=7)[0]) <= 1                    # R (첫 신호를 읽기 전 한 번은 판다가 막음)
  assert len(_side_cam(2, lever=True)[0]) <= 3                # 레버를 켜면 순정에 맡김


def test_side_cam_follows_blind_spot_warning():
  cam, lamp = _side_cam(1, blind=True)
  assert len(cam) > 20 and set(cam) == {2} and lamp == 0


def test_parked_blinker_test_is_off_while_side_cam_is_on():
  Params().put_int("K9SideCam", 2)
  try:
    assert _run(0) == []                                      # 주차 깜빡이 시험(화살표)도 안 나감
  finally:
    Params().put_int("K9SideCam", 0)
