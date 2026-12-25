"""K9 깜빡이 주차 시험(k9-blinker-test 브랜치 전용): 판다가 주차 때만, 3초만, 순정 신호와 같은 모양만 내보내는지."""
import pytest

from opendbc.car.hyundai.k9_blinker_test import CGW1, LEFT, RIGHT, K9BlinkerTest, frame
from opendbc.safety.tests.libsafety import libsafety_py

LEGACY, PARAM = 23, 4 | 8 | 1024
IDLE = bytes.fromhex("03 00 80 88 c0 00 00 05")       # K9 로그 000001f8-0, P단
LAMP_R = bytes.fromhex("03 04 80 88 c0 02 10 45")     # K9 로그 000001f8-25, 진짜 오른쪽 깜빡이


class Panda:
  def __init__(self, param=PARAM, mode=LEGACY):
    self.s = libsafety_py.libsafety
    self.now = 5_000_000
    self.s.set_timer(self.now)
    assert self.s.set_safety_hooks(mode, param) == 0
    self.s.init_tests()
    self.s.set_timer(self.now)
    self.s.set_controls_allowed(False)

  def pkt(self, addr, dat, bus=0):
    return libsafety_py.make_CANPacket(addr, bus, dat)

  def rx(self, addr, dat, bus=0):
    p = self.pkt(addr, dat, bus)
    self.s.safety_rx_hook(p)
    out = libsafety_py.ffi.new("CANPacket_t *")
    return bytes(out[0].data[0:8]) if self.s.safety_rx_tx_hook(p, out) else None

  def tx(self, msg):
    return bool(self.s.safety_tx_hook(self.pkt(msg[0], msg[1], msg[2])))

  def step(self, us=0, gear=0, wheel=0, stock=IDLE):
    self.now += us
    self.s.set_timer(self.now)
    self.rx(0x367, bytes([0, 0, 0, 0, gear, 0, 0, 0]))
    w = wheel.to_bytes(2, 'little')
    self.rx(0x386, w * 4)
    return self.rx(CGW1, stock) if stock is not None else None


@pytest.mark.parametrize("side", (LEFT, RIGHT))
@pytest.mark.parametrize("lamp", (True, False))
def test_parked_frame_is_held_then_sent_behind_stock(side, lamp):
  p = Panda()
  p.step()
  f = frame(IDLE, side, lamp)
  p.s.safety_tx_buffered_for_fwd = False
  assert p.tx(f) and p.s.safety_tx_buffered_for_fwd       # 바로 보내지 않고 들고 있음
  assert p.step(50_000) == f[1]                           # 순정 신호 바로 뒤에 한 번
  assert p.step(100_000) is None                          # 두 번 보내지 않음


def test_right_frame_matches_the_real_k9_lamp():
  f = frame(bytes.fromhex("03 04 80 88 c0 00 10 05"), RIGHT, True)
  assert f == (0x541, LAMP_R, 0)


@pytest.mark.parametrize("kw", (dict(gear=6), dict(gear=7), dict(wheel=1), dict(stock=None),
                                dict(stock=bytes.fromhex("03 00 80 88 c0 02 00 45")),    # 운전자 레버
                                dict(stock=bytes.fromhex("03 00 80 88 c2 00 00 05"))))   # 비상등
def test_blocked_when_not_parked_or_driver_uses_lamps(kw):
  p = Panda()
  p.step(**kw)
  assert not p.tx(frame(IDLE, RIGHT, True))


def test_blocked_while_engaged_without_flag_and_in_other_modes():
  p = Panda()
  p.step()
  p.s.set_controls_allowed(True)
  assert not p.tx(frame(IDLE, RIGHT, True))
  for mode, param in ((LEGACY, 4 | 8), (8, PARAM), (0, 0)):   # 기능 표시 없음 / 다른 현대 모드 / 조용한 모드
    p = Panda(param, mode)
    p.step()
    assert not p.tx(frame(IDLE, RIGHT, True)), (mode, param)
    assert p.step(50_000) is None


def test_held_frame_dropped_if_state_changes_before_sending():
  for kw in (dict(gear=6), dict(wheel=3), dict(stock=bytes.fromhex("03 00 80 88 c0 04 00 05"))):
    p = Panda()
    p.step()
    assert p.tx(frame(IDLE, RIGHT, True))
    assert p.step(50_000, **kw) is None
  p = Panda()
  p.step()
  assert p.tx(frame(IDLE, RIGHT, True))
  assert p.step(200_000) is None                          # 너무 오래 들고 있던 것은 버림


def test_only_turn_signal_bits_may_differ():
  p = Panda()
  p.step()
  for i in range(8):
    for b in range(8):
      d = bytearray(IDLE)
      d[i] ^= 1 << b
      ok = (i, b) in ((5, 2), (5, 1))                     # 레버 자리 하나만 켠 것(등 꺼진 순간)만 허용
      assert p.tx((0x541, bytes(d), 0)) is ok, (i, b)
  assert not p.tx((0x541, frame(IDLE, RIGHT, True)[1], 2))
  both = bytearray(IDLE)
  both[5] |= 6
  assert not p.tx((0x541, bytes(both), 0))


def test_three_second_limit_and_rearm():
  p = Panda()
  p.step()
  sent = [bool(p.step(50_000) is not None or True) and p.tx(frame(IDLE, LEFT, True)) for _ in range(100)]   # 5초 내내 요청
  assert sent.index(False) in (59, 60, 61) and not any(sent[sent.index(False):])
  for _ in range(21):
    p.step(50_000)
  assert p.tx(frame(IDLE, LEFT, True))                    # 1초 쉰 뒤에만 다시


def test_other_tx_rules_unchanged():
  a, b = Panda(4 | 8), Panda(PARAM)
  for addr in range(0x800):
    for bus in (0, 1, 2):
      if addr != CGW1:
        m = (addr, bytes(8), bus)
        a = Panda(4 | 8)
        ra = a.tx(m)
        b = Panda(PARAM)
        assert ra == b.tx(m), (hex(addr), bus)


def test_host_side_one_shot():
  t = K9BlinkerTest()
  ms = 1_000_000
  assert t.update(2, 0, IDLE, 0, True) == []              # 켜진 채 부팅되면 실행 안 함
  assert t.update(0, 10 * ms, IDLE, 10 * ms, True) == []
  n = [bool(t.update(2, i * 10 * ms, IDLE, i * 10 * ms, True)) for i in range(2, 1000)]
  assert 45 <= sum(n) <= 50 and not any(n[295:])          # 60ms마다, 2.9초까지, 한 번만
  t.update(0, 0, IDLE, 0, True)
  assert t.update(1, 10 * ms, IDLE, 10 * ms, True)
  assert t.update(1, 80 * ms, IDLE, 80 * ms, False) == [] and t.update(1, 150 * ms, IDLE, 150 * ms, True) == []   # P에서 벗어나면 끝
  t.update(0, 0, IDLE, 0, True)
  assert t.update(1, 900 * ms, IDLE, 500 * ms, True) == []                                                        # 낡은 신호


def test_host_frames_pass_panda_for_whole_trial():
  for side in (LEFT, RIGHT):
    p, t = Panda(), K9BlinkerTest()
    p.step()
    t.update(0, 0, IDLE, 0, True)
    asked = passed = out = 0
    stock = IDLE
    for i in range(400):                                  # 4초, 10ms 주기, 순정 신호 100ms
      r = p.step(10_000, stock=stock if i % 10 == 0 else None)
      out += r is not None
      if r:                                               # 등이 실제로 켜져 순정 신호에도 표시되는 경우
        stock = bytes(x | (y & m) for x, y, m in zip(IDLE, r, (0, 0, 8, 0, 0, 0, 0, 0x40), strict=True))
      for m in t.update(side, p.now * 1000, stock, p.now * 1000, True):
        asked += 1
        passed += p.tx(m)
    assert asked == passed and asked > 40 and 26 <= out <= 31, (asked, passed, out)


def test_side_camera_trials_pass_panda_without_blinking_and_never_count():
  # 3: 레버 자리만(등 자리는 한 번도 안 켬), 4: 등 신호를 0.5초마다 하나씩만. 모두 왼쪽, 3초 안, 깜빡이 시험 통과로 안 셈
  for sel, low, high in ((3, 26, 31), (4, 5, 6)):
    p, t = Panda(), K9BlinkerTest()
    p.step()
    t.update(0, 0, IDLE, 0, True)
    out, asked = [], 0
    for i in range(600):
      r = p.step(10_000, stock=IDLE if i % 10 == 0 else None)
      if r:
        out.append((i, r))
      for m in t.update(sel, p.now * 1000, IDLE, p.now * 1000, True):
        asked += 1
        assert p.tx(m)
    assert low <= len(out) <= high and out[-1][0] - out[0][0] <= 300 and t.passed == 0, (sel, asked, len(out))
    for _, r in out:
      assert r[5] == IDLE[5] | 4 and r[7] == IDLE[7] and bool(r[2] & 0x08) == (sel == 4)
    assert t.update(sel, p.now * 1000 + 10**9, IDLE, p.now * 1000 + 10**9, True) == []      # 한 번만
    assert t.update(1, p.now * 1000 + 2 * 10**9, IDLE, p.now * 1000 + 2 * 10**9, True) == []   # 0을 거치지 않고 바꾸면 실행 안 함


DRIVE = bytes.fromhex("03 04 80 88 c0 00 10 05")      # K9 로그 000001f8-25, 주행 중 평소 신호


def test_driving_in_d_is_allowed_engaged_or_not_and_moving():
  for allowed in (False, True):
    p = Panda()
    p.s.set_controls_allowed(allowed)
    p.step(gear=5, wheel=900, stock=DRIVE)
    assert p.tx(frame(DRIVE, LEFT, True))
    assert p.step(50_000, gear=5, wheel=900, stock=DRIVE) == frame(DRIVE, LEFT, True)[1]


@pytest.mark.parametrize("kw", (dict(gear=7), dict(gear=6), dict(gear=0, wheel=900), dict(gear=5, stock=None),
                                dict(gear=5, stock=bytes.fromhex("03 04 80 88 c0 02 10 45")),    # 운전자 레버
                                dict(gear=5, stock=bytes.fromhex("03 04 80 88 c2 00 10 05"))))   # 비상등
def test_driving_blocked_in_r_n_rolling_p_or_driver_lamps(kw):
  p = Panda()
  kw = dict(dict(wheel=900, stock=DRIVE), **kw)
  p.step(**kw)
  assert not p.tx(frame(DRIVE, RIGHT, True))
  p = Panda()                                   # 같은 조건에서 D단이면 통과(위 거절이 다른 이유가 아님을 확인)
  p.step(gear=5, wheel=900, stock=DRIVE)
  assert p.tx(frame(DRIVE, RIGHT, True))


def test_driving_stops_when_gear_signal_goes_stale_or_leaves_d():
  p = Panda()
  p.step(gear=5, wheel=900, stock=DRIVE)
  assert p.tx(frame(DRIVE, RIGHT, True))
  assert p.step(50_000, gear=7, wheel=900, stock=DRIVE) is None        # 보내기 직전에 R로 바뀜
  p = Panda()
  p.step(gear=5, wheel=900, stock=DRIVE)
  p.now += 300_000
  p.s.set_timer(p.now)
  p.rx(CGW1, DRIVE)                                                    # 기어 신호만 0.3초 끊김
  assert not p.tx(frame(DRIVE, RIGHT, True))


def test_driving_limit_120_seconds_then_rearm_after_a_second():
  p = Panda()
  p.step(gear=5, wheel=900, stock=DRIVE)
  t = 0
  while t < 119_000_000:
    assert p.tx(frame(DRIVE, RIGHT, True)), t
    p.step(50_000, gear=5, wheel=900, stock=DRIVE)
    t += 50_000
  for _ in range(40):                                                  # 120초를 넘기면 계속 요청해도 막힘
    p.step(50_000, gear=5, wheel=900, stock=DRIVE)
    ok = p.tx(frame(DRIVE, RIGHT, True))
  assert not ok
  for _ in range(22):
    p.step(50_000, gear=5, wheel=900, stock=DRIVE)                     # 1.1초 쉼
  assert p.tx(frame(DRIVE, RIGHT, True))


def test_auto_blinker_host_side():
  from opendbc.car.hyundai.k9_blinker_test import DRIVE_NS, K9AutoBlinker
  b, now = K9AutoBlinker(), 1_000_000_000
  assert b.update(0, now, DRIVE, now, True) == []
  assert b.update(LEFT, now, DRIVE, now, False) == []                  # D단이 아님
  assert b.update(LEFT, now, DRIVE, now - 400_000_000, True) == []     # 순정 신호가 오래됨
  out = b.update(LEFT, now, DRIVE, now, True)
  assert out == [frame(DRIVE, LEFT, True)]
  assert b.update(LEFT, now + 10_000_000, DRIVE, now + 10_000_000, True) == []          # 0.06초 간격
  lit = bytes.fromhex("03 04 88 88 c0 00 10 05")                                        # 차가 따라 켠 왼쪽 등 표시
  t = now + 400_000_000
  assert b.update(LEFT, t, lit, t, True) == [frame(DRIVE, LEFT, False)]                 # 0.35초 뒤 꺼짐 차례, 등 표시는 빼고 만듦
  lever = bytes.fromhex("03 04 80 88 c0 02 10 45")
  t += 100_000_000
  assert b.update(LEFT, t, lever, t, True) == []                                        # 운전자 레버 → 멈춤
  t += 1_000_000_000
  assert b.update(LEFT, t, DRIVE, t, True) == []                                        # 2초 쉼
  t += 1_100_000_000
  assert b.update(LEFT, t, DRIVE, t, True)
  start, sent = t, []                                                                   # 오래 켜 두면 118초에서 멈추고, 요청이 한 번 꺼져야 다시 켬
  while t - start < DRIVE_NS + 20_000_000_000:
    t += 10_000_000
    if b.update(LEFT, t, DRIVE, t, True):
      sent.append(t)
  assert DRIVE_NS - 200_000_000 <= sent[-1] - start <= DRIVE_NS
  assert b.update(0, t, DRIVE, t, True) == []
  t += 1_200_000_000
  assert b.update(LEFT, t, DRIVE, t, True)


def test_own_lamp_mask():
  from opendbc.car.hyundai.k9_blinker_test import OwnLamp
  lit_l, lit_r = bytes.fromhex("03 04 88 88 c0 00 10 05"), bytes.fromhex("03 04 80 88 c0 00 10 45")
  o = OwnLamp()
  assert o.update(lit_l, 1, 0) == (1, 0)                       # 보낸 적 없으면 그대로(운전자 깜빡이)
  o.sent(LEFT)
  assert o.update(lit_l, 1, 0) == (0, 0)
  assert o.update(lit_r, 0, 1) == (0, 1)                       # 다른 쪽은 안 가림
  # 보내기를 멈춘 뒤에도 등이 계속 깜빡이면(원터치 5·7회) 계속 가림, 10초가 한도
  seen = [o.update(lit_l if (i // 35) % 2 == 0 else DRIVE, 1 if (i // 35) % 2 == 0 else 0, 0)[0] for i in range(1300)]
  assert not any(seen[:950]) and any(seen[1010:])
  # 등이 꺼진 채 2.5초가 지나면 풀림
  o = OwnLamp()
  o.sent(LEFT)
  for _ in range(260):
    o.update(DRIVE, 0, 0)
  assert o.update(lit_l, 1, 0) == (1, 0)
  # 왼쪽을 켜다가 바로 오른쪽으로 바꿔도 왼쪽 등의 남은 깜빡임은 계속 가림(교차검증 12-22)
  o = OwnLamp()
  o.sent(LEFT)
  o.update(lit_l, 1, 0)
  o.sent(RIGHT)
  assert o.update(bytes.fromhex("03 04 88 88 c0 00 10 45"), 1, 1) == (0, 0)
  # 운전자가 그쪽 레버를 올리면 바로 풀림, 비상등은 가리지 않음
  assert o.update(bytes.fromhex("03 04 88 88 c0 04 10 05"), 1, 0) == (1, 0)
  o.sent(LEFT)
  assert o.update(bytes.fromhex("03 04 88 88 c2 00 10 45"), 1, 1) == (1, 1)


def test_auto_blinker_frames_pass_panda_while_driving():
  from opendbc.car.hyundai.k9_blinker_test import K9AutoBlinker
  p, b, ok = Panda(), K9AutoBlinker(), 0
  for i in range(600):
    got = p.step(10_000, gear=5, wheel=900, stock=DRIVE if i % 10 == 0 else None)
    ok += got is not None
    ns = p.now * 1000
    for m in b.update(RIGHT, ns, DRIVE, ns, True):
      assert p.tx(m)
  assert ok >= 55


# ---- 옆 카메라(0x4BA): 카메라 화면 신호만, 운전자 깜빡이가 먼저 ----
CAM_OFF = bytes([1]) + bytes(7)


def _cam(p, us=50_000, stock=CAM_OFF):
  p.now += us
  p.s.set_timer(p.now)
  return p.rx(0x4BA, stock)


def test_side_cam_rides_behind_stock_in_p_and_d():
  from opendbc.car.hyundai.k9_side_cam import frame as cam
  for gear, wheel, engaged in ((0, 0, False), (5, 900, False), (5, 900, True), (5, 0, True)):
    for side, first in ((1, 2), (2, 3)):
      p = Panda()
      p.step(gear=gear, wheel=wheel)
      p.s.set_controls_allowed(engaged)
      assert not p.tx(cam(side))                              # 순정 신호를 아직 못 봄
      _cam(p, 0)
      p.s.safety_tx_buffered_for_fwd = False
      assert p.tx(cam(side)) and p.s.safety_tx_buffered_for_fwd
      assert _cam(p) == bytes([first]) + bytes(7)             # 순정 바로 뒤에 한 번만
      assert _cam(p) is None


def test_side_cam_blocked_cases():
  from opendbc.car.hyundai.k9_side_cam import frame as cam
  for gear, wheel in ((7, 0), (6, 0), (0, 5)):                # R, N, 굴러가는 P
    p = Panda()
    p.step(gear=gear, wheel=wheel)
    _cam(p, 0)
    assert not p.tx(cam(1))
  for param, mode in ((4 | 8, LEGACY), (PARAM, 8)):           # 다른 차
    p = Panda(param, mode)
    p.step(gear=5)
    _cam(p, 0)
    assert not p.tx(cam(1))
  p = Panda()
  p.step(gear=5)
  _cam(p, 0)
  for dat, bus in ((bytes(8), 0), (CAM_OFF, 0), (bytes([4]) + bytes(7), 0), (bytes([2, 1]) + bytes(6), 0), (bytes([2]) + bytes(7), 2)):
    assert not p.tx((0x4BA, dat, bus)), dat
  for first in (2, 3):                                        # 운전자 깜빡이로 순정 카메라가 켜짐
    p = Panda()
    p.step(gear=5)
    _cam(p, 0)
    assert p.tx(cam(1))
    assert _cam(p, stock=bytes([first]) + bytes(7)) is None and not p.tx(cam(1))
  p = Panda()                                                 # 오래된 요청은 버림
  p.step(gear=5)
  _cam(p, 0)
  assert p.tx(cam(1)) and _cam(p, 200_000) is None


def test_side_cam_choice():
  from opendbc.car.hyundai.k9_side_cam import K9SideCam
  def run(mode, request=0, drive=True, parked=False, lamp=False, **kw):
    out = K9SideCam().update(mode, request, 10**9, drive, parked, lamp, **kw)
    return out[0][1][0] if out else 0
  assert [run(m) for m in (0, 1, 2, 3, 4)] == [0, 0, 2, 3, 0]
  assert (run(1, 1), run(1, 2), run(2, 2), run(3, 1)) == (2, 3, 3, 2)
  assert (run(1, blind_l=True), run(1, blind_r=True), run(0, blind_l=True)) == (2, 3, 0)
  assert run(1, 2, blind_l=True) == 3                         # 옮기는 쪽이 먼저
  assert run(1, blind_l=True, blind_r=True) == 2
  assert run(2, 1, lamp=True) == 0 and run(1, blind_l=True, lamp=True) == 0      # 운전자 깜빡이
  assert run(2, drive=False) == 0 and run(2, drive=False, parked=True) == 2
  assert run(1, blind_l=True, drive=False, parked=True) == 0
  c, t, n = K9SideCam(), 10**9, []
  for i in range(400):                                        # 경고등이 1초 켜졌다 꺼짐 → 1.5초 뒤 화면 끔
    n += [i for _ in c.update(1, 0, t + i * 10_000_000, True, False, False, blind_l=i < 100)]
  assert 240 <= n[-1] <= 250 and max(b - a for a, b in zip(n, n[1:])) <= 9
  c.update(1, 0, 10**10, True, False, False, blind_r=True)
  assert c.update(1, 0, 10**10 + 10**8, True, False, False, blind_l=True, blind_r=True)[0][1][0] == 3   # 보던 쪽 유지
