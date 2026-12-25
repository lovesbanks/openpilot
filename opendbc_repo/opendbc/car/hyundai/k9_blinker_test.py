"""K9 깜빡이 주차 시험(시험 브랜치 k9-blinker-test 전용, 2026-12-22).

차의 깜빡이 상태 신호(CGW1, 0x541)를 그대로 베껴 한쪽 깜빡이 자리만 켠 뒤 3초 동안 보낸다.
바깥 등이 실제로 켜지는지는 모른다(팰리세이드는 켜졌고 K5 DL3는 계기판만 켜졌다고 함).
아이디어와 신호 자리: ssikssik/openpilot carrot-ssikssik (MIT).

P단, 바퀴 정지, 자율주행 꺼짐일 때만 보낸다. 같은 조건을 판다가 차 신호로 직접 다시 확인한다(safety_hyundai.h k9_blinker_*).
"""
CGW1 = 0x541
TRIAL_NS = 2_900_000_000     # 판다 한도 3초보다 조금 짧게
HALF_NS = 350_000_000        # 순정: 0.35초 켜짐 / 0.35초 꺼짐 (K9 로그 000001f8-25)
PERIOD_NS = 60_000_000
FRESH_NS = 250_000_000
LEFT, RIGHT = 1, 2
CAM_LEVER, CAM_PULSE = 3, 4   # 옆 카메라 시험
PULSE_NS = 500_000_000


DRIVE_NS = 118_000_000_000   # 판다 한도 120초보다 조금 짧게(신호 대기 포함)
REST_NS = 1_100_000_000      # 판다는 1초 동안 요청이 없어야 다시 허용
DRIVER_REST_NS = 2_000_000_000
TEST_OK_FRAMES = 40          # 주차 시험을 끝까지 보냈다고 볼 신호 수
OWN_FRAMES = 250             # 차가 켠 깜빡이를 운전자 깜빡이로 세지 않는 시간(carstate 100Hz 기준 2.5초)


def _clean(stock):
  """운전자 레버·비상등이 켜져 있으면 None. 아니면 등 표시를 뺀 순정 신호(차가 우리 신호를 따라 되돌려 준 표시 제거)."""
  if len(stock) != 8 or stock[4] & 0x06 or stock[5] & 0x06:
    return None
  data = bytearray(stock)
  data[2] &= ~0x18 & 0xFF
  data[7] &= ~0xC0 & 0xFF
  return data


OWN_CAP_FRAMES = 1000        # 마지막으로 보낸 뒤 10초가 지나면 더는 가리지 않음
OWN_REARM_FRAMES = 100       # 그 안에 등이 계속 깜빡이면(원터치 3·5·7회 등) 1초씩 더 가림


class OwnLamp:
  """차가 스스로 켠 깜빡이를 운전자 깜빡이로 세지 않게 가림(쪽마다 따로). carstate가 100Hz로 부름.
  운전자가 그쪽 레버를 실제로 올리면 바로 풀고, 비상등이면 가리지 않음."""

  def __init__(self):
    self.mask = [0, 0]
    self.cap = [0, 0]

  def sent(self, side):
    self.mask[side - 1], self.cap[side - 1] = OWN_FRAMES, OWN_CAP_FRAMES

  def update(self, raw, lamp_l, lamp_r):
    lamps = [lamp_l, lamp_r]
    for k, lever in ((0, 0x04), (1, 0x02)):
      self.mask[k], self.cap[k] = max(0, self.mask[k] - 1), max(0, self.cap[k] - 1)
      if len(raw) != 8 or raw[5] & lever:
        self.mask[k] = self.cap[k] = 0
      elif self.mask[k] > 0 and self.cap[k] > 0 and lamps[k]:
        self.mask[k] = max(self.mask[k], OWN_REARM_FRAMES)
      if self.mask[k] > 0 and self.cap[k] > 0 and not raw[4] & 0x06:
        lamps[k] = 0
    return lamps[0], lamps[1]


def frame(stock, side, lamp):
  data = bytearray(stock)
  data[5] |= 0x04 if side == LEFT else 0x02
  if lamp:
    if side == LEFT:
      data[2] |= 0x08
    else:
      data[7] |= 0x40
  return CGW1, bytes(data), 0


class K9BlinkerTest:
  """설정값이 0이었다가 1(왼쪽)·2(오른쪽)로 바뀔 때 한 번만 실행. 다시 하려면 0으로 돌렸다가 고른다.
  3·4(12-25)는 화살표 없이 옆 카메라만 켜지는지 보는 왼쪽 시험: 3 = 레버 자리만, 4 = 등 자리를 0.5초마다 신호 하나씩만.
  로그에서 카메라는 마지막 등 신호 뒤 0.9초쯤까지 켜져 있었다. 3·4는 깜빡이 시험 통과로 세지 않는다."""

  def __init__(self):
    self.armed = False
    self.side = 0
    self.selection = 0
    self.start = self.last = 0
    self.sent = 0
    self.echo, self.echo_ts, self.pre_lit = 0, 0, False
    self.passed = 0           # 3초 시험을 끝까지 보냄: 1 = 차가 등을 켰다고 표시함, 2 = 표시 없음(계기판만이거나 반응 없음)

  def update(self, selection, now, stock, stock_ts, parked):
    if selection not in (LEFT, RIGHT, CAM_LEVER, CAM_PULSE):
      self.armed, self.side = selection == 0, 0
      return []
    if self.armed:
      self.armed = False
      self.selection = selection
      self.side, self.start, self.last, self.sent, self.echo, self.pre_lit = RIGHT if selection == RIGHT else LEFT, now, 0, 0, 0, False
    # 운전자 레버·비상등이 켜지면 바로 끝
    clean = _clean(stock)
    over = now - self.start >= TRIAL_NS
    lamp_bit = clean is not None and stock[2 if self.side == LEFT else 7] & (0x08 if self.side == LEFT else 0x40)
    if self.side and lamp_bit and not self.sent:
      self.pre_lit = True       # 우리가 보내기 전부터 켜져 있던 등은 증거가 아님
    if self.side and lamp_bit and self.sent and not self.pre_lit and stock_ts != self.echo_ts:
      self.echo_ts = stock_ts   # 새로 받은 순정 신호마다 한 번만 셈
      self.echo += 1            # 차(BCM)가 자기 신호에 그쪽 등을 켰다고 표시함 = 차가 우리 신호를 받아들임
    if self.side and over and self.sent >= TEST_OK_FRAMES and self.selection in (LEFT, RIGHT):
      self.passed = 1 if self.echo >= 2 else 2
    if not self.side or selection != self.selection or not parked or clean is None or stock_ts <= 0 or not 0 <= now - stock_ts <= FRESH_NS or over:
      self.side = 0
      return []
    if self.last and now - self.last < (PULSE_NS if selection == CAM_PULSE else PERIOD_NS):
      return []
    self.last = now
    self.sent += 1
    lamp = selection == CAM_PULSE or (selection != CAM_LEVER and (now - self.start) // HALF_NS % 2 == 0)
    return [frame(clean, self.side, lamp)]


class K9AutoBlinker:
  """주행(D단) 중 차가 스스로 옮기거나 도는 쪽 깜빡이. side 0이면 바로 멈춤. 운전자 레버·비상등이 항상 우선."""

  def __init__(self):
    self.side = 0
    self.start = self.last = self.session = 0
    self.rest_until = 0
    self.spent = False        # 한 요청을 118초 다 썼음: 요청이 한 번 꺼져야 다시 켬(끝없이 켜 두지 않음)

  def update(self, side, now, stock, stock_ts, drive):
    clean = _clean(stock)
    if side not in (LEFT, RIGHT):
      self.spent = False
    elif self.spent:
      return []
    if clean is None:            # 운전자가 켬: 2초 쉬고 다시 판단
      self.side, self.rest_until = 0, now + DRIVER_REST_NS
      return []
    if side not in (LEFT, RIGHT) or not drive or stock_ts <= 0 or not 0 <= now - stock_ts <= FRESH_NS:
      self.side = 0
      return []
    if now < self.rest_until:
      return []
    if side != self.side:
      if not self.last or now - self.last >= REST_NS:
        self.session = now
      self.side, self.start = side, now
    if now - self.session >= DRIVE_NS:      # 판다 한도 전에 스스로 멈춤
      self.side, self.rest_until, self.last, self.spent = 0, now + REST_NS, 0, True
      return []
    if self.last and now - self.last < PERIOD_NS:
      return []
    self.last = now
    return [frame(clean, self.side, (now - self.start) // HALF_NS % 2 == 0)]
