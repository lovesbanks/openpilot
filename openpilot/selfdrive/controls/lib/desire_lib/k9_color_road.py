"""K9(12-23 진욱님) 제한속도 80~99 일반도로에서 '왼쪽이 같은 방향 차로'라는 증거를 차선 색으로 모은다. 지금은 기록만.

근거: 우리나라 중앙선은 노란색. 내 차로 왼쪽 선이 흰 점선으로 오래 이어지면 왼쪽은 같은 방향 차로다.
예전 로그 영상 59분에 돌려 본 결과(claude/lane_color_video_test_20261223.md): 노란 중앙선을 흰 점선으로 읽은 적 0번.
단 교차로 앞 좌회전 차로도 흰 점선(지방도에서 가장 길게 약 11초) → 12초 이상 이어지고 앞 500m에 교차로 안내가 없을 때만 인정.

이 모듈은 판단만 한다. 추월 요청에는 연결돼 있지 않다(기록 K9OC). 외부 의존성은 차선 색 기록 해석(marking)뿐."""
from openpilot.selfdrive.carrot.lane_type import marking

HOLD_S = 12.0          # 흰 점선이 이만큼 이어져야 인정
GAP_S = 1.0            # 색을 못 읽은 시간은 이만큼까지 봐줌(시간은 세지 않음)
MIN_V = 50 / 3.6       # 이보다 느리면 처음부터(신호 대기 중 좌회전 차로 옆에서 시간이 쌓이지 않게)
LIMIT_KPH = (80, 99)   # 100 이상은 기존 규칙, 80 미만은 추월 안 함
CROSS_M = 500.0        # 앞 이 거리 안에 티맵 차로 안내(교차로·분기)가 있으면 인정 안 함
SERVICE = 'customReservedRawData2'


class ColorRoad:
  def __init__(self):
    self.recv = 0.0
    self.marks = None
    self.t = 0.0          # 흰 점선이 이어진 시간
    self.gap = 0.0
    self.state = ""       # ""(해당 도로 아님) Y 노랑, S 실선, N 못 읽음, V 느림, L 차로 변경 중, O 마주 오는 차, X 교차로 앞, W 세는 중, OK

  def feed(self, payload, recv_time):
    """차선 색 기록을 받을 때마다. recv_time: 받은 시각(monotonic 초). 이상한 자료는 버림."""
    if recv_time <= 0 or recv_time == self.recv:
      return
    self.recv = recv_time
    try:
      self.marks = marking.parse(payload, int(recv_time * 1e9))
    except Exception:
      self.marks = None

  def _zero(self, state):
    self.t = self.gap = 0.0
    self.state = state
    return False

  def update(self, dt, now, limit_kph, v_ego, lane_change, oncoming, cross_m=None):
    """왼쪽을 같은 방향 차로로 볼 수 있으면 True. cross_m: 앞 교차로·분기 안내까지 거리(없으면 None)."""
    if not LIMIT_KPH[0] <= limit_kph <= LIMIT_KPH[1]:
      return self._zero("")
    if lane_change:
      return self._zero("L")
    if oncoming:
      return self._zero("O")
    if v_ego < MIN_V:
      return self._zero("V")
    kind, color = marking.current(self.marks, 'left', int(now * 1e9))
    if color == 'yellow':
      return self._zero("Y")
    if kind == 'solid':
      return self._zero("S")
    if kind != 'dashed' or color != 'white':
      self.gap += dt
      if self.gap > GAP_S:
        return self._zero("N")
      self.state = "N"
      return False
    self.gap = 0.0
    self.t += dt
    if cross_m is not None and 0 <= cross_m <= CROSS_M:
      self.state = "X"
      return False
    self.state = "OK" if self.t >= HOLD_S else "W"
    return self.state == "OK"

  def log(self):
    return f"K9OC:{self.state}:{int(self.t)}" if self.state else ""
