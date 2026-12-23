"""K9 시내 회전 차로 미리 가기 (12-24 진욱님: 모르는 길에서 회전 차로에 못 들어가 직진해 돌아가는 일이 잦음). 외부 의존성 없음.

티맵 차로 그림(carrotNavi.laneCurrent)은 '다음에 만나는 교차로'의 그림과 거기까지 거리다. 회전할 교차로까지의 거리와 비교하면
지금 그림이 중간 교차로 것인지, 회전할 교차로 것인지 안다(로그 000001f8-23: 회전 1298m 앞에서 그림 거리 242m = 중간 교차로).
- 중간 교차로에서 회전 쪽 맨 끝 차로로 내 경로(직진)를 갈 수 있으면: 1km 앞부터 옮기기 시작
- 맨 끝 차로가 회전 전용이면(그 차로로 가면 경로를 벗어남): 그 교차로를 지날 때까지 맨 끝 차로로는 가지 않음.
  오른쪽은 카메라로 도로 끝까지 남은 차로를 세어, 옮겨도 직진되는 차로면 옮김. 셀 수 없으면 기다림.
- 그 교차로를 지난 뒤 회전까지 남는 거리가 짧으면(150m, 또는 옮길 차로 하나에 8초씩 + 60m) 기다리지 않고 원래대로 옮김(회전을 놓치는 것이 더 나쁨).
티맵의 '지금 몇 차로'는 자주 틀려(12-21 교차검증) 쓰지 않는다."""

EARLY_M = 1000.0         # 차로 그림이 허락하면 여기서부터
SAME_M = 60.0            # 그림 거리와 회전 거리가 이 안이면 같은 교차로
ROOM_M = 150.0           # 중간 교차로를 지난 뒤 적어도 이만큼은 남아야 기다림
LANE_S, TURN_M = 8.0, 60.0   # 차로 하나 옮기는 시간(깜빡이 2초 포함), 회전 지점 바로 앞 여유
BUS = 0x40               # 버스차로 추정 표시
LANE_W = 3.5


def lane_ok(turn, avail, etc, i):
  """i번째(왼쪽부터 0) 차로로 내 경로를 갈 수 있는지. available은 그 차로 화살표 가운데 내 경로와 맞는 것."""
  a = int(avail[i])
  t = int(turn[i]) if i < len(turn) else 0
  e = int(etc[i]) if i < len(etc) else 0
  return 0 < a <= 0x3f and not a & ~t and not e & BUS


def edge_bad(turn, avail, etc, n, left):
  """회전 쪽 끝에서부터 이어서 내 경로로 갈 수 없는 차로 수. 갈 수 있는 차로가 하나도 없으면 None(그림을 믿지 않음)."""
  order = range(n) if left else range(n - 1, -1, -1)
  for k, i in enumerate(order):
    if lane_ok(turn, avail, etc, i):
      return k
  return None


def lanes_right(line_y, edge_y, edge_std, lane_w):
  """내 차로 오른쪽에 남은 차로 수(카메라). 믿기 어려우면 None. line_y: 내 차로 오른쪽 선, edge_y: 도로 끝(오른쪽 +)."""
  if edge_std > 0.5 or not 2.6 < lane_w < 4.2:
    return None
  gap = (edge_y - line_y) / lane_w
  n = round(gap)
  return n if 0 <= n <= 5 and abs(gap - n) <= 0.35 else None


class TurnLane:
  """회전 앞 차로 옮기기를 시작할 거리(m)를 정한다. None이면 원래 값."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.key = None
    self.why = ""
    self.t = 0.0
    self.last = None
    self.right_n, self.right_age = None, 99.0

  @staticmethod
  def room(left, right_n, n, v_ego):
    """중간 교차로를 지난 뒤 회전 차로까지 옮기는 데 필요한 거리(m). 옮길 차로 수를 모르면 두 차로로 봄."""
    k = right_n if not left and right_n is not None else min(2, n - 1)
    return max(ROOM_M, k * LANE_S * max(v_ego, 8.0) + TURN_M)

  def update(self, dt, left, turn_d, pic, right_n, changing, v_ego=0.0):
    """left: 좌회전, turn_d: 회전까지(m), pic: (차로 수, 거리, 화살표, 갈 수 있는 화살표, 기타 표시) 또는 None,
    right_n: 내 오른쪽 차로 수(카메라) 또는 None, changing: 차로를 옮기는 중.
    돌려주는 값: 시작 거리. 0이면 아직 옮기지 않음, None이면 원래 거리(700m)."""
    if turn_d <= 0.0 or turn_d > 3000.0:
      self.reset()
      return None
    if self.key is None or self.key[0] != left or turn_d > self.key[1] + 50.0:
      self.reset()                           # 다른 회전 안내: 앞 회전의 판단을 쓰지 않음
    self.key = (left, turn_d)
    # 카메라가 차로 수를 자주 놓침(시내 53분에 1~10초 끊김 208번): 마지막 값을 5초 유지. 차로를 옮기는 중이면 버림
    if changing:
      self.right_n = None
    elif right_n is not None:
      self.right_n, self.right_age = right_n, 0.0
    else:
      self.right_age += dt
      right_n = self.right_n if self.right_age < 5.0 else None
    if changing:
      return self.last                       # 옮기는 중에는 판단을 바꾸지 않음
    want, why = None, ""
    if pic is not None:
      n, lane_d, turn, avail, etc = pic
      if 2 <= n <= 16 and len(avail) >= n and lane_d > 0.0 and lane_d <= turn_d + SAME_M:
        bad = edge_bad(turn, avail, etc, n, left)
        if bad is not None:
          mid = lane_d < turn_d - SAME_M
          room = self.room(left, right_n, n, v_ego) - (30.0 if self.last == 0.0 else 0.0)   # 기다리던 중이면 여유를 둬 왔다 갔다 하지 않게
          if not mid:
            want, why = EARLY_M, "TURN"      # 회전할 교차로의 그림: 바로 끝 쪽으로
          elif turn_d - lane_d >= room and not left and right_n == 0:
            want, why = 0.0, "IN"            # 이미 맨 오른쪽 차로: 중간 교차로에서 옆으로 벌어지는 길로 들어가지 않게 기다림
          elif bad == 0:
            want, why = EARLY_M, "MID"       # 중간 교차로를 맨 끝 차로로도 지날 수 있음
          elif turn_d - lane_d < room:
            want, why = None, "SHORT"
          elif not left and right_n is not None and right_n > bad:
            want, why = EARLY_M, f"MID{bad}"  # 한 차로 더 가도 직진되는 차로
          else:
            want, why = 0.0, f"WAIT{bad}"
    # 그림이 깜빡 바뀌는 일이 있어(로그) 같은 판단이 1초 이어져야 바꿈. 시작 거리를 늘리는 쪽은 1초, 기다리는 쪽은 바로
    if want == 0.0 or want == self.last:
      self.t = 0.0
      self.last, self.why = want, why
    else:
      self.t += dt
      if self.t >= 1.0:
        self.t, self.last, self.why = 0.0, want, why
    return self.last
