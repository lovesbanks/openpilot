"""K9 추월 뒤 2차로 복귀 규칙(12-25 진욱님 규칙 1~5번, 외부 의존성 없음). 기준값은 주행기록 7.4시간(추월 뒤 복귀 28번)에서 정함.

- 2차로 앞차가 내 설정 속도보다 느리면 1차로로 계속 가서 그 차까지 추월, 같거나 빠르거나 앞차가 없으면 복귀.
  설정 속도는 계기판 값이라(110 = 실제 105) 실제 속도로 바꿔 견줌.
- 같은 상태가 3초 이어질 때만 바꿈(기록: 바로 판단하면 72분에 66번, 여유 시속 3 + 3초면 5번 뒤집힘). 바뀌는 중에는 복귀하지 않음.
- 옆·뒤차(앞질러서 레이더에서 사라진 차)는 k9_passed_car 의 return_block 이 봄.
"""
SLOW_MARGIN = 3.0 / 3.6     # 설정보다 이만큼 느려야 '느린 차', 설정 이상이면 '빠른 차', 그 사이는 앞 판단 유지
HOLD_S = 3.0
LOOK_M = 150.0              # 이 안의 앞차만(기록: 느린 차는 대개 80~100m에서 처음 보임)
OWN_LANE_M = 60.0           # 이보다 가까운 앞차는 옆 위치를 믿을 수 있어, 내 차로 앞차면 '2차로 앞차'로 보지 않음
OWN_LANE_Y = 1.2


def set_speed_ms(v_cruise_kph, v_ego, v_ego_cluster):
  """계기판 설정 속도 → 실제 속도(m/s). 비율이 이상하면 기록의 가운데 값 1.047."""
  r = v_ego_cluster / v_ego if v_ego > 5.0 else 0.0
  return v_cruise_kph / 3.6 / (r if 0.98 <= r <= 1.10 else 1.047)


def front_car(v_ego, rights, leads):
  """2차로 앞차 (거리, 속도) 또는 None. rights: (d, v) 오른쪽 목록, leads: (d, v, 내 차로 가운데에서 옆 거리) 앞차 목록.
  멀리 있는 2차로 차는 레이더가 '앞차'로 넘기기도 함(로그 00000204 857초: 106m 앞 시속 87)."""
  c = [(d, v) for d, v in rights if 0.0 < d < LOOK_M and v > 6.0]
  c += [(d, v) for d, v, y in leads if 0.0 < d < LOOK_M and v > 6.0 and not (d < OWN_LANE_M and abs(y) < OWN_LANE_Y)]
  return min(c) if c else None


class ReturnFront:
  def __init__(self):
    self.want = None        # 확정된 판단: True = 계속 추월
    self.cur = None         # 지금 상태
    self.t = 0.0

  def update(self, dt, v_set, front):
    """앞차 때문에 복귀하지 말아야 하면 True(상태가 바뀌어 3초 확인 중일 때도 True)."""
    if front is None:
      s = False
    elif front[1] < v_set - SLOW_MARGIN:
      s = True
    elif front[1] >= v_set:
      s = False
    else:
      s = True if self.want is None else self.want
    self.t = self.t + dt if s == self.cur else 0.0
    self.cur = s
    if self.t >= HOLD_S - 1e-6:
      self.want = s
    return self.want is not False or s


# ---- 스스로 복귀할 때만(12-27 교차검증): 옮길 차로에 선 차·아주 느린 차 ----
AUTO_TTC_S = 8.0            # 이 시간 안에 닿을 차가 있으면 들어가지 않음(옮기는 데 약 4초)
AUTO_LOOK_M = 180.0
AUTO_BAND = (2.0, 5.2)      # 옆 차로 폭 안(내 차로 가운데에서 오른쪽으로 m). 가드레일·표지판은 대개 이보다 바깥
AUTO_SEEN_S = 0.15


class SlowRight:
  """rights: (거리, 상대 속도, 내 차로 가운데에서 오른쪽으로 떨어진 거리). 막아야 하면 True."""
  def __init__(self):
    self.t = self.hold = 0.0

  def update(self, dt, rights):
    hit = any(5.0 < d < AUTO_LOOK_M and v < -1.0 and d / -v < AUTO_TTC_S and AUTO_BAND[0] <= y <= AUTO_BAND[1] for d, v, y in rights)
    self.t = min(1.0, self.t + dt) if hit else max(0.0, self.t - dt)
    self.hold = 1.5 if self.t >= AUTO_SEEN_S - 1e-6 else max(0.0, self.hold - dt)
    return self.hold > 0.0
