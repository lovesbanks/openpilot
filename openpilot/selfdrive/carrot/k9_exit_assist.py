"""K9 고속도로 진출 보조 계산(외부 의존성 없음).

1) 분기 차선변경 시작 거리 자동 계산: 카메라가 본 도로 끝까지의 거리로 옮겨야 할 차로 수를 세고,
   차로 하나당 12초(이동 약 6초 + 안전 확인 대기)를 잡아 시작 거리를 정한다.
   (티맵의 '현재 차로' 값은 실제 차로와 맞지 않는 것을 2026-12-17 로그에서 확인해 쓰지 않는다.)
2) 틈 만들기: 진출 차선변경이 옆 차 때문에 기다리는 중이면 속도를 조금 낮춰 옆 차 뒤로 들어갈 틈을 만든다.
   옆 차로의 차가 나란히 달릴 때만, 정해진 폭과 시간 안에서만 낮춘다."""

LANE_W = 3.5
HALF_CAR_AND_MARGIN = 2.8      # 내 차 반폭 + 갓길 최소 폭
SEC_PER_LANE = 12.0
BASE_DIST = 250.0
MAX_DIST = 1500.0


def lanes_to_side(edge_dist, edge_std):
  """내 차에서 도로 끝까지의 거리(m, 양수)로 그쪽에 남은 차로 수. 믿기 어려우면 None."""
  if edge_dist is None or edge_std is None or not (0.5 < edge_dist < 20.0) or edge_std > 0.8:
    return None
  return max(0, min(4, int((edge_dist - HALF_CAR_AND_MARGIN) // LANE_W)))


def fork_start_dist(v_ms, lanes):
  """옮길 차로 수에 맞는 분기 차선변경 시작 거리(m). 옮길 차로가 없으면 0(원래 값 사용)."""
  if lanes is None or lanes <= 0 or v_ms <= 0:
    return 0.0
  return min(MAX_DIST, BASE_DIST + lanes * SEC_PER_LANE * v_ms)


class GapMaker:
  """진출 차선변경이 옆 차 때문에 대기할 때의 감속 판단. 돌려주는 값: 목표 속도(km/h) 또는 None."""
  DROP_KPH = 8.0          # 현재 속도에서 낮추는 폭
  MIN_KPH = 60.0          # 이 속도 아래로는 낮추지 않음
  WAIT_S = 2.0            # 대기가 이 시간 넘게 이어져야 시작
  MAX_S = 15.0            # 한 번에 이 시간까지만
  COOLDOWN_S = 20.0
  SIDE_REAR, SIDE_FRONT = -12.0, 30.0   # 옆 차가 이 범위(m)에 있으면 '나란히'
  PACE_MS = 3.0           # 옆 차와의 속도 차가 이보다 작으면 나란히 달리는 것

  def __init__(self):
    self.wait_t = 0.0
    self.active_t = 0.0
    self.cool_t = 0.0
    self.target = None
    self.state = 'idle'

  def update(self, dt, fork_active, lc_waiting, lc_running, side_objs, v_ego_kph, dist_to_turn):
    """side_objs: [(dRel, vRel)] 진출 방향 옆 차로의 차."""
    self.cool_t = max(0.0, self.cool_t - dt)
    pacing = any(self.SIDE_REAR < d < self.SIDE_FRONT and abs(v) < self.PACE_MS for d, v in side_objs)
    ok = fork_active and lc_waiting and not lc_running and pacing and v_ego_kph > self.MIN_KPH + 2 and 150 < dist_to_turn < 1500
    if self.target is not None:
      self.active_t += dt
      if not ok or self.active_t > self.MAX_S:
        self.target = None
        self.cool_t = self.COOLDOWN_S
        self.wait_t = 0.0
        self.state = 'done'
      return self.target
    self.wait_t = self.wait_t + dt if ok else 0.0
    self.state = 'wait' if ok else 'idle'
    if ok and self.wait_t >= self.WAIT_S and self.cool_t <= 0.0:
      self.target = max(self.MIN_KPH, v_ego_kph - self.DROP_KPH)
      self.active_t = 0.0
      self.state = 'slow'
    return self.target
