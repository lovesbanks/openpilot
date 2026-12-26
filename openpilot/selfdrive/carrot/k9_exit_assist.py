"""K9 고속도로 진출 보조 계산(외부 의존성 없음).

1) 분기 차선변경 시작 거리 자동 계산: 카메라가 본 도로 끝까지의 거리로 옮겨야 할 차로 수를 세고,
   차로 하나당 12초(이동 약 6초 + 안전 확인 대기)를 잡아 시작 거리를 정한다.
   (티맵의 '현재 차로' 값은 실제 차로와 맞지 않는 것을 2026-12-17 로그에서 확인해 쓰지 않는다.)
2) 틈 만들기: 미리 차로 옮기기(NOO)나 진출 차선변경이 옆 차 때문에 기다리는 중이면, 레이더로 옆 차로의 틈을 골라 속도를 맞춘다.
   (12-23 진욱님 "그 아이디어 올려봐") 정해진 폭과 시간 안에서만 낮추고, 설정 속도보다 올리지는 않는다."""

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


# ---- 오른쪽으로 나가기 전에 미리 80까지(12-26 진욱님 "100키로에서 속도 80까지 줄여주는 로직, 너무 줄이지 말고") ----
SLOW_KPH = 80.0                  # 이 규칙은 이보다 느리게 만들지 않음(램프 커브 감속은 원래대로 따로)
SLOW_DONE_M = 400.0              # 분기점 이 거리 앞에서 80이 되게(나가는 차로는 대개 200~400m 앞에서 열림)
SLOW_MAX_M = 1100.0              # 이보다 멀면 하지 않음
SLOW_DECEL = 0.5                 # m/s^2, 부드럽게. 늦게 시작해도 이보다 세게 줄이지 않음


SLOW_EDGE_M = 5.2                # 차 가운데~오른쪽 도로 끝이 이 안이면 맨 오른쪽 차로(차로 반 1.8 + 갓길). 옆에 한 차로가 더 있으면 약 6m 이상


class ExitSlow:
  """맨 오른쪽 차로에서 오른쪽 분기·나들목을 앞두면 속도 상한을 80까지 천천히 낮춘다. 상한이 없으면 250."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.dist, self.cap, self.used_up = None, None, False
    self.last_t = self.away_t = self.gone_t = 0.0

  def update(self, dist, v_kph, edge_m, left_lamp, blocked, dt, valid=True):
    """edge_m: 차 가운데~오른쪽 도로 끝(m, 모르면 None). left_lamp: 왼쪽 깜빡이(본선에 남겠다는 뜻). blocked: 진욱님이 밀어냄.
    valid: 고속도로·자동차전용도로의 오른쪽 분기 안내 중인지."""
    dt = max(0.0, min(0.5, dt))
    # 안내가 끊기거나 거리가 튄 것이 잠깐이면 무시(분기 바로 앞에서 다시 속도를 내지 않게)
    if valid and self.cap is not None and self.dist is not None and self.dist + 100.0 < dist < 600.0:
      self.dist = dist                # 줄이는 중 남은 거리가 고쳐진 것(다음 분기는 보통 더 멂): 상한 유지
    if not valid or dist <= 0 or (self.dist is not None and dist > self.dist + 100.0):
      self.gone_t += dt
      if self.gone_t < (0.3 if valid and dist > 0 else 1.0):
        return 250.0 if self.cap is None else self.cap
      self.reset()
      if not valid or dist <= 0:
        return 250.0
    self.gone_t = 0.0
    self.dist = dist
    if blocked:
      self.used_up = True             # 이 분기에서는 다시 안 함
    self.last_t = min(1.0, self.last_t + dt) if edge_m is not None and 0.5 < edge_m < SLOW_EDGE_M else max(0.0, self.last_t - dt)
    self.away_t = self.away_t + dt if (edge_m or 0.0) > 9.5 and dist > 450.0 else 0.0   # 오른쪽에 두 차로 이상: 가운데 차로로 나온 것(가까우면 나가는 차로가 열린 것)
    if left_lamp or self.away_t >= 1.0:
      self.last_t = 0.0
    if left_lamp or self.used_up or dist > SLOW_MAX_M or self.away_t >= 1.0:
      self.cap = None
      return 250.0
    if self.cap is None:
      if self.last_t < 0.99:          # 맨 오른쪽 차로가 1초 이어질 때만 시작(가운데·1차로에서 80으로 달리지 않게)
        return 250.0
      self.cap = max(SLOW_KPH, v_kph) + 5.0
    left = max(0.0, dist - SLOW_DONE_M)
    want = 3.6 * ((SLOW_KPH / 3.6) ** 2 + 2.0 * SLOW_DECEL * left) ** 0.5
    if want >= self.cap:
      self.cap = want                 # 아직 줄일 때가 아님
    else:
      # 내 속도보다 한참 위에 있던 상한은 바로 내려오고, 그다음부터는 정한 세기로만
      self.cap = max(want, min(self.cap, max(SLOW_KPH, v_kph) + 5.0) - SLOW_DECEL * 3.6 * dt)
    return self.cap


def noo_wait(desire_log, side):
  """desireLog에서 NOO가 그쪽('L'/'R')으로 옮기려다 멈춘 이유. 옆 차 때문이면 'SIDE'·'BSD'·'FRONT', 옮길 수 있으면 'READY', 그 밖은 ''."""
  try:
    if " |K9ONC:L" in desire_log and side == 'L':
      return ""                      # 왼쪽이 마주 오는 차로: 틈을 만들 일이 아님
    parts = desire_log.split(f" |K9NOO:{side}:", 1)[1].split(" ", 1)[0].split(":")
    reason = parts[1]
  except Exception:
    return ""
  if "WAIT" in parts or "RDY" in parts:      # 차선변경 대기 중: 옆 차 때문이면 WAIT, 깜빡이 확인 중이면 RDY
    return "SIDE" if "WAIT" in parts else "READY"
  return reason if reason in ("SIDE", "BSD", "FRONT") else "READY" if reason in ("OK", "GO", "START") else ""


class GapMaker:
  """옮겨야 할 쪽 옆 차로에 차가 있어 기다릴 때, 옆 차로의 틈을 골라 속도를 맞춘다. 돌려주는 값: 속도 상한(km/h) 또는 None.

  - 'pass': 옆 차가 나보다 느려 곧 지나치고 그 앞에 들어갈 틈이 보이면 속도를 줄이지 않고 그대로 지나간다.
  - 'slow': 그 밖에는 속도를 조금 낮춰 옆 차 뒤 틈으로 들어갈 자리를 만든다. 설정 속도보다 올리는 일은 없다.
  틈이 나면(READY) 깜빡이 2초 확인이 끝날 때까지 낮춘 속도를 유지한다(다시 빨라져 옆 차를 따라잡지 않게)."""
  DROP_KPH = 8.0          # 처음 속도에서 낮추는 폭
  MAX_DROP_KPH = 12.0     # 옆 차가 조금 느릴 때도 이보다 더 낮추지 않음
  UNDER_KPH = 6.0         # 옆 차보다 이만큼 느리게
  MIN_KPH = 60.0          # 이 속도 아래로는 낮추지 않음
  RAMP_KPH_S = 1.8        # 상한을 초당 이만큼만 낮춤(0.5m/s², 급히 줄이지 않게)
  WAIT_S = 2.0            # 대기가 이 시간 넘게 이어져야 시작
  MAX_S = 20.0            # 한 번에 이 시간까지만(틈이 난 뒤 유지 시간 포함)
  READY_S = 5.0           # 틈이 난 뒤 유지하는 시간
  LOST_S = 0.5            # 대기 신호가 이만큼 끊기면 끝
  COOLDOWN_S = 20.0
  MIN_DIST, MAX_DIST = 150.0, 2000.0    # 분기까지 거리. 2km 밖은 아직 여유가 있어 속도를 건드리지 않음
  SIDE_REAR = -12.0
  GAP_M, GAP_T = 25.0, 1.2              # 앞차와 벌릴 간격(차로 변경 간격 확인과 같은 기준)
  PASS_MS, PASS_S = 1.5, 8.0            # 이만큼 빠르고 이 시간 안에 지나칠 수 있으면 'pass'
  LEAVE_MS = 2.0                        # 앞쪽 차가 이만큼 더 빠르면 저절로 멀어지므로 기다리기만 함
  MOVING_MS = 30 / 3.6                  # 이보다 느린 물체는 옆 차로 '달리는 차'로 보지 않음(가드레일·정차)

  def __init__(self):
    self.wait_t = 0.0
    self.active_t = 0.0
    self.ready_t = 0.0
    self.lost_t = 0.0
    self.cool_t = 0.0
    self.v0 = 0.0
    self.goal = 0.0
    self.target = None
    self.state = 'idle'

  def _stop(self, state='done'):
    self.target = None
    self.wait_t = self.ready_t = self.lost_t = self.active_t = 0.0
    self.cool_t = self.COOLDOWN_S
    self.state = state
    return None

  def choose(self, side_objs, v_ego):
    """('none'|'pass'|'slow', 기준이 되는 옆 차 속도 m/s 또는 None). side_objs: [(dRel, vRel)]"""
    need = max(self.GAP_M, v_ego * self.GAP_T)
    cars = sorted((d, v) for d, v in side_objs if d > self.SIDE_REAR and v_ego + v > self.MOVING_MS)
    near = [c for c in cars if c[0] < need and not (c[0] >= 0 and c[1] >= self.LEAVE_MS)]   # 앞에서 멀어지는 차는 저절로 비켜 감
    if not near:
      return 'none', None
    ahead = [c for c in cars if c[0] >= need]
    room = not ahead or ahead[0][0] - near[-1][0] >= 2 * need      # 지나친 뒤 앞·뒤로 벌릴 자리
    if room and all(v <= -self.PASS_MS and (d + 10.0) / -v <= self.PASS_S for d, v in near):
      return 'pass', None
    v_side = v_ego + min(v for _, v in near)
    if (v_ego - v_side) * 3.6 > self.MAX_DROP_KPH - self.UNDER_KPH or v_side * 3.6 - 3.0 < self.MIN_KPH:
      return 'pass', None                    # 줄여도 그 차보다 느려지지 못함: 줄이면 옆에 오래 묶이므로 지나가는 쪽
    return 'slow', v_side

  def update(self, dt, allowed, waiting, ready, lc_running, side_objs, v_ego_kph, dist_to_turn, blind=False):
    """allowed: 경로가 그쪽·고속 도로·운전자 개입 없음, waiting: 옆 차 때문에 차로 변경 대기, ready: 틈이 나 곧 옮김,
    side_objs: [(dRel, vRel)] 그쪽 바로 옆 차로의 차, blind: 그쪽 사각지대 경고."""
    self.cool_t = max(0.0, self.cool_t - dt)
    base = allowed and not lc_running and self.MIN_DIST < dist_to_turn < self.MAX_DIST
    v_ego = v_ego_kph / 3.6
    if self.target is not None:
      self.active_t += dt
      self.ready_t = self.ready_t + dt if ready else 0.0
      self.lost_t = 0.0 if (waiting or ready) else self.lost_t + dt
      if not base or self.active_t > self.MAX_S or self.ready_t > self.READY_S or self.lost_t > self.LOST_S:
        return self._stop()
      if waiting and self.choose(side_objs, v_ego)[0] == 'pass':
        return self._stop()                  # 옆 차가 느려져 지나칠 수 있게 됨: 더 줄이지 않음
      self.target = max(self.goal, self.target - self.RAMP_KPH_S * dt)
      return self.target
    kind, v_side = self.choose(side_objs, v_ego) if (base and waiting) else ('none', None)
    if kind == 'none' and base and waiting and blind:
      kind = 'slow'                          # 앞 레이더에는 없지만 사각지대에 차: 살짝 늦춰 먼저 보냄
    if kind != 'slow' or v_ego_kph <= self.MIN_KPH + 2:
      self.wait_t = 0.0
      self.state = 'pass' if kind == 'pass' else 'idle'
      return None
    self.wait_t += dt
    self.state = 'wait'
    if self.wait_t >= self.WAIT_S and self.cool_t <= 0.0:
      goal = v_ego_kph - self.DROP_KPH
      if v_side is not None:
        goal = max(v_ego_kph - self.MAX_DROP_KPH, min(goal, v_side * 3.6 - self.UNDER_KPH))
      self.v0, self.goal = v_ego_kph, max(self.MIN_KPH, goal)
      self.target = max(self.goal, v_ego_kph - self.RAMP_KPH_S * dt)
      self.active_t = self.ready_t = self.lost_t = 0.0
      self.state = 'slow'
    return self.target


class CityGapMaker(GapMaker):
  """K9(12-24 진욱님) 시내 좌·우회전 앞 차로 옮기기용: 낮은 속도에 맞춘 값. 규칙은 같음(천천히 8~12km/h 낮춤, 최저 30, 한 번에 15초까지)."""
  MIN_KPH = 30.0
  WAIT_S = 1.5
  MAX_S = 15.0
  COOLDOWN_S = 10.0
  MIN_DIST, MAX_DIST = 80.0, 1000.0
  GAP_M, GAP_T = 12.0, 1.0
  MOVING_MS = 15 / 3.6
