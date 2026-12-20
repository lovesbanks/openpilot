"""K9 차로 안 정지 차량 앞에서 멈추기 판단(외부 의존성 없음).

차로 가운데를 막고 서 있는 차(또는 차선에 걸쳐 있어 차로 안에서 비켜갈 수 없는 차)를 레이더+카메라로 확인하면
그 앞 STOP_GAP에서 멈추는 데 필요한 감속도를 계산한다. 판단만 하며, 실제 감속은 호출한 쪽이 한다.
갓길·차선에 살짝 걸친 차는 edge_avoid.py(차로 안에서 비켜가기)가 맡고, 그쪽이 '막힘'이라고 하면 여기서 멈춘다."""

STOP_GAP = 6.0          # 정지 차량 뒤 이 거리에서 멈춤(m)
# 차로 안에서 최대 0.8m까지 비켜도 옆 간격이 모자라면 '막힘'으로 본다(edge_avoid.py와 같은 기준).
# 옆 간격 = |y| - 차 반폭 0.95 - 내 차 반폭 0.95 + 비켜가기 0.64  →  |y| < 1.26 + 최소 간격이면 막힘
PASS_BASE_Y = 1.26
MIN_MARGIN_LO, MIN_MARGIN_HI = 0.35, 0.6     # 저속(30km/h 이하) / 고속(80km/h 이상) 최소 옆 간격
CONFIRM_S = 0.5         # 이 시간 연속으로 보여야 인정
START_DECEL = 1.2       # 필요한 감속이 이만큼 되면 감속 시작(m/s²)
MAX_DECEL = 3.5         # 이보다 세게는 요청하지 않음
LOOK_MAX = 150.0
STAT_V = 1.0
MIN_START_V = 30 / 3.6  # 이 속도 아래에서는 새로 시작하지 않음


class StopJudge:
  def __init__(self):
    self.seen_t = 0.0
    self.active = False
    self.state = 'idle'     # idle / watch / brake / late / hold
    self.need = 0.0
    self.dist = 0.0
    self.block_y = PASS_BASE_Y + MIN_MARGIN_HI

  def update(self, dt, v_ego, objs, blocked_x=None):
    """objs: [(x, y, v_ground)] 레이더와 카메라가 함께 본 물체. blocked_x: 비켜가기 쪽이 '막힘'이라고 한 물체의 거리.
    돌려주는 값: 목표 가속도(m/s², 음수) 또는 None."""
    f = min(1.0, max(0.0, (v_ego - 30 / 3.6) / (50 / 3.6)))
    block_y = PASS_BASE_Y + MIN_MARGIN_LO + f * (MIN_MARGIN_HI - MIN_MARGIN_LO)
    if self.active:
      block_y = max(block_y, self.block_y)    # 감속을 시작한 물체는 속도가 줄어도 계속 '막힘'으로 본다(멈췄다 풀었다 하지 않게)
    else:
      self.block_y = block_y
    cand = [x for x, y, vg in objs if abs(vg) < STAT_V and 3.0 < x < LOOK_MAX and abs(y) < block_y]
    if blocked_x is not None and 3.0 < blocked_x < LOOK_MAX:
      cand.append(blocked_x)
    if not cand:
      self.seen_t = 0.0
      self.active = False
      self.state = 'idle'
      self.need = 0.0
      return None
    d = min(cand)
    self.dist = d
    self.seen_t += dt
    self.need = v_ego * v_ego / (2.0 * max(d - STOP_GAP, 0.5))
    if self.seen_t < CONFIRM_S:
      self.state = 'watch'
      return None
    if v_ego < 0.3 and d < STOP_GAP + 3.0:
      self.active = True
      self.state = 'hold'
      return -1.0
    if not self.active and v_ego < MIN_START_V:
      self.state = 'watch'       # 저속 정체는 기존 앞차 추종이 맡는다
      return None
    if not self.active and self.need < START_DECEL:
      self.state = 'watch'
      return None
    self.active = True
    self.state = 'late' if self.need > MAX_DECEL else 'brake'
    return -min(MAX_DECEL, max(START_DECEL, self.need * 1.05))


CAP_DECEL = 2.5         # 속도 상한 계산에 쓰는 감속(m/s²): 이 감속으로 STOP_GAP 앞에 설 수 있는 속도까지만 허용
MATCH_DX, MATCH_DY, LEAD_PROB = 6.0, 1.5, 0.5
LEAD_STAT_V = 2.0       # 카메라가 본 차의 속도가 이 아래여야 '정지'(m/s)


def _line_at(xs, ys, x):
  if len(xs) < 2 or x < xs[0] or x > xs[-1]:
    return None
  for i in range(1, len(xs)):
    if xs[i] >= x:
      if xs[i] <= xs[i - 1]:
        return None
      f = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
      return ys[i - 1] + f * (ys[i] - ys[i - 1])
  return None


def fused_objects(leads, radar, left, right, probs):
  """레이더와 카메라가 함께 본 물체만, 옆 위치를 차로 중앙 기준으로 바꿔 돌려준다.
  leads: [(prob, x, y, v)] 카메라 차량, radar: [(dRel, y, v_ground)] (y 오른쪽 +), left/right: (xs, ys) 내 차로 선, probs: 선 확률.
  차로 선이 둘 다 잘 보이지 않으면 빈 목록(판단하지 않음)."""
  if probs[0] < 0.5 or probs[1] < 0.5:
    return []
  out = []
  for d, y, vg in radar:
    # 카메라가 본 차도 멈춰 있어야 한다(달리는 앞차 근처의 육교·표지판 같은 정지 레이더 물체를 앞차로 착각하지 않게)
    if not any(p >= LEAD_PROB and abs(lx - d) < MATCH_DX and abs(ly - y) < MATCH_DY and abs(lv) < LEAD_STAT_V for p, lx, ly, lv in leads):
      continue
    yl, yr = _line_at(left[0], left[1], d), _line_at(right[0], right[1], d)
    if yl is None or yr is None or not (2.5 < yr - yl < 4.5):
      continue
    out.append((d, y - 0.5 * (yl + yr), vg))
  return out


def speed_cap_kph(judge, accel):
  """StopJudge 결과를 속도 상한(km/h)으로. 감속할 필요가 없으면 None."""
  if accel is None:
    return None
  if judge.state == 'hold':
    return 0.0
  return 3.6 * (2.0 * CAP_DECEL * max(judge.dist - STOP_GAP, 0.0)) ** 0.5
