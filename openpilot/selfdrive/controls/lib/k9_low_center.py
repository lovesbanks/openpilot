"""K9 저속 차로 중앙 잡기(12-25 진욱님 "서행에서 중앙 유지 못 함, 전에는 안 그랬어", 외부 의존성 없음).

로그 00000208--8e32612805 2~5번 구간(고속도로 정체, 시속 3~30): 25cm 넘게 벗어난 시간 33%, 진욱님이 1분에 1.7번 핸들을 잡음.
옛 모델 정체 24분(000001ef, 12-17)은 13%, 1분에 0.24번. 새 모델(Scarab)은 25cm 벗어나도 그 자리 그대로 가는 길을 그림
(18m 앞에서 20cm, 옛 모델은 6cm). 차선 중앙 보정(LaneCenterBlend)은 시속 30 아래에서 꺼져 있어 잡아 주는 것이 없었음.

고침: 시속 30 아래(30~40은 줄여 감)에서 양쪽 차선이 뚜렷하면, 앞쪽 차로 가운데로 가는 데 필요한 만큼과 모델이 정한 만큼의 차이를
작은 한도(곡률 0.0015 = 핸들 약 4도) 안에서만 더함. 돌려주는 값: 더할 곡률(1/m, 오른쪽 +). 조건이 안 맞으면 천천히 0으로."""
import math

V_FULL, V_ZERO = 30.0 / 3.6, 40.0 / 3.6
V_MIN = 0.5
K_MAX = 1.5e-3          # 더하는 곡률 한도(1/m). 시속 30에서 옆 가속 0.1m/s²
K_RATE = 1.5e-3         # 1초에 바뀌는 양
AHEAD_S, AHEAD_MIN, AHEAD_MAX = 3.2, 16.0, 28.0     # 빠를수록 멀리 보고 부드럽게(교차검증: 핸들 뻑뻑함이 있으면 시속 25~30에서 천천히 흔들릴 수 있음)
PROB_MIN = 0.7
STD_MAX = 0.3           # 차선 위치가 이보다 흐릿하면 안 함
WIDTH_MIN, WIDTH_MAX, WIDTH_CHANGE = 2.5, 4.0, 0.35  # 12-25: 2.7 → 2.5. 서부간선로 차로 폭이 2.6~2.8m라 거의 쉬고 있었음
                                                     # 차로 폭, 앞쪽에서 폭이 이만큼 달라지면(갈라짐·합쳐짐) 안 함
NARROW_M, SIDE_NEAR_NARROW_M = 2.7, 2.7   # 좁은 차로에서는 옆 차가 이보다 가까우면 그쪽으로 안 감
OFF_MAX = 0.75          # 가운데에서 이보다 멀면 차로를 옮기는 중일 수 있어 안 함
ROAD_K_MAX = 0.006      # 반경 170m보다 급한 굽이·교차로 회전은 모델에 맡김
MODEL_AWAY_M = 0.35     # 모델이 앞쪽에서 가운데 반대로 이만큼 더 벗어나려 하면(장애물 비켜 가기) 안 함
READY_S = 0.5           # 조건이 이만큼 이어져야 시작
HAND_HOLD_S = 1.0       # 진욱님이 핸들을 놓은 뒤 이만큼 쉼
SIDE_NEAR_M, SIDE_D = 2.3, (-3.0, 15.0)   # 옮겨 갈 쪽 옆 차가 이보다 가까이 붙어 있으면 그쪽으로는 안 감


def _interp(x, xs, ys):
  if not x >= xs[0] or x > xs[-1]:
    raise ValueError
  for i in range(1, len(xs)):
    if x <= xs[i]:
      a, b = xs[i - 1], xs[i]
      return ys[i] if b <= a else ys[i - 1] + (ys[i] - ys[i - 1]) * (x - a) / (b - a)
  raise ValueError


class LowCenter:
  def __init__(self):
    self.k = 0.0          # 지금 더하는 곡률
    self.want = 0.0       # 한도를 넘지 않는 목표(기록 모드에서도 셈)
    self.why = "off"
    self._ready = 0.0
    self._hand = 0.0

  def _target(self, v, lat_active, busy, hand, l_prob, r_prob, line_x, left_y, right_y, path_x, path_y, model_k, side):
    """(더할 곡률 목표, 이유)"""
    if not lat_active:
      return 0.0, "lat"
    if not V_MIN <= v < V_ZERO:
      return 0.0, "speed"
    if busy:
      return 0.0, "busy"
    if hand or self._hand > 0.0:
      return 0.0, "hand"
    if not (l_prob >= PROB_MIN and r_prob >= PROB_MIN):
      return 0.0, "line"
    ahead = min(AHEAD_MAX, max(AHEAD_MIN, v * AHEAD_S))
    l0, r0 = float(left_y[0]), float(right_y[0])
    l1, r1 = _interp(ahead, line_x, left_y), _interp(ahead, line_x, right_y)
    w0, w1 = r0 - l0, r1 - l1
    if not (WIDTH_MIN <= w0 <= WIDTH_MAX and WIDTH_MIN <= w1 <= WIDTH_MAX and abs(w1 - w0) <= WIDTH_CHANGE):
      return 0.0, "width"
    off0, c1 = -(l0 + r0) / 2.0, (l1 + r1) / 2.0        # off0: 차가 가운데보다 오른쪽이면 +
    if abs(off0) > OFF_MAX:
      return 0.0, "far"
    need = 2.0 * c1 / ahead ** 2
    if abs(need) > ROAD_K_MAX or abs(model_k) > ROAD_K_MAX:
      return 0.0, "curve"
    d = need - model_k
    if not all(math.isfinite(z) for z in (d, off0, w0, w1)):
      raise ValueError
    if len(path_x) > 1 and path_x[-1] >= 4.0:             # 아주 느려 모델 경로가 짧으면 경로 끝에서 비교
      at = min(ahead, float(path_x[-1]))
      off1 = _interp(at, path_x, path_y) - (_interp(at, line_x, left_y) + _interp(at, line_x, right_y)) / 2.0
      if abs(off1) > abs(off0) + MODEL_AWAY_M:
        return 0.0, "avoid"
    near = SIDE_NEAR_M if w0 >= NARROW_M else SIDE_NEAR_NARROW_M   # 교차검증: 후측방 경고는 시속 20 아래에서 안 켜져 레이더만 믿을 수 있음
    for drel, yabs, right in side:
      if right == (d > 0) and SIDE_D[0] < drel < SIDE_D[1] and yabs < near:
        return 0.0, "side"
    fade = 1.0 if v <= V_FULL else (V_ZERO - v) / (V_ZERO - V_FULL)
    k = max(-K_MAX, min(K_MAX, d)) * fade
    if not math.isfinite(k):
      raise ValueError
    return k, "on"

  def update(self, dt, v, lat_active, busy, hand, l_prob, r_prob, line_x, left_y, right_y, path_x, path_y, model_k, side=()):
    """busy: 차선변경·회전·깜빡이·일부러 치우치는 중. side: (dRel, |yRel|, 오른쪽인가) 옆 차들."""
    self._hand = HAND_HOLD_S if hand else max(0.0, self._hand - dt)
    try:
      self.want, self.why = self._target(v, lat_active, busy, hand, l_prob, r_prob, line_x, left_y, right_y, path_x, path_y, model_k, side)
    except Exception:
      self.want, self.why = 0.0, "err"
    self._ready = self._ready + dt if self.why == "on" else 0.0
    goal = self.want if self._ready >= READY_S else 0.0
    if not lat_active:
      self.k = 0.0
      return 0.0
    step = K_RATE * dt * (2.0 if abs(goal) < abs(self.k) else 1.0)      # 빼는 것은 두 배 빠르게
    self.k += max(-step, min(step, goal - self.k))
    return self.k
