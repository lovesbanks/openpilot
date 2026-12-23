"""K9 분기 앞 차로 안 미리 붙기 (2026-12-18 진욱님 지시).

고속도로 분기 350m~40m 전, 차선변경이 아직 시작되지 않은 동안 내 차로 '안에서' 진출 쪽으로 조금(최대 0.30m) 붙어 달린다.
진출 차로가 짧게 열리는 나들목에서 넘어가는 거리를 줄여 차선변경 시간을 번다. 차선은 넘지 않는다.

안전 조건(하나라도 어긋나면 즉시 0으로):
  - 운전자가 핸들에 힘을 줌, 자동조향 꺼짐, 차선변경 진행 중
  - 그쪽 옆에 차·사각지대 경고
  - 양쪽 차선 확률 0.5 미만, 차로 폭 3.0~4.2m 밖
  - 붙은 뒤에도 그쪽 차선까지 바퀴 여유 0.45m 이상이 남을 만큼만 붙는다(차로가 좁으면 덜 붙거나 안 붙음)
보정으로 생기는 옆 방향 가속은 0.3m/s² 이하, 붙는 속도는 초당 0.25m.
왼쪽 분기(12-23 진욱님 "한 3, 400m에서 미리 그쪽으로", "톨게이트에서 바로 들어가는 200~300m 분기도"):
  - 400m 전부터. 안내가 그보다 가까이에서 처음 떠도(톨게이트 직후 등) 뜨는 즉시 시작. 시속 30부터.
  - 차로 하나가 둘로 갈라지며 넓어지면(폭 4.2~7.5m) 가운데가 아니라 왼쪽 차선을 기준으로 삼아 왼쪽 갈래를 따라간다.
    넓어지기 전 1초 이상 정상 폭을 봤고 끊김 없이 서서히 넓어진 경우만(차선이 옆 칸으로 튀면 즉시 0), 5초까지만. 갈라지는 곳이 분기점 바로 앞이므로 이때만 10m 앞까지 이어 간다.
지킴이: 목표보다 12cm 넘게 붙으면 보정 0, 3초 뒤에도 반대쪽으로 15cm 이상 밀려 있으면(차가 반대로 반응) 그 분기에서는 끔.
출력: 곡률 보정값(1/m, 왼쪽 +). 모드 1은 계산·기록만 하고 0을 낸다. 외부 의존성 없음.
"""
from openpilot.selfdrive.controls.lib.desire_lib.edge_avoid import line_at

KPH = 1 / 3.6
EGO_HALF = 0.95
MAX_OFFSET = 0.30
KEEP_MARGIN = 0.45
RATE = 0.25
KP, KI, PREVIEW_T, MAX_LAT = 2.5, 1.2, 2.5, 0.3
OVERSHOOT = 0.12                 # 목표보다 이만큼 더 붙으면 보정을 0으로
FAR, NEAR = 350.0, 40.0            # 붙는 구간(분기까지 m)
FAR_LEFT, NEAR_SPLIT = 400.0, 10.0  # 왼쪽 분기 시작 거리, 갈라지는 차로를 따라갈 때 끝 거리
V_MIN, V_MIN_LEFT = 50 * KPH, 30 * KPH
SPLIT_WIDTH = 7.5                 # 갈라지는 중인 차로로 볼 최대 폭
SPLIT_JUMP = 0.15                 # 한 주기(0.05초)에 왼쪽 차선이나 폭이 이보다 크게 튀면 갈라짐이 아니라 차선을 옆 칸으로 잘못 잡은 것
SPLIT_MAX_T = 5.0                 # 왼쪽 차선만 보고 따라가는 시간 상한(초)
SPLIT_SEEN = 1.0                  # 정상 폭을 이만큼(초) 본 뒤에만
WRONG_WAY_SPLIT = 0.6             # 갈라지는 중에는 모델이 오른쪽으로 조금 흐를 수 있어 넉넉히. 이만큼 밀리면 오른쪽 갈래로 가는 것이라 손을 뗌
ERR_MAX = 0.5                     # 한 번에 고치려는 거리 상한
WRONG_WAY, WRONG_T = 0.15, 3.0    # 3초 뒤에도 반대쪽으로 이만큼 밀려 있으면 이번 분기에서는 끔


class ExitHug:
  def __init__(self):
    self.mode = 1
    self.offset_cmd = 0.0
    self.i_term = 0.0
    self.dk = 0.0
    self.goal = 0.0
    self.t = 0.0
    self.pos0 = None
    self.fault = False
    self.norm_t = 0.0                # 정상 폭을 본 시간
    self.norm_w = 0.0                # 정상 폭(천천히 따라감)
    self.split = False
    self.split_t = 0.0
    self.last = None                 # 직전 (왼쪽 차선, 폭)
    self.key = (0, 0.0)              # 직전 (쪽, 거리)

  def reset(self):
    self.offset_cmd = self.i_term = self.dk = self.goal = 0.0
    self.t = 0.0
    self.pos0 = None
    self.norm_t = self.norm_w = self.split_t = 0.0
    self.split = False
    self.last = None

  def update(self, dt, v_ego, side, dist, allowed, left_line, right_line, probs, max_offset=MAX_OFFSET, plain=False):
    """side: +1 오른쪽 분기, -1 왼쪽 분기, 0 없음. allowed: 호출하는 쪽이 확인한 안전 조건.
    max_offset: 붙는 양 상한(0이면 천천히 가운데로), plain: 갈라지는 차로 따라가기를 쓰지 않음(화물차 비켜가기용)."""
    far = FAR_LEFT if side < 0 else FAR
    new_fork = side != self.key[0] or dist > self.key[1] + 100.0     # 쪽이 바뀌거나 다음 분기로 넘어감
    self.key = (side, dist)
    if new_fork:
      self.reset()
    if side == 0 or not ((NEAR_SPLIT if side < 0 else NEAR) < dist < far) or new_fork:
      self.fault = False                       # 분기 구간을 벗어나면 다음 분기를 위해 풀어 둠
    if self.mode <= 0 or not allowed or self.fault:
      self.reset()
      return 0.0
    y0l, y0r = line_at(left_line, 3.0), line_at(right_line, 3.0)
    if side < 0 and y0l is not None and y0r is not None:
      last, self.last = self.last, (y0l, y0r - y0l)
      if last is not None and max(abs(y0l - last[0]), abs(y0r - y0l - last[1])) > SPLIT_JUMP:
        self.reset()                           # 차선이 튐: 보정을 바로 거두고 정상 폭부터 다시 봄
        return 0.0
    goal = 0.0
    was_split, self.split = self.split, False
    center = None if y0l is None or y0r is None else (y0l + y0r) / 2
    v_min = V_MIN_LEFT if side < 0 else V_MIN
    if (side != 0 and NEAR_SPLIT < dist < far and v_min <= v_ego <= 120 * KPH and center is not None and min(probs) >= 0.5):
      width = y0r - y0l
      if 3.0 <= width <= 4.2 and dist > NEAR:
        self.norm_t += dt
        self.split_t = 0.0
        self.norm_w = width if self.norm_w <= 0.0 else self.norm_w + (width - self.norm_w) * min(1.0, dt / 1.0)
      elif not plain and side < 0 and 4.2 < width <= SPLIT_WIDTH and self.norm_t >= SPLIT_SEEN and self.split_t < SPLIT_MAX_T:
        self.split_t += dt
        self.split = True                      # 차로 하나가 둘로 갈라지는 중: 왼쪽 차선에서 정상 폭만큼을 내 차로로 봄
        width = min(self.norm_w, 4.2)
        center = y0l + width / 2
      else:
        width = 0.0
      if width > 0.0:
        room = width / 2 - EGO_HALF - KEEP_MARGIN
        if room >= 0.08:
          goal = side * min(max_offset, room)
    self.goal = goal
    step = RATE * dt
    self.offset_cmd += max(-step, min(step, goal - self.offset_cmd))
    self.dk = 0.0
    if abs(self.offset_cmd) <= 0.02 or y0l is None or y0r is None or v_ego <= 1.0:
      self.i_term = 0.0
      return 0.0
    pos = -center                              # 차로 중심 기준 내 위치(오른쪽 +)
    sgn = 1.0 if self.offset_cmd > 0 else -1.0
    if self.pos0 is None or self.split != was_split:
      self.pos0, self.t = pos, 0.0             # 기준(차로 가운데 ↔ 왼쪽 차선)이 바뀌면 지킴이도 처음부터
    self.t += dt
    if self.t >= WRONG_T and sgn * (pos - self.pos0) < -(WRONG_WAY_SPLIT if self.split else WRONG_WAY):
      self.fault = True                        # 반대로 움직임: 이번 분기에서는 쓰지 않음
      self.reset()
      return 0.0
    if sgn * pos > abs(self.offset_cmd) + OVERSHOOT:
      self.i_term = 0.0                        # 목표보다 더 붙음: 보정을 거둠
      return 0.0
    err = max(-ERR_MAX, min(ERR_MAX, self.offset_cmd - pos))
    L = max(10.0, v_ego * PREVIEW_T)
    if goal != 0.0 and abs(err) < 0.25:
      self.i_term = max(-0.4, min(0.4, self.i_term + KI * err * dt))
    elif goal == 0.0:
      self.i_term *= max(0.0, 1.0 - dt / 0.7)
    dk = -(KP * err + self.i_term) * 2.0 / (L * L)
    lim = MAX_LAT / max(v_ego * v_ego, 1.0)
    self.dk = max(-lim, min(lim, dk))
    return self.dk if self.mode >= 2 else 0.0

  def log(self):
    if abs(self.offset_cmd) < 0.02:
      return ""
    return f"K9HUG:{'R' if self.offset_cmd > 0 else 'L'}:off{self.offset_cmd:+.2f}:dk{self.dk * 1000:+.2f}" + (":Y" if self.split else "")
