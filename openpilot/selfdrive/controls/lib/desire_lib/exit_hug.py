"""K9 분기 앞 차로 안 미리 붙기 (2026-12-18 진욱님 지시).

고속도로 분기 350m~40m 전, 차선변경이 아직 시작되지 않은 동안 내 차로 '안에서' 진출 쪽으로 조금(최대 0.30m) 붙어 달린다.
진출 차로가 짧게 열리는 나들목에서 넘어가는 거리를 줄여 차선변경 시간을 번다. 차선은 넘지 않는다.

안전 조건(하나라도 어긋나면 즉시 0으로):
  - 운전자가 핸들에 힘을 줌, 자동조향 꺼짐, 차선변경 진행 중
  - 그쪽 옆에 차·사각지대 경고
  - 양쪽 차선 확률 0.5 미만, 차로 폭 3.0~4.2m 밖
  - 붙은 뒤에도 그쪽 차선까지 바퀴 여유 0.45m 이상이 남을 만큼만 붙는다(차로가 좁으면 덜 붙거나 안 붙음)
보정으로 생기는 옆 방향 가속은 0.3m/s² 이하, 붙는 속도는 초당 0.25m.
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

  def reset(self):
    self.offset_cmd = self.i_term = self.dk = self.goal = 0.0
    self.t = 0.0
    self.pos0 = None

  def update(self, dt, v_ego, side, dist, allowed, left_line, right_line, probs):
    """side: +1 오른쪽 분기, -1 왼쪽 분기, 0 없음. allowed: 호출하는 쪽이 확인한 안전 조건."""
    if side == 0 or not (40.0 < dist < 350.0):
      self.fault = False                       # 분기 구간을 벗어나면 다음 분기를 위해 풀어 둠
    if self.mode <= 0 or not allowed or self.fault:
      self.reset()
      return 0.0
    y0l, y0r = line_at(left_line, 3.0), line_at(right_line, 3.0)
    goal = 0.0
    if (side != 0 and 40.0 < dist < 350.0 and 50 * KPH <= v_ego <= 120 * KPH and y0l is not None and y0r is not None and
        min(probs) >= 0.5):
      width = y0r - y0l
      if 3.0 <= width <= 4.2:
        room = width / 2 - EGO_HALF - KEEP_MARGIN
        if room >= 0.08:
          goal = side * min(MAX_OFFSET, room)
    self.goal = goal
    step = RATE * dt
    self.offset_cmd += max(-step, min(step, goal - self.offset_cmd))
    self.dk = 0.0
    if abs(self.offset_cmd) <= 0.02 or y0l is None or y0r is None or v_ego <= 1.0:
      self.i_term = 0.0
      return 0.0
    pos = -(y0l + y0r) / 2                     # 차로 중심 기준 내 위치(오른쪽 +)
    sgn = 1.0 if self.offset_cmd > 0 else -1.0
    if self.pos0 is None:
      self.pos0 = pos
    self.t += dt
    if self.t >= WRONG_T and sgn * (pos - self.pos0) < -WRONG_WAY:
      self.fault = True                        # 반대로 움직임: 이번 분기에서는 쓰지 않음
      self.reset()
      return 0.0
    if sgn * pos > abs(self.offset_cmd) + OVERSHOOT:
      self.i_term = 0.0                        # 목표보다 더 붙음: 보정을 거둠
      return 0.0
    err = self.offset_cmd - pos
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
    return f"K9HUG:{'R' if self.offset_cmd > 0 else 'L'}:off{self.offset_cmd:+.2f}:dk{self.dk * 1000:+.2f}"
