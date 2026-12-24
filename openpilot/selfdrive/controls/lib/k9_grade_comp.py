"""K9 오르막·내리막 가감속 자동 보정(12-24 진욱님 "자동으로 조정할 수 있는 항목 찾아서 자동으로").

이 차는 길 기울기 힘(g·sin)을 스스로 거의 메우지 않고, 원래 있는 속도 오차 보정(LongControl P)이 속도가 틀어진 뒤에야 메움.
로그 403구간: 그러고도 계획한 가속도와 g·sin의 0.33배만큼 어긋남(주행 12번 모두 같은 방향). 내리막 2도에서 -0.26으로 줄이려 해도 실제 -0.05.
그래서 기울기의 0.5배를 미리 더해 줌. P까지 넣은 시뮬레이션(실차 아님, 남는 어긋남 0.31~0.39로 로그와 비슷): 3도 내리막 속도 폭 6.3 → 3.3km/h, 남는 어긋남 0.39 → 0.22.
더 줄이는 쪽 -0.40, 더 가속하는 쪽 +0.25까지.
감속 중이거나 앞차가 가까우면 가속 쪽으로는 더하지 않음 → 브레이크가 약해지는 일은 없음."""
import math

G = 9.81
GAIN, FLAT_DEG, TAU_S = 0.5, 0.5, 0.5      # 로그: 장치 기준 0.5도가 평지
DOWN_MAX, UP_MAX = 0.40, 0.25
V_OFF, V_FULL = 15 / 3.6, 25 / 3.6          # 저속(정지·출발)에서는 끔
LEAD_S = 5.0                                # 앞차가 이 시간 안에 있으면 오르막 가속 보탬 안 함
PITCH_MAX = 10.0


class GradeComp:
  def __init__(self):
    self.pitch = None
    self.out = 0.0

  def reset(self):
    self.out = 0.0

  def _release(self, dt, cruising):
    self.out = min(0.0, self.out + 0.5 * dt) if cruising else 0.0
    return self.out

  def update(self, dt, enabled, accel, v_ego, ned, lead, cruising=False):
    """더할 가속도(m/s²). ned: 차 자세(라디안) 목록, lead: 앞차 거리(m) 또는 None. 꺼져 있어도 기울기는 계속 따라감.
    cruising: 보정은 쉬지만 크루즈는 켜져 있음 → 더 줄이던 것을 한 번에 빼지 않고 천천히 풂."""
    p = math.degrees(float(ned[1])) - FLAT_DEG if len(ned) == 3 else float("nan")
    if not math.isfinite(p) or abs(p) > PITCH_MAX:
      self.pitch = None
      return self._release(dt, enabled or cruising)
    self.pitch = p if self.pitch is None else self.pitch + (p - self.pitch) * min(1.0, dt / TAU_S)
    if not enabled or not math.isfinite(v_ego) or not math.isfinite(accel):
      return self._release(dt, cruising)
    c = GAIN * G * math.sin(math.radians(self.pitch)) * min(1.0, max(0.0, (v_ego - V_OFF) / (V_FULL - V_OFF)))
    if c > 0.0:
      near = lead is not None and lead < LEAD_S * v_ego
      c = 0.0 if near else min(UP_MAX, c) * min(1.0, max(0.0, accel / 0.1))
    else:
      c = max(-DOWN_MAX, c)
    step = 0.5 * dt                         # 켜지고 꺼질 때 0.5m/s³
    if accel < 0.0 and self.out > 0.0:
      self.out = 0.0                        # 감속 명령이 나오면 가속 보탬은 바로 뺌
    self.out += max(-step, min(step, c - self.out))
    return self.out
