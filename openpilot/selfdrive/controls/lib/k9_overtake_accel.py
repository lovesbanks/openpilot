"""K9(12-25 진욱님 "추월할 때 너무 급격하게 속도가 올라가 동승자가 놀라겠다"): 추월 가속을 천천히 올리고 끝값도 묶는다.

로그 00000207: 가속 한도 1.2였지만 차가 늦게 따라오는 동안 명령이 2.3까지 쌓였고, 차는 0.5초 만에 0.9 → 2.0m/s²로 튀었다.
- 계획(longitudinal_planner): 지금 가속에서 시작해 초당 0.2씩 설정값까지
- 최종 명령(controlsd): 그 값 + 0.2를 넘지 못하게(속도 오차가 쌓여 튀는 것 방지)
추월 표시(modelV2.meta.desireLog의 K9OT)가 없으면 아무것도 바꾸지 않는다. 감속은 건드리지 않는다."""

RAMP = 0.2        # m/s² per s
START_MIN = 0.3   # 시작값. 이보다 낮으면 추월이 너무 굼뜸
OUTPUT_MARGIN = 0.2
RELEASE = 0.5     # 추월 표시가 끝난 뒤 한도를 푸는 속도(m/s² per s). 한꺼번에 풀면 명령이 튐(교차검증 12-25)


def parse(log):
  """K9OT:<제한속도>:<가속x0.01> → (제한속도 km/h, 가속 m/s²). 없거나 이상하면 None."""
  try:
    if " |K9OT:" not in log:
      return None
    lim, acc = log.split(" |K9OT:", 1)[1].split(" |", 1)[0].split(":")[:2]
    lim, acc = int(lim), int(acc) * 0.01
    return (lim, acc) if 0.0 < acc <= 2.0 else None
  except (ValueError, IndexError):
    return None


class OvertakeRamp:
  def __init__(self):
    self.value = None
    self.target = 0.0

  def update(self, dt, log, v_ego, accel_now, normal=None, release=None):
    """추월 중이면 지금 쓸 가속 한도(m/s²), 아니면 None. normal: 평소 가속 한도(모르면 설정값만 씀).
    release: 표시가 끝난 뒤 이 값에 닿을 때까지 한도를 천천히 올려 풂(None이면 바로 풂).
    차로 옮기기가 끝나는 순간 표시가 0.07초쯤 빠지는데(로그 00000207), 그때도 한도가 이어짐."""
    ot = parse(log)
    if ot is None:
      if self.value is None or release is None or self.value >= release:
        self.value = None
        return None
      self.value += RELEASE * dt
      return min(self.value, release)
    lim, acc = ot
    target = acc if normal is None else max(normal, acc) if (lim <= 0 or v_ego * 3.6 < lim - 2) else normal
    if self.value is None:
      self.value = min(target, max(START_MIN, accel_now))
    elif self.value <= target:
      self.value = min(target, self.value + RAMP * dt)
    else:
      self.value = max(target, self.value - RELEASE * dt)   # 풀리던 중 다시 추월 표시: 천천히 되돌림
    return self.value
