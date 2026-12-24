import math


DEFAULT_STEER_RATIO_RATE = 100.0
MIN_STEER_RATIO_RATE = 30.0
MAX_STEER_RATIO_RATE = 200.0
MIN_STEER_RATIO = 0.1
# K9(12-22, ssikssik/openpilot carrot-ssikssik에서 가져옴): 속도별 조향비. 100이면 변화 없음
MIN_HIGH_SPEED_STEER_RATIO_RATE = 50.0
MAX_HIGH_SPEED_STEER_RATIO_RATE = 150.0
HIGH_SPEED_SR_START_KPH = 40.0
HIGH_SPEED_SR_END_KPH = 150.0


def resolve_vehicle_model_steer_ratio(live_steer_ratio: float, steer_ratio_rate: float,
                                      custom_steer_ratio: float,
                                      high_speed_rate: float = DEFAULT_STEER_RATIO_RATE,
                                      v_ego: float = 0.0) -> float:
  base = _base_steer_ratio(live_steer_ratio, steer_ratio_rate, custom_steer_ratio)
  if not math.isfinite(high_speed_rate) or not MIN_HIGH_SPEED_STEER_RATIO_RATE <= high_speed_rate <= MAX_HIGH_SPEED_STEER_RATIO_RATE:
    return base
  if high_speed_rate == DEFAULT_STEER_RATIO_RATE or not math.isfinite(v_ego):
    return base
  # 시속 40부터 150까지 고르게 늘어남(예: 120이면 시속 95에서 1.1배, 150에서 1.2배). 시속 40 이하(교차로 회전)는 그대로
  v_kph = abs(v_ego) * 3.6
  if v_kph <= HIGH_SPEED_SR_START_KPH:
    return base
  alpha = min((v_kph - HIGH_SPEED_SR_START_KPH) / (HIGH_SPEED_SR_END_KPH - HIGH_SPEED_SR_START_KPH), 1.0)
  return max(base * (1.0 + alpha * (high_speed_rate * 0.01 - 1.0)), MIN_STEER_RATIO)


def _base_steer_ratio(live_steer_ratio: float, steer_ratio_rate: float, custom_steer_ratio: float) -> float:
  live_steer_ratio = max(live_steer_ratio, MIN_STEER_RATIO)
  custom_steer_ratio *= 0.1
  if math.isfinite(custom_steer_ratio) and custom_steer_ratio > 1.0:
    return custom_steer_ratio

  if not math.isfinite(steer_ratio_rate) or not MIN_STEER_RATIO_RATE <= steer_ratio_rate <= MAX_STEER_RATIO_RATE:
    steer_ratio_rate = DEFAULT_STEER_RATIO_RATE

  return max(live_steer_ratio * steer_ratio_rate * 0.01, MIN_STEER_RATIO)


# K9(12-24): 조향비 자동 맞춤. 주행마다 차가 학습한 조향비가 13.55~14.14로 다르고, 직접 잰 값도 같은 쪽으로 움직임(주행 11번, 상관 0.65. 표본 적음)
K9_SR_REF = 13.95                      # 로그 전체 학습값의 평균. 평균에서는 CustomSR 그대로
K9_SR_RANGE = (0.97, 1.02)             # CustomSR의 -3% ~ +2%까지만(137이면 133~140)
K9_SR_LOW_KPH = (30.0, 45.0)           # 이보다 느리면 CustomSR 아래로 안 내림(교차로에서 핸들이 덜 돌지 않게)
K9_SR_SLEW = 0.0005                    # 1초에 0.05%씩. 핸들에서 느껴지지 않게


class K9AutoSteerRatio:
  """CustomSR에 곱하는 배율. 학습이 안 됐거나 이상하면 1.0(CustomSR 그대로)으로 천천히 돌아간다."""
  def __init__(self, initial_ratio: float = 0.0):
    self.initial = float(initial_ratio)
    self.factor = 1.0

  def update(self, dt: float, enabled: bool, live: float, valid: bool, v_ego: float = 30.0) -> float:
    target = 1.0
    if enabled and valid and math.isfinite(live) and 11.0 < live < 18.0 and abs(live - self.initial) > 0.15:   # 처음 값 그대로면 아직 학습 전
      target = min(K9_SR_RANGE[1], max(K9_SR_RANGE[0], live / K9_SR_REF))
    step = K9_SR_SLEW * max(0.0, min(dt, 0.1))
    self.factor += max(-step, min(step, target - self.factor))
    if self.factor < 1.0:
      lo, hi = K9_SR_LOW_KPH
      return 1.0 + (self.factor - 1.0) * min(1.0, max(0.0, (abs(v_ego) * 3.6 - lo) / (hi - lo)))
    return self.factor
