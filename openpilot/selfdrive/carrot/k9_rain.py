"""K9(12-21) 비 오는 날 모드: 와이퍼 스위치(carState.k9Wiper)로 비를 판단.

- 와이퍼가 3초 넘게 켜져 있으면 비로 봄, 끈 뒤 60초까지 유지(간헐 와이퍼·잠깐 끄기).
- 맑은 날 로그(51구간)에서는 와이퍼 신호가 한 번도 켜지지 않음. 비 오는 날 실제 값은 아직 확인 못 함.
- 효과(호출한 쪽이 씀): 앞차 간격 시간 x1.2, 커브 옆 방향 가속 한도 /1.15(커브 속도 약 7% 낮춤)."""

ON_S = 3.0
HOLD_S = 60.0
T_FOLLOW_FACTOR = 1.2
CURVE_FACTOR = 1.15


class RainState:
  def __init__(self):
    self.on_t = 0.0
    self.off_t = HOLD_S
    self.rain = False

  def update(self, dt, wiper):
    if int(wiper or 0) > 0:
      self.on_t += dt
      self.off_t = 0.0
    else:
      self.on_t = 0.0
      self.off_t += dt
    if self.on_t >= ON_S:
      self.rain = True
    elif self.off_t >= HOLD_S:
      self.rain = False
    return self.rain
