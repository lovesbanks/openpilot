"""K9(12-27 진욱님 "고속도로나 80 이상 도로 실선이어도 추월해"): 왼쪽 선 색을 이어서 봄. 외부 의존성 없음.

K9 순정 카메라는 점선(0)·실선(1)만 알려 주고 색은 모른다. 콤마의 차선 색 인식(초당 5번)이 흰색이라 하면 같은 방향 차로의 선,
노란색이면 중앙선이다. 노랑이 보인 뒤 YELLOW_S 동안은 흰색이라 해도 믿지 않는다(중앙선 넘기 방지)."""
WHITE_MIN_S = 1.0      # 흰색이 이만큼 모여야 인정
WHITE_HOLD_S = 3.0     # 색을 잠깐 못 읽어도 이만큼은 이어 감
YELLOW_S = 10.0
YELLOW_MIN_S = 0.4     # 노랑 두 번(초당 5번) 이상이어야 '중앙선'


class LeftMark:
  def __init__(self):
    self.reset()

  def reset(self):
    self.white_t, self.white_age, self.yellow_t, self.yellow_age = 0.0, 99.0, 0.0, 99.0

  def update(self, dt, color):
    if color == 'yellow':
      self.yellow_t = min(2.0, self.yellow_t + dt)
      self.yellow_age, self.white_t = 0.0, 0.0
    else:
      self.yellow_age += dt
      if color == 'white':
        self.white_t, self.white_age = min(5.0, self.white_t + dt), 0.0
        self.yellow_t = max(0.0, self.yellow_t - dt)
        return
    self.white_age += dt
    if self.white_age > WHITE_HOLD_S:
      self.white_t = 0.0

  @property
  def white(self):
    """왼쪽 선이 흰색(같은 방향 차로)이라고 볼 수 있는지."""
    return self.white_t >= WHITE_MIN_S and self.white_age <= WHITE_HOLD_S and self.yellow_age > YELLOW_S

  @property
  def yellow(self):
    """지금 왼쪽 선이 노란 중앙선인지."""
    return self.yellow_t >= YELLOW_MIN_S and self.yellow_age <= 1.0
