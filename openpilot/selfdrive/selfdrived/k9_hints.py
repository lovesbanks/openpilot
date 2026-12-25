"""K9 화면 안내(12-25 진욱님, 외부 의존성 없음). 글과 소리만 내고 핸들·속도에는 손대지 않음.

- 차선 없음(LaneGone): 시속 60 아래에서 내 차로 양쪽 선이 모두 안 보이는 길(골목, 칠 안 된 공사 도로)이 이어지면 "차선 없음 · 핸들 잡으세요".
  교차로를 지날 때마다 뜨지 않게 3초이면서 45m 넘게, 또는 8초 넘게 이어질 때만. 시속 60 위는 예전 알림(K9CAMP)이 맡음.
- 회전 모자람(TurnShort): 교차로에서 핸들 힘을 끝까지 쓰는데도 목표보다 덜 꺾일 때 도는 쪽으로 같이 돌려 달라고 알려 줌(손으로 도우면 모터 힘도 끝까지 나감).
  로그(12-25, 회전 8번): 회전 반대쪽으로 손 힘 100~150이면 실제로 나가는 힘이 409 → 253, 150이 넘으면 159로 줄어듦(안전 규칙이라 바꾸지 않음).
  손 힘이 없을 때는 409가 다 나감. 모자랐던 회전은 거의 다 자동 속도가 꺼진 채 가속페달을 밟고 돈 회전."""
import math

KPH = 1 / 3.6


class LaneGone:
  LOST, BACK = 0.35, 0.5            # 양쪽 선 가운데 더 잘 보이는 쪽의 믿음
  V_MIN, V_MAX = 3 * KPH, 60 * KPH
  T_S, DIST_M, LONG_S = 3.0, 45.0, 8.0
  BACK_S, SHOW_S, AGAIN_S = 2.0, 3.0, 60.0

  def __init__(self):
    self.t = self.m = self.back = self.show = 0.0
    self.again = 0.0
    self.told = False

  def update(self, dt, use, v, best_p, held=False):
    """use: 핸들 보조가 켜져 있고 회전·차로 변경이 아님, held: 진욱님이 이미 핸들을 쥐고 힘을 줌(그동안은 알리지 않음)."""
    self.show, self.again = max(0.0, self.show - dt), max(0.0, self.again - dt)
    if not (math.isfinite(v) and math.isfinite(best_p)) or not use or v > self.V_MAX:
      self.t = self.m = self.back = self.show = 0.0
      self.told = False
      return False
    if v < self.V_MIN:              # 서 있는 동안은 세지 않음(신호 대기 등)
      return self.show > 0.0
    if best_p < self.LOST:
      self.t, self.m, self.back = self.t + dt, self.m + v * dt, 0.0
    else:
      self.back = self.back + dt if best_p >= self.BACK else self.back
      if self.back >= self.BACK_S:
        self.t = self.m = self.show = 0.0
        self.told = False
    if best_p < self.LOST and not held and not self.told and self.again <= 0.0 and self.t >= self.T_S and (self.m >= self.DIST_M or self.t >= self.LONG_S):
      self.told, self.show, self.again = True, self.SHOW_S, self.AGAIN_S
    return self.show > 0.0


class TurnShort:
  V = (5 * KPH, 35 * KPH)
  CURV, SHORT, SHORT_MIN = 0.025, 0.12, 0.004    # 목표가 이만큼(반경 40m 안쪽) 꺾일 때, 목표의 12% 넘게 모자람
  T_S, SHOW_S, AGAIN_S = 0.4, 2.0, 8.0
  HAND = (-50.0, 150.0)     # 이미 도는 쪽으로 거들고 있거나, 일부러 세게 버티는 중(150 넘게)이면 알리지 않음

  def __init__(self):
    self.t = self.show = self.again = 0.0
    self.last = None

  def update(self, dt, use, v, want, now, force, hand):
    """want·now: 목표·실제 곡률(오른쪽 +), force: 바라는 핸들 힘(-1~1), hand: 손 힘(왼쪽 +). 지금 알림을 보일지 돌려줌."""
    self.show, self.again = max(0.0, self.show - dt), max(0.0, self.again - dt)
    if not all(math.isfinite(x) for x in (v, want, now, force, hand)) or not use:
      self.t = self.show = 0.0
      self.last = None
      return False
    sg = 1.0 if want > 0 else -1.0
    if self.last is None:
      self.last = abs(want)
    winding = abs(want) > self.last - 0.002       # 푸는 중(목표가 줄어드는 중)에는 알리지 않음
    self.last += (abs(want) - self.last) * min(1.0, dt / 0.3)
    bad = self.V[0] < v < self.V[1] and abs(want) > self.CURV and abs(want) - now * sg > max(self.SHORT_MIN, self.SHORT * abs(want)) and \
        abs(force) > 0.97 and winding and self.HAND[0] < hand * sg < self.HAND[1]
    self.t = self.t + dt if bad else 0.0
    if self.t >= self.T_S and self.again <= 0.0:
      self.show, self.again = self.SHOW_S, self.AGAIN_S
    return self.show > 0.0


class Hints:
  """selfdrived에서 매 주기 부름. text: 지금 보일 (제목, 설명, 소리 낼지) 또는 None."""
  TEXT = {"LANE": ("차선 없음", "핸들 잡으세요", True),
          "TURN": ("핸들이 덜 꺾였습니다", "도는 쪽으로 같이 돌려 주세요", False)}

  def __init__(self):
    self.lane, self.turn = LaneGone(), TurnShort()
    self.key = ""

  def update(self, dt, cs, lat, probs, lane_change, near_turn, want, now, force):
    turning = abs(cs.steeringAngleDeg) > 45.0
    a = self.lane.update(dt, lat and not (lane_change or near_turn or turning), cs.vEgo, max(probs) if len(probs) else 1.0, cs.steeringPressed)
    b = self.turn.update(dt, lat and not lane_change, cs.vEgo, want, now, force, cs.steeringTorque)
    self.key = "TURN" if b else "LANE" if a else ""
    return self.key
