"""K9 방금 앞지른 옆 차 기억(12-25 진욱님 "2차로 복귀했는데 옆에 차 지나가는데 부딪칠 뻔했어", 외부 의존성 없음).

로그 00000204 1110.7초: 오른쪽 차로 차를 시속 15 차이로 앞지르던 중 그 차가 앞 레이더 시야(차 앞 1.6m)에서 사라짐.
차의 사각지대 신호는 켜지지 않았고, 2.1초 뒤(그 차가 아직 내 차 옆·뒤 7m쯤) 자동 복귀가 오른쪽으로 옮기기 시작해 진욱님이 핸들을 잡음.
원인: 옆 차로 확인이 '지금 레이더에 보이는 차'와 '사각지대 신호'뿐이라, 막 시야에서 빠진 차는 없는 차가 됨.

고침: 옆 차로에서 가까이(25m 안) 보이다가 사라진 '달리는 차'는 마지막 위치·속도 차이로 어디쯤 있는지 계속 셈하고,
내 차 뒤로 충분히(내 차 5m + 상대 12m + 1초 거리) 멀어졌다고 셈될 때까지(또는 25초) 그쪽 사각지대에 차가 있는 것으로 넘겨 준다(모든 차로 변경 경로가 그대로 막힘).
"""

NEAR_M = 25.0          # 이 거리 안에서 사라진 차만 기억
TRACK_M = 80.0         # 이 거리 안의 차를 따라가며 봄(멀어져 가는 것과 사라진 것을 구분)
MATCH_M = 8.0          # 셈한 자리에서 이 안에 보이면 같은 차
MISS_S = 0.3           # 이만큼 안 보여야 '사라짐'(레이더가 한두 번 놓친 것은 이어서 봄)
MOVING_MPS = 6.0       # 이보다 느린 것(가드레일·표지판·선 차)은 기억하지 않음
SEEN_S = 0.5           # 이만큼은 보인 차만
EGO_LEN_M, CAR_LEN_M = 5.0, 12.0   # 내 차 길이, 상대 차 길이(화물차일 수 있어 넉넉히)
GAP_MIN_M, GAP_S = 15.0, 1.0       # 내 차 뒤로 남길 간격: 둘 중 큰 값(12-25 진욱님 "충분히 벌리고 들어가")
HOLD_MAX_S = 25.0      # 속도 차이가 거의 없어 셈이 안 끝나면 여기까지만(그 뒤는 사각지대 신호에 맡김)
V_MIN_SEP = -0.5       # 멀어지는 속도를 이보다 느리게 셈하지 않음(m/s, 음수 = 뒤로 감). 내가 느려지면 그대로 앞으로 옴
MAX_N = 8
# 12-25 진욱님 복귀 규칙(차가 스스로 2차로로 돌아갈 때만): 사라진 차의 위치는 셈이라 시간이 갈수록 틀림.
# 기록에서 잰 오차(99%)가 5초 5.6m, 10초 14m, 15초 22.6m → 1초마다 1.5m 더 띄움. 다가오는 중이면 5초치 더.
# 이 거리를 넘기 전에는 시간이 지났다고 잊지 않음(전에는 25초 뒤 잊어 로그 00000206 1388초에 다가오는 차 앞으로 복귀)
RET_ERR_MPS, RET_CLOSING_S = 1.5, 5.0
CROSS_S = 3.0          # 손으로 차로를 넘은 뒤 자리 잡을 때까지
PAST_MAX, PAST_FAR_M, PAST_MAX_S = 30, 300.0, 240.0


class HandCross:
  """차선을 넘었나(왼쪽 -1, 오른쪽 1, 아니면 0). 손으로 옮긴 것은 차선변경 상태에 안 나오므로 내 차로 양쪽 선으로 봄(선은 오른쪽 +).
  왼쪽으로 넘으면 발밑(0.7m 안)까지 온 왼쪽 선이 다음 선(2.1m 밖)으로 바뀌고, 동시에 오른쪽 선이 발밑이 됨. 양쪽이 함께 바뀔 때만 인정.
  넘는 동안은 줄 믿음이 0.1 아래로 떨어지고(로그 78번 모두) 넘은 뒤 되살아나므로, 믿음은 넘은 뒤 것만 봄."""
  NEAR, FAR, BACK_S, PROB = 0.8, 1.9, 1.5, 0.4

  def __init__(self):
    self.t = {-1: 99.0, 1: 99.0}      # 그쪽 선이 발밑, 반대쪽 선은 멀리 있던 뒤 지난 시간

  def update(self, dt, left_y, right_y, left_p, right_p):
    self.t = {k: v + dt for k, v in self.t.items()}
    sure = min(left_p, right_p) >= self.PROB
    at_left, at_right = left_y > -self.NEAR and right_y > self.FAR, right_y < self.NEAR and left_y < -self.FAR
    out = 0
    if at_right:                      # 지금 오른쪽 선이 발밑: 방금까지 왼쪽 선이 발밑이었으면 왼쪽으로 넘은 것
      out = -1 if sure and self.t[-1] < self.BACK_S else 0
      self.t[1] = 0.0
    elif at_left:
      out = 1 if sure and self.t[1] < self.BACK_S else 0
      self.t[-1] = 0.0
    if out:
      self.t[out] = 99.0
    return out


class PassedCar:
  def __init__(self):
    self.tracks = []       # 보이는 차: {d, va(절대 속도), seen, miss}
    self.ghosts = []       # 사라진 차: {d, va, age}
    self.away_t = 0.0      # 이쪽에서 멀어진 뒤 지우기를 막는 남은 시간
    self.cross_t = 0.0     # 이쪽 차로로 넘어온 뒤 기억을 지우기까지 남은 시간
    self.lost = False      # 막 안 보이기 시작한 차가 있음
    self.past = []         # 복귀 판단용: 사라진 차 전부 {d, va, age, ok(충분히 벌어진 적 있음)}

  def forget_past(self):
    """차로가 바뀌어 '오른쪽 차로'가 달라졌을 때 복귀 판단용 기억만 비움."""
    self.past = []

  def crossed_into(self):
    """이쪽 차로로 내가 들어옴(12-25, 로그 0000020a 2942초): 셈으로만 기억하던 이쪽 차는 이제 내 차로 뒤차이므로 잊음.
    전에는 그 기억이 18초 이어져 다음 왼쪽 이동까지 막음. 지금 보이는 차·사각지대 신호·복귀용 기억은 그대로.
    재생 확인: 넘자마자 지우면 켜진 깜빡이로 곧바로 한 차로를 더 옮기려 함 → CROSS_S 동안 그대로 막고, 그 뒤 '넘기 전에 사라진 차'만 지움."""
    if self.away_t <= 0.0:
      self.cross_t = CROSS_S

  def crossed_away(self):
    """이쪽 차로에서 멀어짐. 교차검증(12-25): 넘어갔다 곧 돌아오면 기억하던 차가 다시 바로 옆 차로이므로 HOLD_MAX_S 동안은 돌아와도 지우지 않음."""
    self.cross_t, self.away_t = 0.0, HOLD_MAX_S

  def return_block(self, v_ego):
    """차가 스스로 이쪽으로 돌아가면 안 되는가(위 RET_ 기준)."""
    if not (v_ego == v_ego and abs(v_ego) < 100.0):
      return True
    base = self.need_m(v_ego)
    return self.lost or any(p["d"] > -(base + RET_ERR_MPS * p["age"] + RET_CLOSING_S * max(0.0, p["va"] - v_ego))
                            for p in self.past)

  @property
  def d(self):
    """기억 중인 차 가운데 가장 앞에 있는 것의 거리(없으면 None). 기록·시험용."""
    return max((g["d"] for g in self.ghosts), default=None)

  def near(self, v_ego):
    """아직 내 차 바로 옆·뒤에 있는가(내 차 5m + 상대 12m + 0.3초 거리, 최소 5m).
    K9(12-25 로그 00000206 542초): 1분 넘게 1차로로 달린 뒤 진욱님이 직접 오른쪽 깜빡이를 켜고 밀었는데 1초 거리를 기다리느라 5초 내내 막힘.
    직접 보고 켠 깜빡이에는 이 짧은 거리만 씀(차가 스스로 옮길 때는 그대로 1초 거리)."""
    need = EGO_LEN_M + CAR_LEN_M + max(5.0, 0.3 * max(0.0, v_ego))
    return any(g["d"] >= -need for g in self.ghosts) or self.lost

  def need_m(self, v_ego):
    return EGO_LEN_M + CAR_LEN_M + max(GAP_MIN_M, GAP_S * max(0.0, v_ego))

  def update(self, dt, v_ego, objs):
    """objs: (dRel, yRel, vRel) 옆 차로 레이더 물체들. 그쪽으로 옮기면 안 되면 True."""
    if not (v_ego == v_ego and abs(v_ego) < 100.0):
      return True                                  # 속도 값이 이상하면 '차 있음'(안전한 쪽)
    seen = []
    for o in objs:
      try:
        d, va = float(o[0]), v_ego + float(o[2])
      except Exception:
        continue
      if -2.0 < d < TRACK_M and va > MOVING_MPS:
        seen.append((d, va))
    for t in self.tracks:                          # 셈한 자리로 옮겨 놓고 짝을 찾음
      t["d"] += (t["va"] - v_ego) * dt
      t["hit"] = False
    for d, va in sorted(seen):
      cand = [t for t in self.tracks if not t["hit"] and abs(t["d"] - d) < MATCH_M]
      if cand:
        t = min(cand, key=lambda z: abs(z["d"] - d))
        if abs(va - t["va"]) < 5.0:                # 튀는 속도 값은 버림
          t["va"] += 0.2 * (va - t["va"])
        t.update(d=d, hit=True, miss=0.0, seen=t["seen"] + dt)
      else:
        # 교차검증(12-25): 기억하던 차가 다시 보이면 '본 적 있는 차'로 되살림(잠깐 다시 보였다 사라져도 계속 기억)
        back = [g for g in self.ghosts if abs(g["d"] - d) < MATCH_M]
        again = any(abs(p["d"] - d) < MATCH_M for p in self.past)   # 교차검증(12-25): 복귀용으로만 기억하던 차도 '본 적 있는 차'로 되살림
        self.past = [p for p in self.past if abs(p["d"] - d) >= MATCH_M]
        if back:
          self.ghosts = [g for g in self.ghosts if g not in back]
          self.tracks.append({"d": d, "va": min(va, max(g["va"] for g in back)), "seen": SEEN_S, "miss": 0.0, "hit": True})
        elif len(self.tracks) < MAX_N:
          self.tracks.append({"d": d, "va": va, "seen": SEEN_S if again else 0.0, "miss": 0.0, "hit": True})
    keep = []
    for t in self.tracks:
      if t["hit"]:
        keep.append(t)
        continue
      t["miss"] += dt
      if t["miss"] <= MISS_S:
        keep.append(t)
      elif t["d"] < NEAR_M and t["seen"] >= SEEN_S and t["va"] - v_ego <= 1.0 and len(self.ghosts) < MAX_N:
        # 가까이에서 사라졌고 나보다 빠르지 않은 차: 옆이나 뒤에 있음
        self.ghosts.append({"d": t["d"], "va": t["va"], "age": t["miss"]})
        self.past.append({"d": t["d"], "va": t["va"], "age": 0.0})
    self.tracks = keep
    for p in self.past:
      p["age"] += dt
      p["d"] += (p["va"] - v_ego) * dt
    self.past = sorted((p for p in self.past if -PAST_FAR_M < p["d"] < TRACK_M and p["age"] < PAST_MAX_S),
                       key=lambda p: -p["d"])[:PAST_MAX]
    self.away_t = max(0.0, self.away_t - dt)
    if self.cross_t > 0.0:
      self.cross_t -= dt
      if self.cross_t <= 0.0:
        self.ghosts = [g for g in self.ghosts if g["age"] < CROSS_S + 1.5]     # 넘는 도중에 사라진 차도 남김
    need, out = self.need_m(v_ego), []
    for g in self.ghosts:
      g["age"] += dt
      rel = g["va"] - v_ego
      g["d"] += (rel if rel > 0 else min(rel, V_MIN_SEP)) * dt
      if g["d"] >= -need and g["age"] <= HOLD_MAX_S:
        out.append(g)
    self.ghosts = out
    # 막 안 보이기 시작한 차(사라졌는지 아직 모름)도 그동안은 막음
    lost = any(not t["hit"] and t["d"] < NEAR_M and t["seen"] >= SEEN_S and t["va"] - v_ego <= 1.0 for t in self.tracks)
    self.lost = lost
    return bool(out) or lost
