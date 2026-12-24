"""K9 가감속 보조(12-23 진욱님, 외부 의존성 없음). 가속 상한을 낮추거나(끼어들기·정체 꼬리·내리막), 앞차 출발 때 가속 하한을 올린다.
감속은 최대 -0.6m/s²까지만. 더 세게 서는 것은 원래 기능(앞차 추종)이 그대로 한다.

- 끼어들기: 옆 차로 앞쪽 차가 우리 차선 쪽으로 0.5초 넘게 다가와 차선에 거의 닿거나, 이미 차선 위에 걸쳐 있으면 가속을 멈추고 간격이 좁으면 살짝 줄임.
- 정체 꼬리: 앞차보다 더 앞의 차(레이더로 0.5초 이상 이어서 봄)가 우리보다 시속 25 넘게 느리면 앞차가 줄이기 전에 가속을 멈추고 살짝 줄임.
  멈춰 있는 물체는 표지판·고가와 구별할 수 없어 '움직이던 것'만 봄.
- 앞차 출발: 멈춰 있다가 앞차가 1m 넘게 움직이면 앞차 속도에 맞춰 조금 더 힘 있게 출발(1.8초까지).
- 내리막: 내리막 기울기만큼 가속 상한을 낮춤.
- 멀리 있는 느린 앞차(12-24): 앞차로 인정되기 전(보통 105m쯤)이라도 레이더에 우리 길 위의 느린 차가 0.8초 넘게 보이면 가속을 멈추고 미리 살살 줄임(-0.5까지)."""
import math

G = 9.81
CUT_D = (7.0, 45.0)                                      # 이보다 가까우면 레이더 옆 거리가 흔들리고, 줄여도 늦음
CUT_CLOSE_RATE, CUT_CLOSE_S, CUT_MOVED = 0.30, 0.5, 0.5
CUT_NEAR_LINE, CUT_ON_LINE, CUT_ON_S = 1.05, 0.6, 0.3   # 차 가운데에서 우리 차선까지(m). 0.9쯤이면 바퀴가 차선에 닿음
JAM_SLOWER, JAM_NEED, JAM_S = 25 / 3.6, 0.6, 0.5
# 로그(12-24): 화물차는 레이더에 150m부터 보이는데 105m쯤에서야 앞차로 인정돼 -1.2까지 밟음. 0.5면 -0.8로 줄고 더 세게 해도 같음(시뮬레이션)
FAR_V, FAR_VMIN, FAR_CLOSE = 70 / 3.6, 30 / 3.6, 12 / 3.6   # 우리 속도, 앞차 최소 속도(멈춘 물체는 표지판일 수 있어 제외), 다가가는 속도
FAR_D, FAR_W = (85.0, 165.0), 1.2                            # 길 가운데 1.2m 안에 있어야 처음 확인. 85m 안쪽은 카메라가 이미 앞차로 잡음
FAR_S, FAR_LOST_S, FAR_MAX, FAR_GAP_S = 0.8, 3.0, 0.5, 1.7
START_MOVE_M, START_MAX_S, START_V = 1.0, 1.8, 0.8


def line_gap(y_rel, d, xs, ys):
  """옆 차 가운데가 우리 차선에서 바깥으로 떨어진 거리. y_rel 왼쪽 +, ys(모델 차선) 오른쪽 +."""
  if len(xs) < 2 or len(xs) != len(ys) or d > xs[-1]:
    return None
  y = ys[-1]
  for i in range(1, len(xs)):
    if xs[i] >= d:
      w = (d - xs[i - 1]) / max(1e-3, xs[i] - xs[i - 1])
      y = ys[i - 1] + (ys[i] - ys[i - 1]) * w
      break
  return abs(y_rel) - abs(y) if y_rel * -y > 0 else None


class CutInWatch:
  def __init__(self):
    self.t = {}           # 번호 → [거리(차선까지), 다가오는 속도, 이어진 시간, 처음 거리, 차선 위 시간, 마지막 본 뒤 시간]
    self.hold = 0.0
    self.limit = None

  def update(self, dt, v, side_objs, left_line, right_line):
    """side_objs: [(번호, d, y, v)]. *_line: (x목록, y목록, 믿음). 돌려주는 값: 가속 상한 또는 None."""
    seen, hit = set(), None
    for oid, d, y, vo in side_objs:
      ln = left_line if y > 0 else right_line
      if oid < 0 or not CUT_D[0] < d < min(CUT_D[1], 2.2 * v) or ln[2] < 0.5 or vo < 3.0 or vo > v + 1.0:
        continue
      g = line_gap(y, d, ln[0], ln[1])
      if g is None or not -1.0 < g < 3.0:
        continue
      seen.add(oid)
      s = self.t.get(oid)
      if s is None or abs(g - s[0]) > 0.8:       # 새로 보거나 번호가 다른 차로 튐
        self.t[oid] = [g, 0.0, 0.0, g, 0.0, 0.0]
        continue
      rate = (s[0] - g) / max(dt, 1e-3)
      s[1] += (rate - s[1]) * min(1.0, dt / 0.4)
      s[0] = g
      s[5] = 0.0
      if s[1] > CUT_CLOSE_RATE:
        s[2] += dt
      else:
        s[2], s[3] = 0.0, g
      s[4] = s[4] + dt if g < CUT_ON_LINE and s[1] > -0.1 else 0.0
      if (s[2] >= CUT_CLOSE_S and s[3] - g >= CUT_MOVED and g < CUT_NEAR_LINE) or s[4] >= CUT_ON_S:
        need = 0.0 if d > 1.5 * v + 4.0 and vo > v - 3.0 else -0.4 if d > v + 4.0 else -0.6
        hit = need if hit is None else min(hit, need)
    for oid in list(self.t):
      if oid not in seen:
        self.t[oid][5] += dt
        if self.t[oid][5] > 0.5:
          del self.t[oid]
    if hit is not None:
      self.hold, self.limit = 1.0, hit
    else:
      self.hold = max(0.0, self.hold - dt)
      if self.hold <= 0.0:
        self.limit = None
    return self.limit


class JamWatch:
  def __init__(self):
    self.t = {}
    self.hold = 0.0
    self.limit = None

  def update(self, dt, v, lead, center):
    """lead: (d, v) 또는 None. center: [(번호, d, v)] 우리 차로 앞쪽 차들."""
    hit = None
    seen = set()
    if lead is not None and v > 60 / 3.6:
      for oid, d, vo in center:
        if oid < 0 or d < lead[0] + 8.0 or vo < 2.0 or v - vo < JAM_SLOWER:
          continue
        need = (v * v - vo * vo) / 2.0 / max(5.0, d - 10.0 - 1.2 * vo)
        if need < JAM_NEED:
          continue
        seen.add(oid)
        self.t[oid] = self.t.get(oid, 0.0) + dt
        if self.t[oid] >= JAM_S:
          lim = 0.0 if need < 1.0 else -0.4 if need < 1.6 else -0.6
          hit = lim if hit is None else min(hit, lim)
    self.t = {k: t for k, t in self.t.items() if k in seen}
    if hit is not None:
      self.hold, self.limit = 1.0, hit
    else:
      self.hold = max(0.0, self.hold - dt)
      if self.hold <= 0.0:
        self.limit = None
    return self.limit


def path_y(d, xs, ys):
  """모델이 갈 길의 옆 위치(오른쪽 +). 길 끝보다 멀면 None."""
  if len(xs) < 2 or len(xs) != len(ys) or d > xs[-1]:
    return None
  lo, hi = 0, len(xs) - 1
  while hi - lo > 1:
    mid = (lo + hi) // 2
    lo, hi = (mid, hi) if xs[mid] <= d else (lo, mid)
  return ys[lo] + (ys[hi] - ys[lo]) * (d - xs[lo]) / max(1e-3, xs[hi] - xs[lo])


def far_hold_width(d):
  """확인된 뒤 허용하는 옆 오차. 멀수록 굽은 길에서 모델 길이 어긋나므로 넓게(60m 1.2 → 120m 3.0)."""
  return 1.2 + 1.8 * min(1.0, max(0.0, (d - 60.0) / 60.0))


class FarLeadWatch:
  def __init__(self):
    self.reset()

  def reset(self):
    self.t = {}           # 번호 → [이어 본 시간, 마지막 본 뒤 시간]
    self.car = None       # 확인된 앞차 [거리, 속도, 마지막 본 뒤 시간, 옆으로 벗어난 시간]

  def update(self, dt, v, lead, points, xs, ys):
    """lead: 지금 인정된 앞차 (d, v) 또는 None. points: [(번호, d, 옆 왼쪽+, 상대속도)]. 돌려주는 값: 가속 상한 또는 None."""
    if v < FAR_V - (3.0 if self.car else 0.0):
      self.reset()
      return None
    if self.car is not None:
      self.car[0] += (self.car[1] - v) * dt
      self.car[2] += dt
    near, seen = None, set()
    for oid, d, y, vr in points:
      vl = v + vr
      if not 45.0 < d < FAR_D[1] or vl < FAR_VMIN:
        continue
      py = path_y(d, xs, ys)
      if py is None:
        continue
      off = abs(y + py)
      if self.car is not None and abs(d - self.car[0]) < 12.0 and abs(vl - self.car[1]) < 3.0 and off < 5.0:
        if near is None or off < near[2]:
          near = (d, vl, off)
      if off < FAR_W and vr < -FAR_CLOSE and d > FAR_D[0]:
        seen.add(oid)
        s = self.t.setdefault(oid, [0.0, 0.0])
        s[0], s[1] = s[0] + dt, 0.0
        if s[0] >= FAR_S and (self.car is None or d < self.car[0] - 12.0):
          self.car, near = [d, vl, 0.0, 0.0], (d, vl, off)
    for oid in list(self.t):
      if oid not in seen:
        self.t[oid][1] += dt
        if self.t[oid][1] > 0.3:
          del self.t[oid]
    c = self.car
    if c is None:
      return None
    if near is not None:
      c[0], c[1], c[2] = near[0], c[1] + (near[1] - c[1]) * min(1.0, dt / 0.3), 0.0
      c[3] = max(0.0, c[3] + (dt if near[2] > far_hold_width(near[0]) else -dt))
    # 앞차로 인정됐거나(원래 추종이 맡음), 오래 안 보이거나, 옆 차로로 벗어났거나, 더 다가가지 않으면 그만
    if c[2] > FAR_LOST_S or c[3] > 0.7 or v - c[1] < 1.5 or c[0] < 45.0 or (lead is not None and lead[0] < c[0] + 8.0 and lead[1] < c[1] + 2.0):
      self.car = None
      return None
    dv = v - c[1]
    need = dv * dv / 2.0 / max(10.0, c[0] - 6.0 - FAR_GAP_S * c[1])
    return -min(FAR_MAX, max(0.15, need + 0.05)) if need > 0.08 else 0.0


class StartBoost:
  def __init__(self):
    self.stop_d = None    # 멈춰 있을 때 앞차까지 거리
    self.t = None

  def update(self, dt, v, lead, ok):
    """가속 하한(m/s²) 또는 None. ok: 속도 제어 중·브레이크 안 밟음·정지 명령 아님."""
    if lead is None:
      self.stop_d = self.t = None
      return None
    d, vl = lead
    if v < 0.1 and vl < 0.3:
      self.stop_d = d if self.stop_d is None else min(self.stop_d, d)
      self.t = None
      return None
    if self.stop_d is None or v > START_V:
      self.stop_d = self.t = None
      return None
    if not ok or vl < 0.8 or d - self.stop_d < START_MOVE_M or d < 3.0:
      return None
    self.t = (self.t or 0.0) + dt
    if self.t > START_MAX_S:
      self.stop_d = self.t = None
      return None
    return min(0.8, 0.3 * vl)


def downhill_accel_max(limit, pitch_deg):
  """내리막(1도 넘게)에서 가속 상한을 기울기만큼 낮춤. 0.3 아래로는 낮추지 않음."""
  if pitch_deg >= -1.0 or limit <= 0.3:
    return limit
  return max(0.3, limit - G * math.sin(math.radians(min(6.0, -pitch_deg - 1.0))))


class LongAssist:
  """longitudinal_planner가 매 주기 부름. 모드: 0 끔, 1 기록만, 2 적용."""
  def __init__(self):
    self.cut, self.jam, self.start, self.far = CutInWatch(), JamWatch(), StartBoost(), FarLeadWatch()
    self.pitch = None
    self.far_limit = self.far_now = None
    self.modes = {}
    self.state = ""

  def limits(self, dt, sm):
    """(가속 상한 낮춤 값 또는 None, 내리막 기울기)."""
    out, notes = None, []
    self.far_limit = None
    cs, rs, md = sm['carState'], sm['radarState'], sm['modelV2']
    v = float(cs.vEgo)
    ned = sm['carControl'].orientationNED
    if len(ned) == 3 and math.isfinite(ned[1]):
      p = math.degrees(ned[1]) - 0.5         # 로그: 0.5도가 평지
      self.pitch = p if self.pitch is None else self.pitch + (p - self.pitch) * min(1.0, dt / 1.0)
    if self.modes.get("K9CutInMode", 0) > 0 and len(md.laneLines) >= 4:
      ln = lambda i: (list(md.laneLines[i].x), list(md.laneLines[i].y), float(md.laneLineProbs[i]))
      objs = [(int(o.radarTrackId), float(o.dRel), float(o.yRel), float(o.vLead)) for o in list(rs.leadsLeft) + list(rs.leadsRight)]
      lim = self.cut.update(dt, v, objs, ln(1), ln(2)) if objs or self.cut.t or self.cut.hold > 0 else None
      if lim is not None:
        notes.append(f"CUT{lim:.1f}")
        if self.modes["K9CutInMode"] >= 2:
          out = lim
    if self.modes.get("K9JamMode", 0) > 0:
      l1 = rs.leadOne
      lim = self.jam.update(dt, v, (float(l1.dRel), float(l1.vLead)) if l1.status else None,
                            [(int(o.radarTrackId), float(o.dRel), float(o.vLead)) for o in rs.leadsCenter])
      if lim is not None:
        notes.append(f"JAM{lim:.1f}")
        if self.modes["K9JamMode"] >= 2:
          out = lim if out is None else min(out, lim)
    if self.modes.get("K9FarLeadMode", 0) > 0:
      try:
        l1, lt = rs.leadOne, sm['liveTracks']
        if cs.leftBlinker or cs.rightBlinker or int(md.meta.laneChangeState.raw) != 0 or not sm.alive['liveTracks']:
          self.far.reset()
          lim = None
        else:
          # 같은 레이더 묶음을 두 번 세도 시간만 더해지므로 문제없음(계획 주기 0.05초, 레이더 0.05초)
          lim = self.far.update(dt, v, (float(l1.dRel), float(l1.vLead)) if l1.status else None,
                                [(int(q.trackId), float(q.dRel), float(q.yRel), float(q.vRel)) for q in lt.points if q.dRel > 45.0] if v > 60 / 3.6 else [],
                                list(md.position.x), list(md.position.y))
        if lim is not None:
          notes.append(f"FAR{lim:.2f}")
          if self.modes["K9FarLeadMode"] >= 2:
            out = 0.0 if out is None else min(out, 0.0)     # 여기서는 가속만 멈추고, 감속은 far_apply가 천천히 얹음
            self.far_limit = lim
      except Exception:                                    # 여기서 난 오류가 끼어들기·정체 꼬리까지 끄지 않게
        self.far.reset()
        self.far_limit = None
    self.state = "/".join(notes)
    return out

  def far_apply(self, dt, target, ok):
    """멀리 있는 느린 앞차용 감속 상한을 천천히(0.6m/s³) 얹은 목표 가속도. 원래 목표보다 올리는 일은 없음."""
    if not ok or self.far_limit is None:
      if ok and self.far_now is not None:       # 앞차로 인정된 뒤에는 천천히 풀어 원래 추종에 넘김
        self.far_now += 1.0 * dt
        if self.far_now < target:
          return self.far_now
      self.far_now = None
      return target
    if self.far_now is None:
      self.far_now = max(self.far_limit, min(0.3, target))   # 이미 더 세게 줄이던 중이면 그 값을 붙잡지 않음
    if self.far_now > self.far_limit:
      self.far_now = max(self.far_limit, self.far_now - 0.6 * dt)
    else:
      self.far_now = min(self.far_limit, self.far_now + 1.0 * dt)
    return min(target, self.far_now)

  def accel_max(self, limit):
    if self.modes.get("K9DownhillMode", 0) >= 2 and self.pitch is not None:
      return downhill_accel_max(limit, self.pitch)
    return limit

  def boost(self, dt, sm, ok):
    if self.modes.get("K9FastStart", 0) <= 0:
      return None
    l1 = sm['radarState'].leadOne
    b = self.start.update(dt, float(sm['carState'].vEgo), (float(l1.dRel), float(l1.vLead)) if l1.status and l1.radar else None, ok)
    return b if self.modes["K9FastStart"] >= 2 else None
