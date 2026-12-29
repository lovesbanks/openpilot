"""K9 차로 안 자리잡기(12-23 진욱님, 외부 의존성 없음): 큰 화물차 옆 비켜 가기 · 램프 가운데 잡기 기억.
둘 다 차로 안에서만 움직이고, 손으로 핸들에 힘을 주면 바로 0이 된다. 출력은 곡률 보정값(1/m, 왼쪽 +)."""
import json
import math

from openpilot.selfdrive.controls.lib.desire_lib.exit_hug import ExitHug
from openpilot.selfdrive.controls.lib.desire_lib.edge_avoid import line_at
from openpilot.selfdrive.controls.lib.desire_lib.k9_ramp_seed import SEED as RAMP_SEED

TRUCK_OFFSET = 0.20
TRUCK_SEE_S, TRUCK_HOLD_S = 1.0, 3.0
TRUCK_NEAR_M = 30.0


def long_vehicle(objs):
  """옆 차로 앞쪽 레이더 점 두 개가 3~10m 떨어져 같은 속도로 가면 긴 차(화물차·버스)로 봄. 가까운 끝까지 거리, 아니면 None.
  objs: [(d, y, v)]. 승용차 두 대는 앞뒤 간격이 이보다 넓음."""
  o = sorted(q for q in objs if 0.0 < q[0] < 60.0 and q[2] > 8.0)
  for a, b in zip(o, o[1:]):
    if 3.0 <= b[0] - a[0] <= 10.0 and abs(a[2] - b[2]) < 0.5 and abs(a[1] - b[1]) < 0.8:
      return a[0]
  return None


class TruckShift:
  """옆 차로 큰 차를 지나치는 동안 차로 안에서 반대쪽으로 20cm 비켜 감."""
  def __init__(self):
    self.hug = ExitHug()
    self.see = {-1: 0.0, 1: 0.0}
    self.side = 0             # 비키는 쪽(-1 왼쪽, +1 오른쪽)
    self.t = 0.0              # 마지막으로 본 뒤 시간
    self.off = 0.0

  def reset(self):
    self.hug.reset()
    self.hug.fault = False    # 지킴이가 껐던 것은 그 화물차까지만(다음 차에는 다시 씀)
    self.side, self.t = 0, 0.0

  def update(self, dt, mode, v, road_ok, allowed, left_objs, right_objs, blind_l, blind_r, free_l, free_r, left_line, right_line, probs):
    """free_*: 비킬 쪽이 비었는지(옆 차·사각지대·마주 오는 차 없음)."""
    if mode <= 0 or not allowed or not road_ok:
      self.see = {-1: 0.0, 1: 0.0}
      self.reset()
      return 0.0
    near = {}
    for truck, objs in ((-1, left_objs), (1, right_objs)):
      d = long_vehicle(objs)
      self.see[truck] = min(2.0, self.see[truck] + dt) if d is not None else max(0.0, self.see[truck] - 0.5 * dt)
      near[truck] = self.see[truck] >= TRUCK_SEE_S and d is not None and d < TRUCK_NEAR_M
    if self.side == 0:
      if near[-1] and not near[1] and free_r:
        self.side, self.t = 1, 0.0
      elif near[1] and not near[-1] and free_l:
        self.side, self.t = -1, 0.0
      if self.side == 0:
        return 0.0
    truck = -self.side
    here = near[truck] or (blind_l if truck < 0 else blind_r)
    self.t = 0.0 if here else self.t + dt
    ok = self.t < TRUCK_HOLD_S and (free_r if self.side > 0 else free_l) and not near[self.side]
    dk = self.hug.update(dt, v, self.side, 200.0, True, left_line, right_line, probs, max_offset=TRUCK_OFFSET if ok else 0.0, plain=True)
    if not ok and abs(self.hug.offset_cmd) < 0.02:
      self.reset()
      return 0.0
    self.hug.mode = 2
    return dk if mode >= 2 else 0.0

  def log(self):
    return "" if self.side == 0 else f"K9TRK:{'R' if self.side > 0 else 'L'}:{self.hug.offset_cmd:+.2f}"


# ---- 램프 가운데 잡기 기억 ----
RAMP_ON, RAMP_OFF = 1 / 400, 1 / 600
BIN_M, BINS, MAX_RAMPS = 20.0, 30, 60
SAME_M, HDG = 80.0, 40.0
SHIFT_MAX, RAMP_LAT, RAMP_RATE = 0.8, 0.4, 0.4       # 저장 보정(m), 보정 옆 가속 상한(m/s²), 보정이 바뀌는 빠르기(m/s² 매 초)
RAMP_DAMP, RAMP_VEL_T, RAMP_VEL_MIN = 1.6, 0.5, 0.10                     # 바깥으로 움직이는 빠르기에 맞춰 미리 힘을 뺌(m/s² / (m/s)), 빠르기 거르는 시간(초), 이보다 느린 움직임은 카메라 흔들림으로 봄
WIDE_M, WIDE_GROW = 4.2, 0.25                        # 차로가 이보다 넓거나, 1초쯤 전보다 이만큼 넓어지면 쉼(갈라짐·합쳐짐)
# 처음 가는 램프의 기본 보정(m, 바깥쪽). 로그 램프 커브 31개가 모두 안쪽으로 붙음(오른쪽 평균 57cm, 왼쪽 36cm, 오른쪽은 급할수록 더). (완만할 때, 급할 때)
PRIOR = {-1: (0.35, 0.55), 1: (0.20, 0.30)}
# 일반 도로 커브(12-29). 로그 커브 262개: 반경 200~400m 오른쪽 29cm·왼쪽 19cm, 100~200m 오른쪽 39cm·왼쪽 22cm 안쪽. 램프보다 약하게
ROAD_PRIOR = {-1: (0.20, 0.35), 1: (0.15, 0.25)}
ROAD_LAT, ROAD_K_MAX = 0.3, 1 / 50                       # 보정 옆 가속 상한(m/s²), 이보다 급한 굽음(교차로 회전)에서는 쉼
ROAD_V, ROAD_V_OFF, ROAD_V_MAX = 42 / 3.6, 38 / 3.6, 95 / 3.6      # 켜는 속도, 끄는 속도(그 아래는 저속 중앙 잡기 몫), 이보다 빠른 길은 일반 도로로 안 봄
ROAD_WIDE_M, ONC_HOLD_S = 3.7, 3.0                       # 차로가 이보다 넓게 보이면 쉼(갓길 선을 잘못 본 것일 수 있음), 마주 오는 차를 본 뒤 쉬는 시간


def ramp_prior(sg, k, prior=PRIOR):
  """sg: 굽은 쪽(왼쪽 1). k: 지금 굽은 정도. 보정(왼쪽 +)."""
  a, b = prior[sg]
  return -sg * (a + (b - a) * max(0.0, min(1.0, (abs(k) - 1 / 250) / (1 / 100 - 1 / 250))))


def _dist(a, b, c, d):
  return math.hypot((c - a) * 111320.0, (d - b) * 111320.0 * math.cos(math.radians((a + c) * 0.5)))


def beside(leads):
  """옆 차로 앞쪽 15m 안(나란히 가는 앞부분)에 움직이는 차가 있는지. 멈춘 것은 가드레일·벽일 수 있어 뺌."""
  return any(math.isfinite(o.dRel) and 0.0 <= o.dRel < 15.0 and o.vLead > 3.0 for o in leads)


def road_curve_ok(v, curv_left, highway, turn, turn_d, atc, blinker, running=False):
  """일반 도로 커브 가운데 잡기를 켤 길인지. 교차로 회전·분기·깜빡이·고속도로(램프 기능 몫)에서는 끔."""
  # 길 안내 중에는 몇 km 앞이어도 'fork right prepare', 'straight prepare'가 늘 옴(12-29 가상 시험장에서 찾음) → 준비 단계에서는 거리로만 봄
  acting = atc not in ("", "none") and not atc.endswith(" prepare") and not atc.startswith("straight")
  return bool(not highway and (ROAD_V_OFF if running else ROAD_V) < v < ROAD_V_MAX and abs(curv_left) < ROAD_K_MAX and not blinker and
              not (turn > 0 and turn_d < (400.0 if turn in (3, 4) else 150.0)) and not acting)


def oncoming(points, curv_left):
  """마주 오는 차가 왼쪽 차로에 있는지. 굽은 길에서는 먼 차가 길을 따라 옆으로 옮겨 보이므로 곧은 길 기준과 굽은 길 기준을 둘 다 봄."""
  for p in points:
    d, y = float(p.dRel), float(p.yRel)
    if 0.0 < d < 160.0 and float(p.vLead) < -1.0 and (0.5 < y < 9.0 or 0.5 < y - curv_left * d * d / 2.0 < 9.0):
      return True
  return False


class RampCenter:
  """고속도로 램프에서 가운데에서 벗어난 양을 커브 시작부터 20m마다 저장하고, 다음에 같은 램프에서 그만큼 미리 반대로 보정.
  거리의 기준은 GPS가 아니라 '커브가 시작된 순간'. GPS는 어느 램프인지 알아볼 때만 씀.
  저장값은 돌 때마다 고침: 새 값 = 0.8 × 옛 값 + 0.7 × 남은 벗어남. 손으로 거든 곳은 거든 쪽으로 0.3m 더 원하는 것으로 봄.
  처음 가는 램프와 아직 못 배운 자리는 기본 보정(PRIOR)을 씀(12-27). 어느 쪽이든 차로 가운데를 지나면 더 밀지 않음."""
  def __init__(self, data="", seed=RAMP_SEED, prior=PRIOR, lat_max=RAMP_LAT, learn=True, tag="K9RC", wide=WIDE_M):
    """learn=False: 자리를 외우지 않고 기본 보정만 씀(일반 도로)."""
    self.prior, self.lat_max, self.learn, self.tag, self.wide = prior, lat_max, learn, tag, wide
    self.seed = [[float(e[0]), float(e[1]), float(e[2]), int(e[3]), 0, ([float(v) for v in e[5]] + [0.0] * BINS)[:BINS]] for e in seed]     # 저장하지 않음
    self.p = []                # [위도, 경도, 방향, 굽은 쪽, 순서, [보정(왼쪽 +) ...]]
    try:
      for e in json.loads(data) if data else []:
        u = [max(-SHIFT_MAX, min(SHIFT_MAX, float(v))) for v in e[5]][:BINS]
        if all(math.isfinite(float(v)) for v in e[:3]) and len(u) == BINS and all(math.isfinite(v) for v in u):
          self.p.append([float(e[0]), float(e[1]), float(e[2]), int(e[3]), int(e[4]), u])
    except Exception:
      self.p = []
    self.p = self.p[-MAX_RAMPS:]
    self.cur = None
    self.lat_cmd = 0.0
    self.dirty = False
    self.note = ""
    self.note_t = 0.0

  def dumps(self):
    return json.dumps([[round(e[0], 5), round(e[1], 5), round(e[2]), e[3], e[4], [round(v, 2) for v in e[5]]] for e in self.p],
                      separators=(",", ":"))

  def _find(self, lat, lon, hdg, sg):
    for src in (self.p, self.seed):         # 차가 배운 것이 먼저
      e = self._near(src, lat, lon, hdg, sg)
      if e is not None:
        return e
    return None

  @staticmethod
  def _near(src, lat, lon, hdg, sg):
    best, bd = None, SAME_M
    for e in src:
      if e[3] == sg and abs((e[2] - hdg + 180.0) % 360.0 - 180.0) < HDG:
        d = _dist(lat, lon, e[0], e[1])
        if d < bd:
          best, bd = e, d
    return best

  def update(self, dt, mode, highway, lat, lon, hdg, v, curv_left, active, lane_ok, pressed, torque, left_line, right_line, probs, blind_l=False, blind_r=False):
    """blind_*: 후측방 경고(그쪽으로는 안 밂). curv_left: 지금 도는 곡률(왼쪽 +). torque: 왼쪽 +. lane_ok: 차선변경 중이 아님."""
    self.note_t = max(0.0, self.note_t - dt)
    if mode <= 0:
      self.cur, self.lat_cmd = None, 0.0
      return 0.0
    c = self.cur
    if c is None:
      if highway and lane_ok and abs(curv_left) > RAMP_ON and v > 8.0 and abs(lat) > 1.0 and abs(lon) > 1.0:
        sg = 1 if curv_left > 0 else -1
        c = self.cur = {"lat": lat, "lon": lon, "hdg": hdg, "sg": sg, "s": 0.0, "off": 0.0, "act": 0.0, "t": 0.0,
                        "b": [[0.0, 0.0] for _ in range(BINS)], "u": [0.0] * BINS, "pos": None, "vel": 0.0, "w": None, "w0": None, "wt": 0.0, "e": self._find(lat, lon, hdg, sg)}
      else:
        self.lat_cmd = 0.0
        return 0.0
    c["s"] += v * dt
    c["t"] += dt
    c["act"] += dt if active else 0.0
    c["off"] = c["off"] + dt if curv_left * c["sg"] < RAMP_OFF else 0.0
    flip = not self.learn and curv_left * c["sg"] < -RAMP_OFF        # S자: 굽은 쪽이 바뀌면 바로 새 커브로
    if flip or c["off"] > 1.0 or not lane_ok or not highway or (self.learn and c["s"] > BIN_M * BINS) or (self.learn and c["t"] > 90.0):
      self._finish(c)
      self.cur, self.lat_cmd = None, 0.0
      return 0.0
    yl, yr = line_at(left_line, 3.0), line_at(right_line, 3.0)
    seen = yl is not None and yr is not None and min(probs) >= 0.5 and 2.8 <= yr - yl <= 4.6
    want = 0.0
    i = min(BINS - 1, int(c["s"] / BIN_M))
    pos = 0.0
    if seen:
      pos = (yl + yr) / 2.0             # 차로 가운데가 오른쪽(+)이면 차는 왼쪽으로 벗어난 것 → pos = 왼쪽으로 벗어난 양
      if c["pos"] is not None and abs(pos - c["pos"]) < 0.25:
        c["vel"] += ((pos - c["pos"]) / max(dt, 1e-3) - c["vel"]) * min(1.0, dt / RAMP_VEL_T)
      else:
        c["vel"] = 0.0                  # 차선이 튐
      c["pos"] = pos
      c["w"] = yr - yl if c["w"] is None else c["w"] + (yr - yl - c["w"]) * min(1.0, dt / 1.0)
      if c["w0"] is None:
        c["w0"] = yr - yl
      c["wt"] = c["wt"] + dt if yr - yl - c["w0"] > WIDE_GROW else max(0.0, c["wt"] - dt) if c["wt"] < 0.5 else c["wt"]      # 0.5초 넘게 넓어졌으면 그 커브는 끝까지 넓은 것으로
      if active:
        help_ = (0.3 if torque > 0 else -0.3) if pressed else 0.0
        c["b"][i][0] += -pos + help_
        c["b"][i][1] += 1.0
    else:
      c["pos"], c["vel"], c["w"] = None, 0.0, None
    if seen and active and not pressed and yr - yl <= self.wide and yr - yl - c["w"] < WIDE_GROW and (self.learn or c["wt"] < 0.5):
      j = min(BINS - 1, int((c["s"] + v * 1.0) / BIN_M))      # 1초 앞의 보정을 미리
      u = c["e"][5][j] if c["e"] is not None else 0.0
      prior = u == 0.0
      if prior:
        u = ramp_prior(c["sg"], curv_left, self.prior) if mode >= 2 or not self.learn else 0.0
      # 이미 가운데를 지나 반대로 벗어나 있으면 더 밀지 않음
      if abs(u) >= 0.15 and not (blind_l if u > 0.0 else blind_r):
        if u * -pos > -0.05 * abs(u):
          L = max(15.0, v * 2.0)
          want = max(-self.lat_max, min(self.lat_max, 0.5 * (u - pos) * 2.0 * v * v / (L * L)))
          if want * u < 0.0:
            want = 0.0
        out = c["vel"] * (1.0 if u > 0.0 else -1.0) - RAMP_VEL_MIN
        if out > 0.0:                     # 바깥으로 움직이는 중이면 그만큼 미리 뺌(가운데를 지나치지 않게)
          want = max(-self.lat_max, min(self.lat_max, want - math.copysign(RAMP_DAMP * out, u)))
          if want * u < 0.0 and pos * u < 0.05 * abs(u):
            want = 0.0                    # 가운데를 넘어가기 전에는 안쪽으로 되밀지 않음
        if prior and want * u > 0.0:
          c["u"][i] = u
    step = RAMP_RATE * dt if not pressed else 1e9
    self.lat_cmd += max(-step, min(step, want - self.lat_cmd))
    return self.lat_cmd / max(v * v, 1.0) if mode >= 2 else 0.0

  def _finish(self, c):
    if not self.learn:
      return
    n = sum(1 for b in c["b"] if b[1] > 0)
    if c["s"] < 80.0 or n < 3 or c["act"] < 0.8 * c["t"]:
      return
    m = [b[0] / b[1] if b[1] > 0 else 0.0 for b in c["b"]]
    e = c["e"]
    if e is not None and not any(e is o for o in self.p):    # 예습으로 돈 램프: 그 값에서 시작해 차 기억으로 배움
      e = [*e[:4], 0, list(e[5])]
      self.p.append(e)
    if e is None and max(abs(v) for v in m) < 0.3:
      return                            # 가운데로 잘 돈 램프는 저장하지 않음
    q = 1 + max((x[4] for x in self.p), default=0)
    if e is None:
      e = [c["lat"], c["lon"], c["hdg"], c["sg"], q, [0.0] * BINS]
      self.p.append(e)
    e[4] = q
    if len(self.p) > MAX_RAMPS:
      self.p.remove(min(self.p, key=lambda x: x[4]))
    # 기본 보정으로 민 자리는 그 값이 '옛 값'. 배웠는데 0이면 0.01로 남김(0은 '아직 못 배움')
    e[5] = [(round(max(-SHIFT_MAX, min(SHIFT_MAX, 0.8 * (o or w) + 0.7 * v)), 2) or 0.01) if b[1] > 0 else o for o, w, v, b in zip(e[5], c["u"], m, c["b"])]
    self.dirty = True
    self.note, self.note_t = f"LEARN{max(m, key=abs):+.1f}", 2.0

  def log(self):
    if self.note_t > 0.0:
      return f"{self.tag}:{self.note}"
    return f"{self.tag}:{self.lat_cmd:+.2f}" if abs(self.lat_cmd) > 0.02 else ""
