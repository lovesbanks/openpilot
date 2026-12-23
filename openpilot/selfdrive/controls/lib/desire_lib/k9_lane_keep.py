"""K9 차로 안 자리잡기(12-23 진욱님, 외부 의존성 없음): 큰 화물차 옆 비켜 가기 · 램프 가운데 잡기 기억.
둘 다 차로 안에서만 움직이고, 손으로 핸들에 힘을 주면 바로 0이 된다. 출력은 곡률 보정값(1/m, 왼쪽 +)."""
import json
import math

from openpilot.selfdrive.controls.lib.desire_lib.exit_hug import ExitHug
from openpilot.selfdrive.controls.lib.desire_lib.edge_avoid import line_at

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


def _dist(a, b, c, d):
  return math.hypot((c - a) * 111320.0, (d - b) * 111320.0 * math.cos(math.radians((a + c) * 0.5)))


class RampCenter:
  """고속도로 램프에서 가운데에서 벗어난 양을 커브 시작부터 20m마다 저장하고, 다음에 같은 램프에서 그만큼 미리 반대로 보정.
  거리의 기준은 GPS가 아니라 '커브가 시작된 순간'. GPS는 어느 램프인지 알아볼 때만 씀.
  저장값은 돌 때마다 고침: 새 값 = 0.8 × 옛 값 + 0.7 × 남은 벗어남. 손으로 거든 곳은 거든 쪽으로 0.3m 더 원하는 것으로 봄."""
  def __init__(self, data=""):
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
    best, bd = None, SAME_M
    for e in self.p:
      if e[3] == sg and abs((e[2] - hdg + 180.0) % 360.0 - 180.0) < HDG:
        d = _dist(lat, lon, e[0], e[1])
        if d < bd:
          best, bd = e, d
    return best

  def update(self, dt, mode, highway, lat, lon, hdg, v, curv_left, active, lane_ok, pressed, torque, left_line, right_line, probs):
    """curv_left: 지금 도는 곡률(왼쪽 +). torque: 왼쪽 +. lane_ok: 차선변경 중이 아님."""
    self.note_t = max(0.0, self.note_t - dt)
    if mode <= 0:
      self.cur, self.lat_cmd = None, 0.0
      return 0.0
    c = self.cur
    if c is None:
      if highway and lane_ok and abs(curv_left) > RAMP_ON and v > 8.0 and abs(lat) > 1.0 and abs(lon) > 1.0:
        sg = 1 if curv_left > 0 else -1
        c = self.cur = {"lat": lat, "lon": lon, "hdg": hdg, "sg": sg, "s": 0.0, "off": 0.0, "act": 0.0, "t": 0.0,
                        "b": [[0.0, 0.0] for _ in range(BINS)], "e": self._find(lat, lon, hdg, sg)}
      else:
        self.lat_cmd = 0.0
        return 0.0
    c["s"] += v * dt
    c["t"] += dt
    c["act"] += dt if active else 0.0
    c["off"] = c["off"] + dt if curv_left * c["sg"] < RAMP_OFF else 0.0
    if c["off"] > 1.0 or not lane_ok or not highway or c["s"] > BIN_M * BINS or c["t"] > 90.0:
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
      if active:
        help_ = (0.3 if torque > 0 else -0.3) if pressed else 0.0
        c["b"][i][0] += -pos + help_
        c["b"][i][1] += 1.0
    if c["e"] is not None and seen and active and not pressed:
      j = min(BINS - 1, int((c["s"] + v * 1.0) / BIN_M))      # 1초 앞의 보정을 미리
      u = c["e"][5][j]
      # 이미 가운데를 지나 반대로 벗어나 있으면 더 밀지 않음
      if abs(u) >= 0.15 and u * -pos > -0.05 * abs(u):
        L = max(15.0, v * 2.0)
        want = max(-RAMP_LAT, min(RAMP_LAT, 0.5 * (u - pos) * 2.0 * v * v / (L * L)))
        if want * u < 0.0:
          want = 0.0
    step = RAMP_RATE * dt if not pressed else 1e9
    self.lat_cmd += max(-step, min(step, want - self.lat_cmd))
    return self.lat_cmd / max(v * v, 1.0) if mode >= 2 else 0.0

  def _finish(self, c):
    n = sum(1 for b in c["b"] if b[1] > 0)
    if c["s"] < 80.0 or n < 3 or c["act"] < 0.8 * c["t"]:
      return
    m = [b[0] / b[1] if b[1] > 0 else 0.0 for b in c["b"]]
    e = c["e"]
    if e is None and max(abs(v) for v in m) < 0.3:
      return                            # 가운데로 잘 돈 램프는 저장하지 않음
    q = 1 + max((x[4] for x in self.p), default=0)
    if e is None:
      e = [c["lat"], c["lon"], c["hdg"], c["sg"], q, [0.0] * BINS]
      self.p.append(e)
      if len(self.p) > MAX_RAMPS:
        self.p.remove(min(self.p, key=lambda x: x[4]))
    e[4] = q
    e[5] = [max(-SHIFT_MAX, min(SHIFT_MAX, 0.8 * o + 0.7 * v)) if b[1] > 0 else o for o, v, b in zip(e[5], m, c["b"])]
    self.dirty = True
    self.note, self.note_t = f"LEARN{max(m, key=abs):+.1f}", 2.0

  def log(self):
    if self.note_t > 0.0:
      return f"K9RC:{self.note}"
    return f"K9RC:{self.lat_cmd:+.2f}" if abs(self.lat_cmd) > 0.02 else ""
