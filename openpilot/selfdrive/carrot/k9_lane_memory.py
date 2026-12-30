"""K9(12-30 진욱님) 분기 앞에서 내가 달린 차로 기억. 기록만 함(화면·속도·핸들을 바꾸지 않음).

차로 번호를 세지 않는다. 분기로 잘 빠져나갔을 때, 분기 2km 앞부터의 '왼쪽·오른쪽 도로 끝까지 거리'를 100m마다 외워 두고,
다음에 같은 자리를 지날 때 지금 거리와 견준다. 한 차로 옆이면 왼쪽은 +3.5m, 오른쪽은 -3.5m처럼 서로 맞물려 바뀐다.
도로 끝이 한쪽이라도 흐리거나 맞물리지 않으면 모르는 것으로 둔다.
외우는 때: 티맵이 가라는 쪽 분기점을 지나고 600m를 더 가는 동안 목적지까지 남은 거리가 달린 만큼 줄었을 때만
(분기를 놓치면 티맵이 길을 다시 찾아 남은 거리가 늘어남. '경로 벗어남' 표시는 기록에서 한 번도 안 켜져 믿지 않음).
로그(carrotMan.k9Road): 'LM4@700:R1n2' = 오른쪽 분기 700m 앞, 기억한 차로가 오른쪽으로 한 차로 옆, 두 번 같게 본 자리. S 같은 차로, ? 애매함.
부하: 1초에 4번만 셈."""
import json
import math

MAX_FORKS = 60
AHEAD_M, STEP_M = 2000.0, 100.0
SAMPLE_S, MEDIAN_N = 0.25, 7
EDGE_STD, MIN_V = 0.6, 50 / 3.6
LANE_M, SAME_M, LANE_TOL, SUM_TOL = 3.5, 1.2, 1.1, 1.0
NEAR_M, HEADING_TOL, DIST_TOL = 15.0, 25.0, 250.0     # 기억한 점을 이만큼 가까이, 같은 방향으로, 분기까지 거리도 비슷하게 지날 때만
FORK_SAME_M, PASS_M, CONFIRM_M, LEFT_TOL = 150.0, 80.0, 600.0, 250.0
MIN_POINTS = 4
SHOW_M = 30.0              # 견준 결과를 로그에 남기는 거리


def _dist_m(lat1, lon1, lat2, lon2):
  return math.hypot((lon2 - lon1) * 111320.0 * math.cos(math.radians((lat1 + lat2) * 0.5)), (lat2 - lat1) * 111320.0)


def _hdg(a, b):
  return abs((a - b + 180.0) % 360.0 - 180.0)


def lane_offset(left, right, mem_left, mem_right):
  """지금 차로가 기억한 차로에서 오른쪽으로 몇 차로 옆인가(왼쪽이면 음수). 모르면 None, 애매하면 '?'."""
  dl, dr = left - mem_left, right - mem_right
  if abs(dl + dr) > SUM_TOL:
    return None                            # 도로 폭이 달라짐(차로가 늘었거나 가려짐)
  d = 0.5 * (dl - dr)
  if abs(d) < SAME_M:
    return 0
  n = round(d / LANE_M)
  return n if n and abs(d - n * LANE_M) < LANE_TOL else "?"


class LaneMemory:
  """forks: [위도, 경도, 방향, 쪽(3 왼쪽, 4 오른쪽), 순서, [[분기까지 m, 위도, 경도, 왼쪽 끝, 오른쪽 끝, 같게 본 횟수, 방향], ...]]"""

  def __init__(self, data=""):
    self.forks, self.q = [], 0
    try:
      for f in json.loads(data) if data else []:
        pts = [[float(v) for v in p[:5]] + [int(p[5]), float(p[6])] for p in f[5]]
        head = [float(f[0]), float(f[1]), float(f[2]), int(f[3]), int(f[4])]
        if head[3] in (3, 4) and all(math.isfinite(v) for v in head[:3]) and all(math.isfinite(v) for p in pts for v in p):
          self.forks.append(head + [pts])
          self.q = max(self.q, head[4])
    except Exception:
      self.forks, self.q = [], 0
    self.forks = sorted(self.forks, key=lambda f: f[4])[-MAX_FORKS:]
    self.dirty = False
    self.save_t = 0.0
    self.t = 0.0
    self.odo = 0.0
    self.recent = []          # 최근 (왼쪽, 오른쪽)
    self.track = []           # 지나온 점 [달린 거리, 위도, 경도, 방향, 왼쪽, 오른쪽]
    self.last = None          # 지난번 안내 (쪽, 남은 거리, 달린 거리)
    self.wait = []            # 막 지난 분기들: 제대로 빠져나갔는지 확인 중
    self.shown = None         # 마지막으로 견준 결과 (몇 차로 옆, 같게 본 횟수, 달린 거리)
    self.near, self.near_odo = [], -1e9

  def dumps(self):
    return json.dumps([[round(f[0], 5), round(f[1], 5), round(f[2]), f[3], f[4],
                        [[round(p[0]), round(p[1], 5), round(p[2], 5), round(p[3], 1), round(p[4], 1), p[5], round(p[6])] for p in f[5]]] for f in self.forks],
                      separators=(",", ":"))

  def save_due(self):
    if self.dirty and self.save_t >= 20.0:
      self.dirty, self.save_t = False, 0.0
      return True
    return False

  def log(self):
    if self.shown is None or self.last is None or self.odo - self.shown[2] > SHOW_M:
      return ""
    n, seen = self.shown[:2]
    way = "S" if n == 0 else "?" if n == "?" else ("L" if n > 0 else "R") + str(abs(n))    # 내가 오른쪽에 있으면 기억한 차로는 왼쪽
    return f"LM{self.last[0]}@{self.last[1]:.0f}:{way}n{seen}"

  def update(self, dt, v, lat, lon, hdg, turn, turn_d, edge_l, edge_r, std_l, std_r, blink, off_route, left_m):
    """turn: 티맵 안내(3 왼쪽 분기, 4 오른쪽 분기), turn_d: 분기까지 m, edge_l·edge_r: 도로 끝까지 m(둘 다 +), left_m: 목적지까지 남은 m."""
    if not (0.0 < dt < 2.0):
      self.recent, self.track, self.last, self.wait, self.shown = [], [], None, [], None
      return
    self.save_t += dt
    self.odo += v * dt
    self.t += dt
    if self.t < SAMPLE_S:
      return
    self.t = 0.0
    if not (math.isfinite(lat) and math.isfinite(lon) and abs(lat) > 1.0 and abs(lon) > 1.0):
      self.recent = []
      return
    self._passed(lat, lon, hdg, turn, turn_d, off_route, left_m)
    ok = max(std_l, std_r) <= EDGE_STD and v >= MIN_V and all(math.isfinite(q) and 0.0 < q < 30.0 for q in (edge_l, edge_r))
    if not ok:
      self.recent = []
      return
    self.recent = (self.recent + [(edge_l, edge_r)])[-MEDIAN_N:]
    if len(self.recent) < MEDIAN_N:
      return
    left, right = (sorted(q[i] for q in self.recent)[MEDIAN_N // 2] for i in (0, 1))
    if not blink:
      self.track.append([self.odo, lat, lon, hdg % 360.0, left, right])
      while self.track and self.odo - self.track[0][0] > AHEAD_M + 200.0:
        self.track.pop(0)
    if self.last is not None:
      self._compare(lat, lon, hdg, left, right)

  def _passed(self, lat, lon, hdg, turn, turn_d, off_route, left_m):
    cur = (turn, turn_d, self.odo) if turn in (3, 4) and 0.0 < turn_d < AHEAD_M + 200.0 else None
    last = self.last
    gone = last is not None and (cur is None or cur[0] != last[0] or cur[1] > last[1] + 100.0)
    if gone:
      self.shown = None
      if last[1] < PASS_M and left_m > 0.0:
        at = last[2] + last[1]             # 분기점의 달린 거리
        self.wait = (self.wait + [[at, lat, lon, hdg, last[0], [p[:] for p in self.track if 0.0 < at - p[0] <= AHEAD_M], self.odo, left_m]])[-3:]
    self.last = cur
    if off_route:
      self.wait = []
    keep = []
    for w in self.wait:
      gone_m, used_m = self.odo - w[6], w[7] - left_m
      if left_m > 0.0 and gone_m - used_m > LEFT_TOL:
        continue                           # 남은 거리가 달린 만큼 줄지 않음 = 놓치고 길을 다시 찾음
      if self.odo - w[0] < CONFIRM_M:
        keep.append(w)
      elif left_m > 0.0 and abs(gone_m - used_m) <= LEFT_TOL:
        self._learn(*w[:6])
    self.wait = keep

  def _learn(self, at, lat, lon, hdg, side, track):
    new = {}
    for p in track:                        # 100m 칸마다 가운데에 가장 가까운 점 하나
      d = at - p[0]
      b = round(d / STEP_M)
      if b >= 1 and (b not in new or abs(d - b * STEP_M) < abs(new[b][0] - b * STEP_M)):
        new[b] = [d, p[1], p[2], p[4], p[5], 1, p[3]]
    if len(new) < MIN_POINTS:
      return
    self.q += 1
    old = next((f for f in self.forks if f[3] == side and _hdg(f[2], hdg) < 40.0 and _dist_m(f[0], f[1], lat, lon) < FORK_SAME_M), None)
    if old is None:
      self.forks.append([lat, lon, hdg % 360.0, side, self.q, [new[b] for b in sorted(new)]])
      if len(self.forks) > MAX_FORKS:
        self.forks.remove(min(self.forks, key=lambda f: f[4]))
    else:
      have = {round(p[0] / STEP_M): p for p in old[5]}
      for b, p in new.items():
        o = have.get(b)
        n = lane_offset(p[3], p[4], o[3], o[4]) if o is not None else None
        if n == 0:
          o[5] = min(9, o[5] + 1)          # 같은 차로로 또 지남
        elif o is None or o[5] <= 1:
          have[b] = p
        else:
          o[5] -= 1                        # 이번만 다름
      old[4], old[5] = self.q, [have[b] for b in sorted(have)]
    self.dirty = True

  def _compare(self, lat, lon, hdg, left, right):
    side, dist = self.last[0], self.last[1]
    if abs(self.odo - self.near_odo) > 200.0:
      self.near_odo = self.odo
      self.near = [f for f in self.forks if _dist_m(f[0], f[1], lat, lon) < AHEAD_M + 1000.0]
    best, best_d = None, NEAR_M
    for f in self.near:
      if f[3] != side:
        continue
      for p in f[5]:
        if abs(p[0] - dist) > DIST_TOL or abs(p[1] - lat) > 0.0005 or _hdg(p[6], hdg) > HEADING_TOL:
          continue
        d = _dist_m(p[1], p[2], lat, lon)
        if d < best_d:
          best, best_d = p, d
    if best is None:
      return
    n = lane_offset(left, right, best[3], best[4])
    if n is None:
      return
    self.shown = (n, best[5], self.odo)
