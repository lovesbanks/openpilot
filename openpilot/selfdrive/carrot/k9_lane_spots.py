"""K9(12-25 진욱님) 오른쪽 차로가 새로 생기는 자리 기억.

지나가면서 '여기서 오른쪽 차로가 열렸고, 몇 m 뒤에 없어졌다'를 위치로 배운다(길이만 저장, 날짜·경로는 저장하지 않음).
다음에 같은 자리에서 차로가 열리면, 그 차로가 내 분기까지 이어지는지(출구 차로) 그 전에 없어지는지(합류 차로)를 알려 준다.
  "GO"    분기까지 이어짐(두 번 이상 같게 보았거나, 직접 들어가 분기까지 간 곳) → 기다리지 않고 옮겨도 됨(옆 차·후측방·차선 확인은 그대로)
  "MERGE" 분기 전에 없어짐(두 번 이상 같게 본 곳만) → 없어질 때까지 옮기지 않음
  ""      모르는 곳 → 예전 규칙
차선변경을 시작시키지 않는다. 부하: 열린 순간에만 목록을 찾음."""
import json
import math

from openpilot.selfdrive.carrot.k9_lane_spots_seed import SEED

MAX_ENTRIES = 400
SAME_M, HEADING_TOL = 80.0, 25.0
NONE_M, OPEN_M = 1.7, 2.6        # 내 차선 바깥으로 도로 끝까지: 이보다 좁으면 차로 없음 / 넓으면 있음
CONFIRM_S = 1.0
STAY_M = 1200.0                  # 이만큼 이어지면 '계속 있는 차로'
MIN_LEN_M = 40.0                 # 이보다 짧게 보인 것은 안 배움(흔들림)
MIN_V, MIN_LIMIT = 20 / 3.6, 60  # 시내·정체에서는 안 배움
REACH_M = 100.0                  # 길이가 분기까지 거리보다 이만큼 짧아도 '이어짐'으로 봄
MERGE_GAP_M = 250.0              # 분기보다 이만큼 넘게 앞에서 없어져야 합류 차로로 봄(출구 차로도 티맵 분기점보다 먼저 갈라져 보임)
BLIND_M = 150.0                  # 도로 끝이 이만큼 안 보이면 그 자리는 버림(비·큰 차)
INSIDE_SURE_M = 600.0            # 들어간 뒤 분기까지 이 안이면 한 번만 가도 믿음(더 멀면 한 번으로 셈)
INSIDE_MAX_M = 1000.0            # 들어간 뒤 분기까지 이보다 멀면 배우지 않음(그 사이 합쳐졌을 수 있음)
OVER_M = 100.0                   # 기억보다 이만큼 더 이어지면 기억이 틀린 것 → 예전 규칙


def _dist_m(lat1, lon1, lat2, lon2):
  k = 111320.0
  return math.hypot((lon2 - lon1) * k * math.cos(math.radians((lat1 + lat2) * 0.5)), (lat2 - lat1) * k)


def _same_len(a, b):
  return abs(a - b) <= max(80.0, 0.3 * max(a, b)) or (a >= STAY_M and b >= STAY_M)


class LaneSpots:
  """entries: [위도, 경도, 방향, 길이(m), 같게 본 횟수]"""

  def __init__(self, data="", seed=SEED):
    self.entries = []
    try:
      for e in json.loads(data) if data else []:
        e = [float(x) for x in e]
        if len(e) == 5 and all(math.isfinite(x) for x in e):
          self.entries.append(e[:4] + [int(e[4])])
    except Exception:
      self.entries = []
    for e in seed:
      if self.find(e[0], e[1], e[2]) is None:
        self.entries.append(list(e))
    self.entries = self.entries[:MAX_ENTRIES]
    self.dirty = False
    self.reset()

  def reset(self):
    self.none_t = 0.0       # '차로 없음'이 이어진 시간
    self.seen_none = False  # 없던 것을 본 뒤인가
    self.cand = None        # 막 열린 듯한 곳
    self.cand_t = 0.0
    self.cand_s = 0.0
    self.open = None        # 지금 열려 있는 차로의 시작점
    self.s = 0.0            # 열린 뒤 달린 거리
    self.hit = None         # 기억에 있던 자리(길이, 횟수)
    self.inside = None      # 그 차로로 들어간 뒤: (시작점, 열린 뒤 달린 거리)
    self.low_t = self.high_t = 99.0
    self.blind_s = 0.0      # 도로 끝이 안 보인 채 달린 거리
    self.went = False       # 이 차로에서 GO를 말한 적 있음
    self.in_s = 0.0

  def dumps(self):
    return json.dumps([[round(e[0], 5), round(e[1], 5), round(e[2]), round(e[3]), e[4]] for e in self.entries], separators=(",", ":"))

  def find(self, lat, lon, hdg):
    best, best_d = None, SAME_M
    for e in self.entries:
      if abs(e[0] - lat) > 0.001 or abs((e[2] - hdg + 180.0) % 360.0 - 180.0) > HEADING_TOL:
        continue
      d = _dist_m(lat, lon, e[0], e[1])
      if d < best_d:
        best, best_d = e, d
    return best

  def _learn(self, length, sure=1):
    """sure: 직접 들어가 분기까지 간 곳은 2로 셈."""
    lat, lon, hdg, ok = self.open
    length = min(STAY_M, length)
    if not ok or length < MIN_LEN_M:
      return
    e = self.find(lat, lon, hdg)
    if e is None:
      if len(self.entries) >= MAX_ENTRIES:
        self.entries.remove(min(self.entries, key=lambda x: x[4]))
      self.entries.append([lat, lon, hdg, length, sure])
    elif _same_len(e[3], length):
      e[3], e[4] = (e[3] + length) / 2.0, min(9, e[4] + sure)
    elif e[4] > 1:
      e[4] -= 1              # 이번만 다르게 봄(앞차에 가림 등)
    else:
      e[3], e[4] = length, sure          # 믿음이 약하던 곳: 새로 본 길이로
    self.dirty = True

  def _crossed(self, dt, line_y):
    """차로를 넘었나(오른쪽 1, 왼쪽 -1). 오른쪽으로 넘으면 오른쪽 줄이 발밑(0.6m 안)까지 온 뒤 다음 줄(2.1m 밖)로 바뀌고, 왼쪽은 그 반대.
    넘는 동안은 줄이 흐릿하게 나와 믿음 값은 보지 않음. 손으로 옮긴 경우는 차선변경 상태에 안 나옴(로그 00000208 942초)."""
    self.low_t, self.high_t = self.low_t + dt, self.high_t + dt
    out = 0
    if line_y < 0.6:
      out = -1 if self.high_t < 2.5 else 0
      self.low_t = 0.0
    elif line_y > 2.1:
      out = 1 if self.low_t < 2.5 else 0
      self.high_t = 0.0
    if out:
      self.low_t = self.high_t = 99.0
    return out

  def update(self, dt, v, lat, lon, hdg, limit, line_y, line_prob, edge_y, edge_std, lane_change, fork=0.0):
    """lane_change: 0 안 옮김 / 1 옮기기 시작(취소될 수 있음) / 2 오른쪽으로 거의 다 옮김 / 3 왼쪽으로 거의 다 옮김.
    fork: 내 오른쪽 분기까지 남은 거리(없으면 0)."""
    if not (0.0 < dt < 2.0):
      self.reset()
      return
    ds = v * dt
    if self.inside is not None:
      self.inside[1] += ds
      if 0.0 < fork < 60.0:          # 그 차로로 분기까지 옴 = 출구 차로
        self.open = self.inside[0]
        if self.inside[1] <= INSIDE_MAX_M and not self.inside[2]:     # 기억 때문에 들어간 것은 다시 세지 않음(스스로 굳어지지 않게)
          self._learn(self.inside[1], 2 if self.inside[1] <= INSIDE_SURE_M else 1)
        self.reset()
        return
    move = {2: 1, 3: -1}.get(lane_change, 0) or self._crossed(dt, line_y)
    if move:
      into = [self.open, self.s, self.went] if move > 0 and self.open is not None and fork > 0.0 else None
      keep = self.inside if move > 0 and into is None and lane_change == 2 and self.inside is not None and self.inside[1] - self.in_s < 200.0 else None
      in_s = self.in_s
      self.reset()
      self.inside = into or keep
      self.in_s = self.inside[1] if into else in_s
      return
    if self.open is not None:
      self.s += ds
    if self.cand is not None:
      self.cand_t += dt
      self.cand_s += ds
    if lane_change == 1:
      return
    w = edge_y - line_y
    if not (line_prob > 0.5 and edge_std < 1.0 and math.isfinite(w)):
      self.blind_s += ds
      if self.blind_s > BLIND_M:
        self._keep()
        self.cand = None
      return
    self.blind_s = max(0.0, self.blind_s - 2.0 * ds)
    if w < NONE_M:
      self.none_t += dt
      self.cand = None
      if self.none_t >= CONFIRM_S:
        if self.open is not None:
          self._learn(self.s - v * CONFIRM_S)
          self.open = self.hit = None
        self.seen_none = True
      return
    self.none_t = 0.0
    if self.open is not None:
      if self.s >= STAY_M:
        self._learn(self.s)
        self._keep()
      return
    if not self.seen_none or w <= OPEN_M:
      return
    if self.cand is None:
      ok = math.isfinite(lat) and math.isfinite(lon) and abs(lat) > 1.0 and abs(lon) > 1.0
      self.cand, self.cand_t, self.cand_s = (lat, lon, hdg % 360.0, bool(ok and v > MIN_V and limit >= MIN_LIMIT)), 0.0, 0.0
    elif self.cand_t >= CONFIRM_S:
      self.open, self.s, self.seen_none, self.went = self.cand, self.cand_s, False, False
      e = self.find(*self.open[:3]) if self.open[3] else None
      self.hit = (e[3], e[4]) if e is not None else None
      self.cand = None

  def _keep(self):
    self.open = self.hit = None
    self.seen_none = False

  def advice(self, dist):
    """dist: 내 오른쪽 분기까지 남은 거리(m)."""
    if self.open is None or self.hit is None:
      return ""
    length, n = self.hit
    if n < 2:
      return ""
    if length >= STAY_M or length >= dist + self.s - REACH_M:
      self.went = True
      return "GO"
    if length < dist + self.s - MERGE_GAP_M and self.s <= length + OVER_M:
      return "MERGE"
    return ""
