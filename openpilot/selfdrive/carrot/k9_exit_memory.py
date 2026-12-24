"""K9 나들목 기억(외부 의존성 없음).

고속도로 분기에서 진출 차로가 실제로 열린 지점(GPS)과 그때 남은 거리를 저장해 두고,
다음에 같은 나들목을 지날 때 그 지점에 왔는지 알려 준다.

부하: 저장 목록은 최대 MAX_ENTRIES개. 분기 안내가 떠 있을 때만 호출하고, 파일 저장은 새로 배웠을 때 한 번만 한다.
안전: 이 모듈은 '여기가 지난번에 열린 곳'이라는 사실만 알려 준다. 실제 차선변경 시작은 호출한 쪽에서
      카메라로 본 도로 폭·옆 차·사각지대 확인을 모두 통과해야 한다."""
import json
import math

MAX_ENTRIES = 30
SAME_EXIT_M = 150.0      # 이 거리 안이면 같은 나들목으로 본다
NEAR_M = 300.0           # 저장 지점에서 이 거리 안에 있어야 '도착'으로 본다
HEADING_TOL = 30.0       # 진행 방향 차이 허용(도)
DIST_MARGIN = 20.0       # 저장된 남은 거리보다 이만큼 일찍부터 인정
MIN_DIST, MAX_DIST = 60.0, 600.0


def _dist_m(lat1, lon1, lat2, lon2):
  k = 111320.0
  dy = (lat2 - lat1) * k
  dx = (lon2 - lon1) * k * math.cos(math.radians((lat1 + lat2) * 0.5))
  return math.hypot(dx, dy)


def _hdg_diff(a, b):
  return abs((a - b + 180.0) % 360.0 - 180.0)


class ExitMemory:
  def __init__(self, data=""):
    self.entries = []
    self.dirty = False
    self.state = ""          # 로그용
    self._cand = None        # 이번 통과에서 본 '열린 지점' 후보
    self._started = False
    self._learned = False   # 한 번 지날 때 한 곳만 배운다
    try:
      for e in json.loads(data) if data else []:
        if all(k in e for k in ("lat", "lon", "hdg", "side", "dist")):
          self.entries.append({"lat": float(e["lat"]), "lon": float(e["lon"]), "hdg": float(e["hdg"]),
                               "side": str(e["side"]), "dist": float(e["dist"]), "n": int(e.get("n", 1))})
    except Exception:
      self.entries = []
    self.entries = self.entries[:MAX_ENTRIES]

  def dumps(self):
    return json.dumps([{k: (round(v, 6) if k in ("lat", "lon") else round(v, 1) if isinstance(v, float) else v)
                        for k, v in e.items()} for e in self.entries], separators=(",", ":"))

  @staticmethod
  def _gps_ok(lat, lon):
    return math.isfinite(lat) and math.isfinite(lon) and abs(lat) > 1.0 and abs(lon) > 1.0

  def _find(self, lat, lon, hdg, side, radius):
    best, best_d = None, radius
    for e in self.entries:
      if e["side"] != side or _hdg_diff(e["hdg"], hdg) > HEADING_TOL:
        continue
      d = _dist_m(lat, lon, e["lat"], e["lon"])
      if d < best_d:
        best, best_d = e, d
    return best

  def hit(self, lat, lon, hdg, side, dist_to_turn):
    """지난번에 진출 차로가 열린 지점에 왔으면 True."""
    if not self._gps_ok(lat, lon) or not (MIN_DIST < dist_to_turn < MAX_DIST):
      return False
    e = self._find(lat, lon, hdg, side, NEAR_M)
    ok = e is not None and dist_to_turn <= e["dist"] + DIST_MARGIN
    if ok:
      self.state = f"HIT:{e['dist']:.0f}:n{e['n']}"
    return ok

  # ---- 배우기 ----
  def note_open(self, lat, lon, hdg, side, dist_to_turn):
    """이번 통과에서 진출 차로가 열린 것을 카메라로 처음 확인한 순간."""
    if self._cand is None and not self._learned and self._gps_ok(lat, lon) and MIN_DIST < dist_to_turn < MAX_DIST:
      self._cand = {"lat": lat, "lon": lon, "hdg": hdg, "side": side, "dist": dist_to_turn}

  def note_started(self, side):
    """그쪽으로 차선변경이 시작됨."""
    if self._cand is not None and self._cand["side"] == side:
      self._started = True

  def note_done(self):
    """차선변경이 끝까지 완료됨 → 후보를 기억에 넣는다."""
    if self._cand is None or not self._started:
      self._cand = None
      self._started = False
      return False
    c = self._cand
    e = self._find(c["lat"], c["lon"], c["hdg"], c["side"], SAME_EXIT_M)
    if e is None:
      if len(self.entries) >= MAX_ENTRIES:
        self.entries.sort(key=lambda x: x["n"])
        self.entries.pop(0)
      c["n"] = 1
      self.entries.append(c)
    else:
      for k in ("lat", "lon", "dist"):
        e[k] = 0.5 * e[k] + 0.5 * c[k]
      e["hdg"] = c["hdg"]
      e["n"] = min(99, e["n"] + 1)
    self.dirty = True
    self.state = f"LEARN:{c['dist']:.0f}"
    self._cand = None
    self._started = False
    self._learned = True
    return True

  def reset_pass(self):
    """분기 안내가 끝나면 다음 나들목을 위해 초기화."""
    self._cand = None
    self._started = False
    self._learned = False


# ---- 모드 2: 기억한 나들목 앞 미리 감속 ----
APPROACH_SEC = 7.0                    # 진출 차로가 열린 지점부터 분기점까지 확보할 시간. 깜빡이 2초 + 늦은 진입 막기 4초(K9ForkLateCut 40) + 여유 1초(12-24)
APPROACH_MIN_KPH = 55.0               # 아무리 짧은 진출 차로라도 이보다 느리게는 만들지 않음
APPROACH_MATCH_M = 150.0              # 저장 지점까지 거리와 '남은 거리 차이'가 이만큼 안에서 맞아야 같은 나들목


def approach_speed_kph(entries, lat, lon, hdg, side, dist_to_turn):
  """기억한 나들목이면 (목표 속도 km/h, 진출 차로가 열리는 남은 거리 m), 아니면 None.
  진출 차로가 짧게 열리는 나들목(예: 100m)에서 차선변경 시간을 벌기 위한 값. 차선변경 판단에는 쓰지 않는다."""
  try:
    if not ExitMemory._gps_ok(lat, lon) or not (0.0 < dist_to_turn < 1500.0):
      return None
    best = None
    for e in entries:
      if e.get("side") != side or _hdg_diff(float(e["hdg"]), hdg) > 45.0:
        continue
      d = _dist_m(lat, lon, float(e["lat"]), float(e["lon"]))
      if abs(d - max(0.0, dist_to_turn - float(e["dist"]))) > APPROACH_MATCH_M and d > APPROACH_MATCH_M:
        continue
      if best is None or d < best[0]:
        best = (d, e)
    if best is None:
      return None
    open_dist = float(best[1]["dist"])
    return max(APPROACH_MIN_KPH, open_dist / APPROACH_SEC * 3.6), open_dist
  except Exception:
    return None
