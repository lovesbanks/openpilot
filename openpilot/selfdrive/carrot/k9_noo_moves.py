"""K9 NOO 차로 옮긴 곳 기억(외부 의존성 없음, 2026-12-20).

분기·진출 안내 중에 그쪽으로 차선변경을 끝까지 마친 곳(진욱님 손으로든 NOO로든)을 GPS로 저장해 두고,
다음에 같은 나들목에서 그 지점 근처에 오면 '여기는 옆에 차로가 있는 곳'이라고 알려 준다.
NOO는 이것을 옆 차로 바깥 줄을 못 봤을 때(NOLINE)의 대신 증거로만 쓴다. 실선·후측방·옆 차·앞 간격 확인은 그대로.

부하: 분기 안내가 떠 있을 때만 호출, 목록 최대 MAX_ENTRIES개, 파일 저장은 새로 배웠을 때 한 번만."""
import json
import math

MAX_ENTRIES = 40
SAME_M = 150.0          # 이 거리 안이면 같은 곳으로 보고 평균
NEAR_M = 250.0          # 저장 지점에서 이 거리 안이면 '그곳'
HEADING_TOL = 30.0      # 진행 방향 차이 허용(도)
DIST_SLACK = 250.0      # 남은 거리가 저장값보다 이만큼 멀어도 인정(조금 일찍 시작 허용)
MIN_DIST, MAX_DIST = 150.0, 5000.0   # K9(12-21): NOO 5km에 맞춤(진욱님은 4.4~5.6km 전에 옮김)


def _dist_m(lat1, lon1, lat2, lon2):
  k = 111320.0
  dy = (lat2 - lat1) * k
  dx = (lon2 - lon1) * k * math.cos(math.radians((lat1 + lat2) * 0.5))
  return math.hypot(dx, dy)


def _hdg_diff(a, b):
  return abs((a - b + 180.0) % 360.0 - 180.0)


def _gps_ok(lat, lon):
  return math.isfinite(lat) and math.isfinite(lon) and abs(lat) > 1.0 and abs(lon) > 1.0


class NooMoves:
  def __init__(self, data=""):
    self.entries = []
    self._cand = None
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

  def _find(self, lat, lon, hdg, side, radius):
    best, best_d = None, radius
    for e in self.entries:
      if e["side"] != side or _hdg_diff(e["hdg"], hdg) > HEADING_TOL:
        continue
      d = _dist_m(lat, lon, e["lat"], e["lon"])
      if d < best_d:
        best, best_d = e, d
    return best

  def here(self, lat, lon, hdg, side, dist_to_turn):
    """지난번에 이 나들목에서 그쪽으로 차로를 옮긴 곳 근처면 저장된 남은 거리(m), 아니면 0."""
    try:
      if not _gps_ok(lat, lon) or not (MIN_DIST <= dist_to_turn <= MAX_DIST):
        return 0.0
      e = self._find(lat, lon, hdg, side, NEAR_M)
      if e is None or dist_to_turn > e["dist"] + DIST_SLACK:
        return 0.0
      return e["dist"]
    except Exception:
      return 0.0

  def note_start(self, lat, lon, hdg, side, dist_to_turn):
    """분기 쪽으로 차선변경이 시작된 순간."""
    if _gps_ok(lat, lon) and MIN_DIST <= dist_to_turn <= MAX_DIST:
      self._cand = {"lat": lat, "lon": lon, "hdg": hdg, "side": side, "dist": dist_to_turn}
    else:
      self._cand = None

  def note_end(self, completed):
    """차선변경이 끝남. 끝까지 마쳤으면 기억에 넣고 True(저장 필요)."""
    c, self._cand = self._cand, None
    if c is None or not completed:
      return False
    e = self._find(c["lat"], c["lon"], c["hdg"], c["side"], SAME_M)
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
    return True
