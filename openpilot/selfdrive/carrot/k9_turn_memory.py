"""K9 교차로 기억(12-23 진욱님, 외부 의존성 없음).

경로 좌·우회전에서 진욱님이 핸들을 거들어 준 교차로를 저장해 두고, 같은 교차로에서 두 번 거들었으면
다음부터 그 교차로에서만 조금 더 천천히 들어가고(속도 제어가 켜져 있을 때) 핸들을 조금 일찍 감는다.

- 점수: 회전 쪽으로 거들면 +1(최대 4), 손 없이 잘 돌면 -1, 반대로 밀면(너무 깎음) -2. 2점부터 1단계, 3점부터 2단계.
  고친 뒤 잘 돌면 점수가 내려가 원래대로 돌아가므로 과하게 굳지 않는다.
- 저장: 교차로마다 숫자 몇 개, 최대 100곳. 넘으면 가장 오래 안 간 곳부터 지움. 파일은 새로 배웠을 때만 한 번 씀.
- 근거(로그): 자동조향으로 돈 안내 회전에서 회전 쪽으로 1~5초 거든 교차로가 반복됨. 앞을 0.15~0.3초 더 보면 0~0.4초 일찍 감김."""
import json

from openpilot.selfdrive.carrot.k9_exit_memory import ExitMemory, _dist_m, _hdg_diff

MAX_ENTRIES = 100
SAME_M = 45.0            # 이 거리 안·같은 방향이면 같은 교차로(회전 지점끼리)
HDG_TOL = 35.0
SPEED_NEAR_M, STEER_NEAR_M = 160.0, 60.0
DIST_MATCH_M = 45.0      # 저장 지점까지 거리와 내비 남은 거리 차이
SCORE_MAX = 4
SPEED_KPH = {1: 13.0, 2: 11.0}     # 회전 진입 속도 상한(원래 15)
EARLY_S = {1: 0.15, 2: 0.30}       # 핸들을 감을 때 이만큼 더 앞을 봄
TURN_ON, TURN_OFF, TURN_MIN = 45.0, 25.0, 80.0   # 핸들 각도(도): 회전 시작·끝, 이보다 덜 꺾은 것은 배우지 않음
HELP_S = 1.0             # 거든 시간이 이만큼 넘어야 '거듦'
CLEAN_S = 0.4            # 손 힘이 이만큼 아래면 '손 없이 잘 돎'


def level(e):
  return 0 if e["s"] < 2 else 1 if e["s"] < 3 else 2


def load(data):
  out = []
  try:
    for e in json.loads(data) if data else []:
      if e.get("side") in ("L", "R"):
        out.append({"lat": float(e["lat"]), "lon": float(e["lon"]), "hdg": float(e["hdg"]) % 360.0, "side": e["side"],
                    "s": max(0, min(SCORE_MAX, int(e["s"]))), "q": int(e.get("q", 0))})
  except Exception:
    return []
  return out[-MAX_ENTRIES:]


def find(entries, lat, lon, hdg, side, radius, dist=None):
  """가장 가까운 저장 교차로. dist: 내비가 말한 회전까지 남은 거리(있으면 저장 지점까지 거리와 맞아야 함)."""
  if not ExitMemory._gps_ok(lat, lon):
    return None
  best, best_d = None, radius
  for e in entries:
    if e["side"] != side or _hdg_diff(e["hdg"], hdg) > HDG_TOL:
      continue
    d = _dist_m(lat, lon, e["lat"], e["lon"])
    if d <= best_d and (dist is None or abs(d - max(0.0, dist)) <= DIST_MATCH_M):
      best, best_d = e, d
  return best


def turn_speed_kph(entries, lat, lon, hdg, side, dist):
  """기억한 교차로면 진입 속도 상한(km/h), 아니면 None."""
  e = find(entries, lat, lon, hdg, side, SPEED_NEAR_M, dist)
  return SPEED_KPH.get(level(e)) if e is not None else None


class TurnMemory:
  def __init__(self, data=""):
    self.entries = load(data)
    self.state = ""
    self.hdg = None          # 마지막으로 똑바로 가던 때의 진행 방향
    self.side_t = {"L": 99.0, "R": 99.0}   # 그쪽 회전 안내를 마지막으로 본 뒤 지난 시간
    self._reset()
    self.early = 0.0         # 지금 핸들을 일찍 감을 시간(초)
    self.early_side = ""

  def _reset(self):
    self.turn = None

  def dumps(self):
    return json.dumps([{**e, "lat": round(e["lat"], 6), "lon": round(e["lon"], 6), "hdg": round(e["hdg"], 1)} for e in self.entries],
                      separators=(",", ":"))

  def update(self, dt, lat, lon, hdg, v_ego, angle, pressed, torque, active, nav_side, dist):
    """매 주기. angle·torque: 왼쪽 +. nav_side: 지금 회전 안내 쪽('L'·'R'·''). 새로 배웠으면 True."""
    for s in self.side_t:
      self.side_t[s] = 0.0 if nav_side == s else min(99.0, self.side_t[s] + dt)
    if abs(angle) < 15.0 and v_ego > 1.0:
      self.hdg = hdg
    learned = self._learn(dt, lat, lon, v_ego, angle, pressed, torque, active)
    # 일찍 감기: 회전 지점 앞 60m부터, 회전이 절반쯤(핸들 200도) 갈 때까지
    self.early, self.early_side = 0.0, ""
    if nav_side and self.hdg is not None and -15.0 < dist < STEER_NEAR_M and abs(angle) < 200.0:
      e = find(self.entries, lat, lon, self.hdg, nav_side, STEER_NEAR_M)
      if e is not None and level(e) > 0:
        self.early, self.early_side = EARLY_S[level(e)], nav_side
        self.state = f"ON:{level(e)}"
    if not self.early and self.state.startswith("ON"):
      self.state = ""
    return learned

  def _learn(self, dt, lat, lon, v_ego, angle, pressed, torque, active):
    t = self.turn
    if t is None:
      side = "L" if angle > TURN_ON else "R" if angle < -TURN_ON else ""
      # 회전 안내가 5초 안에 있었고, 똑바로 가던 방향을 알고, 움직이는 중일 때만
      if side and self.side_t[side] < 5.0 and self.hdg is not None and v_ego > 1.0 and ExitMemory._gps_ok(lat, lon):
        self.turn = {"side": side, "lat": lat, "lon": lon, "hdg": self.hdg, "t": 0.0, "on": 0.0, "toward": 0.0, "against": 0.0, "max": 0.0}
      return False
    sg = 1.0 if t["side"] == "L" else -1.0
    a = angle * sg
    t["t"] += dt
    t["max"] = max(t["max"], a)
    if active:
      t["on"] += dt
      if pressed:
        t["toward" if torque * sg > 0 else "against"] += dt
    if t["t"] > 40.0:           # 신호 대기 등으로 너무 길면 버림
      self._reset()
      return False
    if a > TURN_OFF:
      return False
    self._reset()
    if t["max"] < TURN_MIN or t["on"] < 0.8 * t["t"]:
      return False              # 덜 꺾은 커브이거나 진욱님이 직접 돈 회전
    help_, over = t["toward"], t["against"]
    delta = 1 if help_ >= HELP_S and help_ >= 1.5 * over else -2 if over >= HELP_S and over >= 1.5 * help_ else \
        -1 if help_ < CLEAN_S and over < CLEAN_S else 0
    return self._store(t, delta)

  def _store(self, t, delta):
    e = find(self.entries, t["lat"], t["lon"], t["hdg"], t["side"], SAME_M)
    self.state = f"LEARN:{delta:+d}"
    if e is None:
      if delta <= 0:
        return False            # 문제 없던 교차로는 저장하지 않음
      e = {"lat": t["lat"], "lon": t["lon"], "hdg": t["hdg"], "side": t["side"], "s": 0, "q": 0}
      self.entries.append(e)
    e["q"] = 1 + max(x["q"] for x in self.entries)      # 최근에 간 순서
    e["s"] = max(0, min(SCORE_MAX, e["s"] + delta))
    if e["s"] == 0:
      self.entries.remove(e)
    if len(self.entries) > MAX_ENTRIES:
      self.entries.remove(min(self.entries, key=lambda x: x["q"]))
    return True
