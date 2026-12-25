"""K9 교차로 기억(12-23 진욱님, 외부 의존성 없음).

경로 좌·우회전에서 진욱님이 핸들을 거들어 준 교차로를 저장해 두고, 같은 교차로에서 두 번 거들었으면
다음부터 그 교차로에서만 조금 더 천천히 들어가고(속도 제어가 켜져 있을 때) 핸들을 조금 일찍 감는다.

- 점수: 회전 쪽으로 거들면 +1(최대 4), 손 없이 잘 돌면 -1, 반대로 밀면(너무 깎음) -2. 2점부터 1단계, 3점부터 2단계.
  고친 뒤 잘 돌면 점수가 내려가 원래대로 돌아가므로 과하게 굳지 않는다.
- 미리 감기(12-24 진욱님, 모드 3): 처음 가는 교차로에서도 경로 회전이면 0.05초만 일찍 감는다. 어느 교차로든 일찍 감는 중에
  모델이 그린 길보다 더 돌기 시작하면(OVER) 그 회전에서는 바로 멈추고, 다음에는 한 단계 덜 감는다. 점수 -1 아래면 일찍 감지 않음.
  근거: 로그 속 자동조향 회전 9번의 들어가는 동안 '지금 도는 정도 - 모델 길'은 가운데 -0.004, 99% 0.010. 0.012를 넘어 이어진 적 없음.
  값은 가상 회전 274가지(반경 8~18m, 시속 9~18, 차 반응 0.75~1.25배)로 고름: 안쪽으로 가장 많이 붙은 것이 0.05초 0.60m,
  0.1초 1.13m, 0.15초 1.34m. 안 하면 1.10m.
- 저장: 교차로마다 숫자 몇 개, 최대 100곳. 넘으면 가장 오래 안 간 곳부터 지움. 파일은 새로 배웠을 때만 한 번 씀.
- 근거(로그): 자동조향으로 돈 안내 회전에서 회전 쪽으로 1~5초 거든 교차로가 반복됨. 앞을 0.15~0.3초 더 보면 0~0.4초 일찍 감김."""
import json

from openpilot.selfdrive.carrot.k9_exit_memory import ExitMemory, _dist_m, _hdg_diff

MAX_ENTRIES = 100
SAME_M = 45.0            # 이 거리 안·같은 방향이면 같은 교차로(회전 지점끼리)
HDG_TOL = 35.0
SPEED_NEAR_M, STEER_NEAR_M = 160.0, 60.0
DIST_MATCH_M = 45.0      # 저장 지점까지 거리와 내비 남은 거리 차이
SCORE_MIN, SCORE_MAX = -2, 4
OVER_IDX = 7
OVER_T = 10.0 * (OVER_IDX / 32) ** 2      # 모델 시간축 7번째 = 0.48초
SPEED_KPH = {1: 13.0, 2: 11.0}     # 회전 진입 속도 상한(원래 15)
EARLY_S = {1: 0.10, 2: 0.20}       # 핸들을 감을 때 이만큼 더 앞을 봄
EARLY_BASE_S = 0.05      # 모드 3: 기억이 없는 교차로
OVER_K = {0: 0.012, 1: 0.012, 2: 0.016}   # 모델 길보다 이만큼(1/m) 더 돌면 과하게 감긴 것. 2단계는 원래 더 앞서므로 조금 여유
OVER_S = 0.15            # 이만큼 이어지면 일찍 감기를 멈춤
TURN_ON, TURN_OFF, TURN_MIN = 45.0, 25.0, 80.0   # 핸들 각도(도): 회전 시작·끝, 이보다 덜 꺾은 것은 배우지 않음
HELP_S = 1.0             # 거든 시간이 이만큼 넘어야 '거듦'
CLEAN_S = 0.4            # 손 힘이 이만큼 아래면 '손 없이 잘 돎'
# K9(12-25 진욱님 "우회전 너무 많이 감아", "좌회전 너무 많이 감겼어"; 로그 00000203 1514~1520초·00000207 4260초):
# 조향 목표는 모델이 그린 길 그대로였고 그 길이 회전 끝에서 6~9도 더 돌게 그려짐 → 진욱님이 반대로 밀어 풂.
# 반대로 민 교차로를 '크게 돌 곳'으로 기억해 다음부터 그 회전에서 꺾는 양을 조금 줄임.
PUSH_S = 0.4             # 회전 반대쪽으로 이만큼 밀면 '너무 감김'
WIDE_GAIN = {1: 0.90, 2: 0.85}     # 크게 돌기 1·2단계에서 꺾는 양
WIDE_MAX = 2


def wide_level(e):
  """크게 돌기 단계(0~2). 예전 기록(w 없음)은 '반대로 밀어 -2점'이면 1단계로 봄."""
  if e is None:
    return 0
  return int(min(WIDE_MAX, max(0, e.get("w", 1 if e.get("s", 0) <= -2 else 0))))


def level(e):
  """-1 일찍 감지 않음, 0 보통, 1·2 더 일찍."""
  return -1 if e["s"] < 0 else 0 if e["s"] < 2 else 1 if e["s"] < 3 else 2


def over_curvature(orient_z, orient_rate_z, v_ego, side):
  """회전 쪽으로 지금 도는 정도가 모델이 그린 길보다 얼마나 큰가(1/m, 더 돌면 +). 모델 부호는 오른쪽이 +."""
  if v_ego < 1.0 or side not in ("L", "R") or len(orient_z) <= OVER_IDX or not len(orient_rate_z):
    return 0.0
  over = 2.0 * (float(orient_rate_z[0]) - float(orient_z[OVER_IDX]) / OVER_T) / v_ego * (1.0 if side == "R" else -1.0)
  return over if abs(over) < 1.0 else 0.0


def load(data):
  out = []
  try:
    for e in json.loads(data) if data else []:
      if e.get("side") in ("L", "R"):
        out.append({"lat": float(e["lat"]), "lon": float(e["lon"]), "hdg": float(e["hdg"]) % 360.0, "side": e["side"],
                    "s": max(SCORE_MIN, min(SCORE_MAX, int(e["s"]))), "q": int(e.get("q", 0)),
                    **({"w": max(0, min(2, int(e["w"])))} if "w" in e else {})})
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
    self.gain = 1.0          # 지금 회전에서 꺾는 양(1.0 = 그대로, 줄이기만 함)
    self.early_side = ""
    self.cut = False         # 이번 회전에서 과하게 감겨 일찍 감기를 멈춤
    self.over_t = 0.0
    self.peak = 0.0          # 이번 회전에서 가장 많이 감은 각도
    self.zone = ("", 0.0)    # 지금 다루는 안내 쪽, 가장 가까웠던 거리
    self.gone_t = 0.0        # 안내가 끊긴 시간
    self.last_a = 0.0
    self.used_t = {"L": 99.0, "R": 99.0}   # 회전 시작(45도) 전에 그쪽으로 일찍 감은 뒤, 과해서 멈춘 뒤 지난 시간
    self.cut_t = {"L": 99.0, "R": 99.0}

  def _reset(self):
    self.turn = None

  def _mark(self, what, side):
    """지금 도는 회전에 적고, 아직 회전 시작 전이면 곧 시작할 회전에 넘겨줌(연속 회전에서 앞 회전 것이 섞이지 않게)."""
    if self.turn is not None and self.turn["side"] == side:
      self.turn[what] = True
    else:
      (self.used_t if what == "used" else self.cut_t)[side] = 0.0

  def _new_zone(self, side, dist):
    self.zone = (side, dist)
    self.cut, self.over_t, self.peak, self.last_a = False, 0.0, 0.0, 0.0

  def dumps(self):
    return json.dumps([{**e, "lat": round(e["lat"], 6), "lon": round(e["lon"], 6), "hdg": round(e["hdg"], 1)} for e in self.entries],
                      separators=(",", ":"))

  def update(self, dt, lat, lon, hdg, v_ego, angle, pressed, torque, active, nav_side, dist,
             over=0.0, base=False, applied=True):
    """매 주기. angle·torque: 왼쪽 +. nav_side: 지금 회전 안내 쪽('L'·'R'·''). over: over_curvature 값.
    base: 기억 없는 교차로에서도 조금 일찍 감기(모드 3). applied: 실제로 조향에 쓰는 모드인가(2 이상). 새로 배웠으면 True."""
    for s in self.side_t:
      self.side_t[s] = 0.0 if nav_side == s else min(99.0, self.side_t[s] + dt)
      self.used_t[s] = min(99.0, self.used_t[s] + dt)
      self.cut_t[s] = min(99.0, self.cut_t[s] + dt)
    if abs(angle) < 15.0 and v_ego > 1.0:
      self.hdg = hdg
    learned = self._learn(dt, lat, lon, v_ego, angle, pressed, torque, active)
    # 크게 돌기: 회전 중(핸들 45도 넘은 뒤 ~ 25도 아래로 풀릴 때까지)에만
    t = self.turn
    self.gain = 1.0
    if t is not None and applied:
      # 교차검증(12-25): '미는 그 회전에서 바로 줄이기'는 뺌 — 밀었다가 다시 회전 쪽으로 거든 회전(로그 00000203 866초)에서 덜 꺾게 됨
      self.gain = WIDE_GAIN.get(t.get("wl", 0), 1.0)
    # 일찍 감기: 회전 지점 앞 60m부터, 회전이 절반쯤(핸들 200도) 갈 때까지
    self.early, self.early_side = 0.0, ""
    if nav_side and self.hdg is not None and -15.0 < dist < STEER_NEAR_M:
      self.gone_t = 0.0
      if self.zone[0] != nav_side or dist > self.zone[1] + 10.0:
        self._new_zone(nav_side, dist)      # 다음 회전으로 넘어감(60m 안에서 바로 이어지는 연속 회전)
      self.zone = (nav_side, min(self.zone[1], dist))
      e = find(self.entries, lat, lon, self.hdg, nav_side, STEER_NEAR_M)
      lv = level(e) if e is not None else 0
      early = EARLY_S.get(lv, EARLY_BASE_S if base and lv == 0 and ExitMemory._gps_ok(lat, lon) else 0.0)
      if early > 0.0 and abs(angle) < 200.0:
        # 회전 쪽으로 감는 중에(푸는 중이나 진욱님이 그쪽으로 거드는 중은 빼고) 모델 길보다 더 돌면 이번 회전에서는 그만둠
        sg = 1.0 if nav_side == "L" else -1.0
        a = angle * sg
        if a < 10.0 and self.peak > 30.0:      # 감았다가 거의 폈으면(비켜 가기 등) 처음부터 다시 봄
          self._new_zone(nav_side, dist)
        self.peak = max(self.peak, a)
        winding = applied and active and a > max(10.0, self.peak - 3.0) and a >= self.last_a - 0.2 and not (pressed and torque * sg > 0)
        self.last_a = a
        self.over_t = self.over_t + dt if winding and over > OVER_K[lv] else 0.0
        if self.over_t >= OVER_S:
          self.cut = True
        if applied and active and not self.cut:
          self._mark("used", nav_side)
        elif active and self.over_t >= OVER_S:
          self._mark("cut", nav_side)
        if not self.cut:
          self.early, self.early_side = early, nav_side
          if not self.state.startswith("LEARN"):
            self.state = f"ON:{lv}"
        elif not self.state.startswith("LEARN"):
          self.state = "CUT"
    else:
      self.gone_t += dt
      if self.gone_t > 0.5:      # 안내가 잠깐 끊긴 것은 같은 회전으로 봄
        self.zone = ("", 0.0)
        self.cut, self.over_t, self.peak, self.last_a = False, 0.0, 0.0, 0.0
      if self.state == "CUT":
        self.state = ""
    if not self.early and self.state.startswith("ON"):
      self.state = ""
    return learned

  def _learn(self, dt, lat, lon, v_ego, angle, pressed, torque, active):
    t = self.turn
    if t is None:
      side = "L" if angle > TURN_ON else "R" if angle < -TURN_ON else ""
      # 회전 안내가 5초 안에 있었고, 똑바로 가던 방향을 알고, 움직이는 중일 때만
      if side and self.side_t[side] < 5.0 and self.hdg is not None and v_ego > 1.0 and ExitMemory._gps_ok(lat, lon):
        self.turn = {"side": side, "lat": lat, "lon": lon, "hdg": self.hdg, "t": 0.0, "on": 0.0, "toward": 0.0, "against": 0.0, "max": 0.0,
                     "used": self.used_t[side] < 5.0, "cut": self.cut_t[side] < 5.0 or (self.cut and self.zone[0] == side),
                     "wl": wide_level(find(self.entries, lat, lon, self.hdg, side, SAME_M))}
        self.used_t[side] = self.cut_t[side] = 99.0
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
    if t["cut"] and delta > 0:
      delta = 0                 # 과하게 감겨 멈췄지만 거들기도 한 회전: 그대로
    elif t["cut"]:
      # 과하게 감겨 멈춘 회전: 다음엔 꼭 한 단계 덜 감음(3·4점 → 2, 2점 → 0, 0·1점 → -1)
      e = find(self.entries, t["lat"], t["lon"], t["hdg"], t["side"], SAME_M)
      s = e["s"] if e is not None else 0
      delta = min(delta, (2 if s >= 3 else 0 if s == 2 else -1) - s if s >= 0 else -1)
    # 크게 돌기 점수: 반대로 밀었으면 +1, 줄여 준 회전에서 회전 쪽으로 거들었으면(이번엔 모자람) -1
    wd = 1 if over >= PUSH_S and over >= 1.5 * help_ else -1 if t.get("wl", 0) > 0 and help_ >= HELP_S and help_ >= 1.5 * over else 0
    return self._store(t, delta, wd)

  def _store(self, t, delta, wd=0):
    e = find(self.entries, t["lat"], t["lon"], t["hdg"], t["side"], SAME_M)
    self.state = f"LEARN:{delta:+d}" + (f":W{wd:+d}" if wd else "")
    too_much = t["cut"] or (delta == -2 and t["used"])
    if e is None:
      if delta == 0 or (delta < 0 and not too_much):
        if wd <= 0:
          return False            # 문제 없던 교차로는 저장하지 않음
        delta = 0                 # 크게 돌기만 새로 저장
      e = {"lat": t["lat"], "lon": t["lon"], "hdg": t["hdg"], "side": t["side"], "s": 0, "q": 0}
      self.entries.append(e)
    e["q"] = 1 + max(x["q"] for x in self.entries)      # 최근에 간 순서
    # 교차검증: 예전 기록(w 없음, 1단계로 봄)은 한 번 더 밀어도 1단계부터 시작
    e["w"] = int(min(WIDE_MAX, max(0, wide_level(e) + (wd if "w" in e or wd < 0 else 0)))) if wide_level(e) > 0 and "w" not in e \
        else int(min(WIDE_MAX, max(0, wide_level(e) + wd)))
    # 0점 아래로는 '일찍 감아서 과했을 때'만 내려감. 이미 0점 아래면 손 없이 잘 돌아도 그대로 두고, 거들면 올라감
    if e["s"] < 0 and delta < 0 and not too_much:
      delta = 0
    e["s"] = max(SCORE_MIN if too_much or e["s"] < 0 else 0, min(SCORE_MAX, e["s"] + delta))
    if e["s"] == 0 and e["w"] == 0:
      self.entries.remove(e)
    if len(self.entries) > MAX_ENTRIES:
      self.entries.remove(min(self.entries, key=lambda x: x["q"]))
    return True
