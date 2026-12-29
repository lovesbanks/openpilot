"""K9 길 기억(12-23 진욱님, 외부 의존성 없음): 커브 속도 · 정지선 · 터널 · 톨게이트 · 방지턱.

진욱님이 직접 지나간 곳을 GPS로 저장해 두고 다음에 같은 곳에 오기 전에 미리 준비한다. 속도 쪽은 '더 줄이기'만 하고 올리지 않는다.
- 커브(C): 반경 400m 안쪽 커브를 진욱님이 속도를 정해(악셀·브레이크·크루즈 꺼짐) 돌면 그 속도를 저장. 다음부터 그 커브 앞에서 그 속도까지 미리 줄임.
  앞차에 막혀 느렸던 통과와 교차로 회전은 배우지 않음.
  발로 가르치기(12-27): 커브 안에서 페달을 0.5초 넘게 밟으면 예전 값과 섞지 않고 그 통과대로 바로 고침(올리는 것은 한 번에 시속 10까지).
  브레이크로 줄이다 악셀을 밟고 나가면 '줄인 속도 · 올리기 시작한 자리 · 나갈 때 속도'를 함께 저장해, 그 속도까지 줄였다가 그 자리부터 올려서 나감.
  악셀을 밟은 커브는 카메라 커브 감속의 옆 힘 한도도 그때 옆 힘까지 올림(lift). 제한속도·크루즈 설정·앞차·다른 감속은 그대로 이김. 비 오는 날은 안 올림.
  커브까지 온 길 위의 점(300m쯤 앞)을 같이 저장하고, 그 점을 15m 안으로 지날 때만 달린 거리로 커브를 셈(나란한 옆 길에서 줄지 않게).
  고속도로에서는 본선 커브(제한 80 이상이고 앞뒤 2km에 분기 없음)와 램프 커브(그 분기의 왼쪽·오른쪽)를 나누고, 어느 쪽인지 모르면 배우지 않음.
  램프는 티맵이 같은 쪽 분기로 가라고 할 때만 씀. 커브 자리에 왔는데 길이 굽지 않으면 바로 풂.
- 길 굽음(R, 12-29): 크루즈로 지나간 커브도 굽은 정도를 외워, 다음에 카메라가 멀리서 놓치는 커브 앞에서 미리 부드럽게 줄임.
  속도를 가르친 커브(C)가 있으면 그것만 씀. 더 줄이기만 하고, 감속은 약하게(0.6m/s²) 하고, 가까이 가서 카메라가 곧은 길로 보면 바로 풂.
- 정지선(S): 빨간불에 맨 앞으로 선 자리. 다음에 200m 앞부터 초록불이 아니면 더 빨라지지 않고, 카메라가 빨간불을 보면 바로 그 자리에 맞춰 줄이기 시작.
  불 색을 모르는데 세우지는 않음. 마지막에 멈추는 것은 원래 기능이 함.
- 터널(T): 티맵의 터널 안내와 '가상 위치'(터널 안에서 GPS가 끊기면 티맵이 켜는 표시)로 시작·길이를 저장. 터널 안과 100m 앞에서는 자동 추월·미리 옮기기를 하지 않음.
- 톨게이트(G): 진욱님이 지나간 속도를 저장(시속 30~80). 다음에 그 속도까지 미리 줄임.
- 방지턱(B, 12-24): 티맵이 알려 준 방지턱을 넘을 때 차가 앞뒤로 흔들린 정도를 재서, 많이 흔들린 곳은 다음에 그만큼 더 줄임(시속 20까지). 로그 29번에서 같은 속도라도 흔들림이 0.03~0.33으로 열 배 달랐음.
  가볍게 넘은 곳은 조금씩 풀어 줌. 설정한 방지턱 속도보다 빨라지지는 않음.
- 예습(12-27, k9_road_seed): 길 기억이 생기기 전에 직접 지나갔거나 차 기억이 비워져 없어진 커브·정지선·터널. 차가 배운 것과 따로 두고 저장하지 않으며, 차가 같은 곳을 배우면 그때부터 차 값만 씀.
저장: 곳마다 숫자 몇 개, 종류마다 한도가 있고 넘으면 가장 오래 안 간 곳부터 지움(커브·정지선은 크루즈로 지나기만 해도 '간 것'으로 셈). 가까운 곳 찾기는 1초에 한 번, 저장은 20초에 한 번까지."""
import json
import math

from openpilot.selfdrive.carrot.k9_road_seed import SEED

LIMITS = {"C": 300, "S": 200, "T": 200, "G": 60, "B": 200, "R": 600}
SEED_SAME_M = {"C": 60.0, "S": 40.0, "T": 150.0, "R": 60.0}        # 차가 배운 곳이 이 안에 있으면 예습은 쓰지 않음(커브는 커브 시작점끼리)
KPH = 1 / 3.6
CURVE_ON, CURVE_OFF = 1 / 400, 1 / 500
CURVE_MIN_S, CURVE_MIN_LAT = 2.0, 1.0      # 이보다 짧거나 옆 힘이 작은(완만한) 커브는 저장하지 않음
CURVE_AHEAD_M, DECEL = 300.0, 0.8         # 커브 앞 이만큼에서 시작
OFF_PATH_M, FORK_MATCH_M = 45.0, 150.0      # GPS가 늦게 따라오는 만큼(로그 30m) 여유
ANCHOR_M = 15.0                            # 저장한 점을 이 거리 안으로 지나야 같은 길
SIDE_M = 15.0                              # 정지선·터널이 내 진행 방향에서 옆으로 벗어난 한도
STOP_AHEAD_M, STOP_DECEL, STOP_MARGIN_M = 200.0, 1.0, 8.0
TUNNEL_BEFORE_M, TUNNEL_AFTER_M, TUNNEL_VG_HOLD = 100.0, 30.0, 3.5
FORK_NEAR_M = 1200.0                       # 분기를 지난 뒤 이 거리 안에서 시작한 커브는 '램프 커브'
NONE = 250.0
# 발로 가르치기
TEACH_S, TEACH_UP, TEACH_LAT = 0.5, 10.0, 0.5      # 페달을 이만큼(초) 밟으면 가르친 것 / 한 번에 올리는 한도(km/h) / 브레이크로 가르칠 때 최소 옆 힘
UP_MIN, OUT_ACCEL = 3.0, 0.8                       # 나갈 때 이만큼(km/h) 넘게 빨라졌을 때만 '올려서 나감' / 올리는 빠르기(m/s²)
LIFT_K, LIFT_MAX, LIFT_MIN = 0.85, 2.15, 1.2       # 모델 곡률은 실제보다 15% 작음 / 상한은 k9_curve_learn과 같은 2.15(실제 약 2.5m/s²)
# 길 굽음(R, 12-29). 굽은 정도는 옆 힘 SHAPE_LAT이 되는 속도로 바꿔 저장. 카메라 커브 감속(모델 옆 힘 1.58, 실제 약 1.8)보다 조금 넉넉함
SHAPE_LAT, SHAPE_KPH = 2.0, (30.0, 100.0)            # 옆 힘 / 저장하는 속도 범위(이보다 빠르게 돌 수 있는 완만한 커브는 저장 안 함)
SHAPE_DECEL, SHAPE_DROP = 0.6, 1.0                   # 미리 줄이는 세기 / 상한이 내려가는 빠르기 한도(m/s²)
SHAPE_CUT = 12.0                                     # 실제로 굽기 전에는 다가가는 동안의 가장 빠른 속도에서 시속 이만큼까지만 줄임(잘못 외운 곳의 헛감속 막기)
SHAPE_CITY_KPH, SHAPE_TURN_RAD, SHAPE_TURN_M = 40.0, 1.2, 100.0      # 램프가 아닌데 이보다 느린 커브, 또는 짧은 거리에서 이만큼(70도) 넘게 꺾은 것은 교차로 회전으로 봄
SHAPE_DIFF, SHAPE_CAM_K = 0.20, 1 / 900              # 지난번과 이만큼 넘게 다르면 처음부터 다시 셈 / 카메라가 이보다 곧게 보면 곧은 길
# 방지턱. 흔들림 = 앞뒤로 숙이는 속도(rad/s)의 최대. 진욱님이 직접 넘은 방지턱은 시속 28~31에서 0.19~0.27
BUMP_OK, BUMP_LEARN, BUMP_SOFT = 0.20, 0.25, 0.12
BUMP_V, BUMP_KEEP = (20.0, 50.0), 40.0       # 배울 때 속도 범위(km/h), 풀려서 이 속도에 이르면 지움
BUMP_BEFORE_S, BUMP_AFTER_S, BUMP_PAIR_S = 4.0, 1.5, 3.0      # 로그: 흔들림이 지나감 추정보다 보통 0.7초, 길게는 2.5초 먼저 옴
BUMP_DECEL, BUMP_DROP, BUMP_LATE_M = 0.6, 1.0, 12.0            # 상한은 1.0m/s²보다 빨리 내리지 않고, 12m 안에서 처음 알면 그냥 둠


def dist_m(lat1, lon1, lat2, lon2):
  dy = (lat2 - lat1) * 111320.0
  dx = (lon2 - lon1) * 111320.0 * math.cos(math.radians((lat1 + lat2) * 0.5))
  return math.hypot(dx, dy)


def bearing_deg(lat1, lon1, lat2, lon2):
  dx = (lon2 - lon1) * math.cos(math.radians((lat1 + lat2) * 0.5))
  return math.degrees(math.atan2(dx, lat2 - lat1)) % 360.0


def hdg_diff(a, b):
  return abs((a - b + 180.0) % 360.0 - 180.0)


def gps_ok(lat, lon):
  return math.isfinite(lat) and math.isfinite(lon) and abs(lat) > 1.0 and abs(lon) > 1.0


def approach_kph(v_target, dist, decel):
  """dist 앞에서 v_target(m/s)이 되도록 지금 낼 수 있는 속도(km/h)."""
  return math.sqrt(v_target * v_target + 2.0 * decel * max(0.0, dist)) * 3.6


class RoadMemory:
  def __init__(self, data="", seed=SEED):
    self.seed = {k: [list(e) + ([-1.0, 0.0, 0.0] if k == "C" and len(e) == 11 else [-1.0, 0.0, 0.0, 1, 0] if k == "R" and len(e) == 11 else []) for e in seed.get(k, [])] for k in SEED_SAME_M}      # 예습(저장하지 않음)
    self.p = {k: [] for k in LIMITS}        # 한 곳 = [위도, 경도, 방향, 값, 순서, 표시, 거리]. C는 위치가 '앞쪽 점', 거리가 커브까지, 표시 0 일반 1 고속도로 본선 3 왼쪽·4 오른쪽 램프.
                                            # C는 뒤에 커브 시작 위도, 경도, 분기점에서 커브까지 거리(램프만), 커브 길이 넷이 더 붙고,
                                            # R은 C와 같은 모양에 [같은 값으로 지난 횟수, 0]이 더 붙음. C는
                                            # 그 뒤에 가르친 것 셋: 올리기 시작한 자리(커브 시작부터 m, -1 없음), 나갈 때 속도(km/h, 0 없음), 카메라 옆 힘 한도(m/s², 0 없음, 부호는 굽은 쪽)
    self.q = 0
    self.dirty = False
    self.save_t = 0.0
    self.near = {k: [] for k in LIMITS}
    self.near_c = []                        # 가까운 C(커브 시작 기준). 여기 있으면 R은 쓰지 않음
    self.near_t = 1e9
    self.state = ""                         # 로그용
    self.learned = ""
    self.learned_t = 0.0
    self.tunnel = False
    self.pos = None                         # 마지막으로 믿은 위치
    self.curve = None                       # 배우는 중인 커브
    self.r_cap, self.r_last = NONE, None    # 길 굽음 상한(이번 주기, 지난 주기)
    self.r_top, self.r_free = 0.0, 0.0      # 굽은 것을 보기 전까지 가장 빨랐던 속도(잇따른 R이 함께 씀), R 없이 지난 시간
    self.caps = []                          # 다가가는 중·지나는 중인 커브들 [곳, 남은 거리, 굽은 것을 봤나, 풀린 시간]
    self.trail = []                         # 최근에 지나온 점 [달린 거리, 위도, 경도, 방향], 20m마다
    self.odo = 0.0
    self.lift = []                          # 카메라 커브 감속을 올려도 되는 구간 [(지금부터 m, 끝 m, 옆 힘 한도(부호는 굽은 쪽))]
    self.lost_t = 0.0                       # 위치가 끊긴 시간
    self.skip = {}                          # 방금 지난 곳은 잠시 다시 쓰지 않음
    self.fork_m = 1e9                       # 분기를 지난 뒤 달린 거리
    self.fork_last = None
    self.fork_side = 0
    self.stop_t = 0.0
    self.stop_red_t = 99.0
    self.stop_v_t = 99.0                    # 시속 20 넘게 달린 뒤 지난 시간
    self.stop_done = False
    self.hold = None                        # 초록불이 아닐 때 붙잡은 속도 (곳, 속도, 지난 시간)
    self.vg_t = 99.0
    self.tun = None                         # 배우는 중인 터널 (위도, 경도, 방향, 달린 거리)
    self.tun_mem = None                     # 기억으로 막는 중 (남은 거리)
    self.toll = None                        # 톨게이트까지 남은 거리(추정)
    self.toll_age = 0.0
    self.bump = None                        # 방지턱까지 남은 거리(추정)
    self.bump_raw, self.bump_age = -1.0, 0.0
    self.shake = []                         # 최근 흔들림 [(지난 시간, 크기)]
    self.bump_wait = []                     # 막 넘은 방지턱 [지난 시간, 위도, 경도, 방향, 속도]
    self.bump_times = []                    # 최근에 넘은 시각(붙은 방지턱 가리기)
    self.bump_cap = None                    # 지금 내고 있는 상한(뚝 떨어지지 않게)
    self.clock = 0.0
    self._load(data)

  # ---- 저장 ----
  def _load(self, data):
    try:
      raw = json.loads(data) if data else {}
    except Exception:
      return
    if not isinstance(raw, dict):
      return
    for k, n in LIMITS.items():
      for e in raw.get(k, []) if isinstance(raw.get(k, []), list) else []:
        try:
          v = [float(e[0]), float(e[1]), float(e[2]) % 360.0, float(e[3]), int(e[4]), int(e[5]), float(e[6])] + ([float(e[7]), float(e[8]), float(e[9]), float(e[10])] + ([float(q) for q in e[11:14]] if len(e) >= 14 else [-1.0, 0.0, 0.0]) if k == "C" else [])
          if k == "R":
            v += [float(q) for q in e[7:11]] + [-1.0, 0.0, 0.0, int(e[11]), 0]
            if not SHAPE_KPH[0] <= v[3] <= SHAPE_KPH[1] or not (-400.0 <= v[9] <= 5000.0 and 0.0 <= v[10] <= 1500.0) or v[14] < 1:
              continue
          if gps_ok(v[0], v[1]) and all(math.isfinite(x) for x in v) and 0.0 <= v[3] <= 20000.0 and 0.0 <= v[6] <= 400.0:
            if k == "C":
              v[10], v[11] = min(1500.0, max(0.0, v[10])), min(1500.0, max(-1.0, v[11]))
              v[12], v[13] = min(150.0, max(0.0, v[12])), min(LIFT_MAX, max(-LIFT_MAX, v[13]))
            self.p[k].append(v)
            self.q = max(self.q, v[4])
        except Exception:
          continue
      self.p[k] = sorted(self.p[k], key=lambda x: x[4])[-n:]

  def dumps(self):
    return json.dumps({k: [[round(e[0], 5), round(e[1], 5), round(e[2]), round(e[3], 1), e[4], e[5], round(e[6])] + ([round(e[7], 5), round(e[8], 5), round(e[9]), round(e[10]), round(e[11]), round(e[12], 1), round(e[13], 2)] if k == "C" else [round(e[7], 5), round(e[8], 5), round(e[9]), round(e[10]), e[14]] if k == "R" else []) for e in v]
                       for k, v in self.p.items()}, separators=(",", ":"))

  def _store(self, kind, lat, lon, hdg, val, flag, same_m, note, ahead=0.0, extra=(), teach=False, no_lower=False):
    """teach: 페달로 가르친 통과(섞지 않음). no_lower: 크루즈 중 악셀만 밟은 통과라 예전 값보다 낮추지 않음."""
    best, bd = None, same_m
    for e in self.p[kind]:
      if e[5] == flag and abs(e[6] - ahead) < 60.0 and (not extra or dist_m(extra[0], extra[1], e[7], e[8]) < 60.0) and hdg_diff(e[2], hdg) < 40.0:
        d = dist_m(lat, lon, e[0], e[1])
        if d < bd:
          best, bd = e, d
    self.q += 1
    if teach and kind == "C":               # 앞쪽 점이 달라 두 줄로 저장된 같은 커브도 함께 고침(낮은 쪽이 이기지 않게)
      twins = [e for e in self.p["C"] if e[5] == flag and hdg_diff(e[2], hdg) < 60.0 and dist_m(extra[0], extra[1], e[7], e[8]) < 60.0]
      same_seed = [e for e in self.seed.get("C", []) if e[5] == flag and hdg_diff(e[2], hdg) < 60.0 and dist_m(extra[0], extra[1], e[7], e[8]) < 60.0]
      old = min((e[3] for e in (twins or same_seed)), default=None)
      if old is not None:
        val = min(val, old + TEACH_UP)
        if no_lower and val < old:
          val = old
          extra = (*extra[:4], extra[4] if extra[5] > old else -1.0, extra[5] if extra[5] > old else 0.0, extra[6])
      for e in twins:
        e[3], e[11:] = val, list(extra[4:])
        self.skip[id(e)] = 30.0
    if best is None:
      self.p[kind].append([lat, lon, hdg % 360.0, val, self.q, flag, ahead, *extra])
      if len(self.p[kind]) > LIMITS[kind]:
        self.p[kind].remove(min(self.p[kind], key=lambda x: x[4]))
    else:
      best[3] = val if teach else 0.5 * best[3] + 0.5 * val
      best[7:] = extra if teach or len(best) < 14 else [*extra[:4], *best[11:]]     # 페달 없이 지난 통과는 가르친 것을 지우지 않음
      best[4] = self.q
    if kind == "C":
      self.skip[id(best if best is not None else self.p[kind][-1])] = 30.0   # 방금 지난 커브로 바로 다시 줄이지 않게
    self.dirty = True
    self.near_t = 1e9
    self.learned, self.learned_t = note, 2.0

  def _store_shape(self, c, kph):
    """페달을 안 쓰고 지난 커브의 굽은 정도. 같은 커브면 섞고 지난 횟수를 셈."""
    _, lat, lon, hdg = c["at"]
    old = min((e for e in self.p["R"] if e[5] == c["flag"] and hdg_diff(e[2], hdg) < 40.0 and dist_m(c["lat"], c["lon"], e[7], e[8]) < 60.0),
              key=lambda e: dist_m(c["lat"], c["lon"], e[7], e[8]), default=None)
    self.q += 1
    new = [lat, lon, hdg % 360.0, kph, self.q, c["flag"], c["ahead"], c["lat"], c["lon"], min(5000.0, c["fd"]) if c["flag"] >= 3 else 0.0,
           min(1500.0, c["len"]), -1.0, 0.0, 0.0, 1, 0]
    if old is None:
      self.p["R"].append(new)
      if len(self.p["R"]) > LIMITS["R"]:
        self.p["R"].remove(min(self.p["R"], key=lambda e: e[4]))
    else:
      if abs(kph - old[3]) <= SHAPE_DIFF * old[3]:
        new[3], new[14] = 0.5 * (old[3] + kph), min(99, old[14] + 1)
      old[:] = new
      new = old
    self.skip[id(new)] = 30.0
    self.dirty, self.near_t = True, 1e9

  def _use(self, e):
    """기억한 곳을 실제로 지났음: 자주 다니는 길이 새 길에 밀려 지워지지 않게 순서를 새로 함."""
    if e[4] < self.q and any(e is o for k in SEED_SAME_M for o in self.p[k]):
      self.q += 1
      e[4] = self.q
      self.dirty = True

  def _seed_near(self, k, x, r):
    """가까운 예습 가운데 차가 아직 배우지 않은 곳."""
    i = 7 if k in ("C", "R") else 0
    return [e for e in self.seed.get(k, []) if abs(e[0] - x["lat"]) < 0.01 and dist_m(x["lat"], x["lon"], e[0], e[1]) < r and
            not any(abs(o[i] - e[i]) < 0.002 and hdg_diff(o[2], e[2]) < 60.0 and dist_m(o[i], o[i + 1], e[i], e[i + 1]) < SEED_SAME_M[k] for o in self.p[k])]

  def save_due(self):
    """저장할 때가 됐으면 True(20초에 한 번까지)."""
    if self.dirty and self.save_t >= 20.0:
      self.dirty, self.save_t = False, 0.0
      return True
    return False

  # ---- 한 주기 ----
  def update(self, dt, x):
    """x: 값 모음(carrot_serv가 만듦). 돌려주는 값: (속도 상한 km/h, 까닭)."""
    dt = min(0.5, max(0.0, dt))
    self.save_t += dt
    self.near_t += dt
    self.learned_t = max(0.0, self.learned_t - dt)
    for k in list(self.skip):
      self.skip[k] -= dt
      if self.skip[k] <= 0.0:
        del self.skip[k]
    self._fork(dt, x)
    ok = gps_ok(x["lat"], x["lon"])
    self.odo += x["v"] * dt
    t = self.trail
    if ok and t and dist_m(t[-1][1], t[-1][2], x["lat"], x["lon"]) > self.odo - t[-1][0] + 60.0:
      t.clear()                             # 위치가 튐: 지나온 길을 믿지 않음
    if ok and (not t or self.odo - t[-1][0] >= 20.0):
      t.append((self.odo, x["lat"], x["lon"], x["hdg"]))
      del t[:-25]
    self.state = ""
    self.lift = []
    self._tunnel(dt, x, ok)
    self.lost_t = 0.0 if ok else self.lost_t + dt
    if not ok:
      self.curve = self.hold = None
      self.r_cap, self.r_last = NONE, None    # 돌아왔을 때 옛 상한에서 이어 가지 않게
      if self.lost_t > 2.0:
        self.caps = []
      for c in self.caps:                   # 커브 안에서 위치가 잠깐 끊겨도 한도가 뚝 떨어지지 않게 달린 거리로 이어 감
        c[1] -= x["v"] * dt
        self._add_lift(c, x)
      return NONE, ""
    if self.near_t >= 1.0:
      self.near_t = 0.0
      r = {"C": 60.0, "R": 60.0, "S": STOP_AHEAD_M, "T": 250.0, "G": 600.0, "B": 250.0}
      self.near = {k: [e for e in v if abs(e[0] - x["lat"]) < 0.01 and dist_m(x["lat"], x["lon"], e[0], e[1]) < r[k] + 60.0]
                   for k, v in self.p.items()}
      for k in self.seed:
        self.near[k] += self._seed_near(k, x, r[k] + 60.0)
      self.near_c = [e for e in self.p["C"] + self.seed.get("C", []) if abs(e[7] - x["lat"]) < 0.01 and dist_m(x["lat"], x["lon"], e[7], e[8]) < 500.0]
    best = (NONE, "")
    for fn, mode in ((self._curve, x["m_curve"]), (self._shape, x.get("m_shape", 0) if x["m_curve"] > 0 else 0), (self._stop, x["m_stop"]), (self._toll, x["m_toll"]), (self._bump, x.get("m_bump", 0))):
      if mode > 0:
        cap, why = fn(dt, x)
        if cap < NONE and why:
          self.state += ("/" if self.state else "") + f"{why}{cap:.0f}"
        if mode >= 2 and cap < best[0]:
          best = (cap, why)
    return best

  def _fork(self, dt, x):
    """분기(3 왼쪽, 4 오른쪽)를 지난 뒤 달린 거리."""
    self.fork_m = min(1e9, self.fork_m + x["v"] * dt)
    cur = (x["turn"], x["turn_d"]) if x["turn"] in (3, 4) else None
    last = self.fork_last
    if last is not None and last[1] < 80.0 and (cur is None or cur[0] != last[0] or cur[1] > last[1] + 100.0 or cur[1] <= 0.0):
      self.fork_m, self.fork_side = 0.0, last[0]
    self.fork_last = cur if cur is not None and cur[1] > 0.0 else None

  def _ahead(self, e, x, max_d, side_m=SIDE_M):
    """앞에 있고 옆으로 side_m 넘게 벗어나지 않은 곳이면 거리, 아니면 None."""
    d = dist_m(x["lat"], x["lon"], e[0], e[1])
    if d > max_d or hdg_diff(e[2], x["hdg"]) > 40.0:
      return None
    b = math.radians(bearing_deg(x["lat"], x["lon"], e[0], e[1]) - x["hdg"])
    if abs(d * math.sin(b)) > side_m or d * math.cos(b) < -5.0:
      return None
    return d

  # ---- 커브 ----
  def _road_flag(self, x):
    """지금 길 종류: 0 일반, 1 고속도로 본선, 3 왼쪽 램프, 4 오른쪽 램프, None 모름(배우지 않음)."""
    if not x["highway"]:
      return 0
    near = x["turn"] in (3, 4) and 0.0 < x["turn_d"]
    if near and x["turn_d"] < 400.0:
      return x["turn"]                      # 분기점 바로 앞에서 이미 굽기 시작
    if self.fork_m < FORK_NEAR_M:
      return self.fork_side
    if x["limit"] >= 80 and self.fork_m > 2000.0 and not (near and x["turn_d"] < 2000.0):
      return 1
    return None

  def _going(self, e, x, rest):
    """이 커브로 가는 길인지(처음 잡을 때만 봄). rest: 커브까지 남은 거리."""
    f = e[5]
    if f == 0:
      return not x["highway"]
    if not x["highway"]:
      return False
    if f == 1:                              # 본선인데 제한속도의 70%도 안 되는 값은 잘못 배운 것으로 봄
      return x["limit"] <= 0 or e[3] >= 0.7 * x["limit"]
    # 램프: 같은 쪽 분기이고, 분기점에서 커브까지 거리도 배운 때와 맞아야 함(앞뒤의 다른 나들목이 아님). 티맵 거리는 띄엄띄엄 바뀌어 넉넉히
    if x["turn"] == f and x["turn_d"] > 0.0 and abs(rest - x["turn_d"] - e[9]) < FORK_MATCH_M:
      return True
    return self.fork_side == f and self.fork_m < FORK_NEAR_M and abs(self.fork_m + rest - e[9]) < FORK_MATCH_M

  def _curve(self, dt, x):
    self._curve_learn(dt, x)
    armed = [c[0] for c in self.caps]
    shapes = [e for e in self.near["R"] if e[14] >= x.get("shape_n", 1) and not any(self._same_curve(e, o) for o in self.near_c)] if x.get("m_shape", 0) > 0 else []
    for e in self.near["C"] + shapes:       # 커브 앞쪽 점을 지나는 순간부터 달린 거리로 셈. 이어진 커브는 함께 셈
      if (id(e) not in self.skip and not any(e is a for a in armed) and hdg_diff(e[2], x["hdg"]) < 30.0 and
          dist_m(x["lat"], x["lon"], e[0], e[1]) < ANCHOR_M and self._going(e, x, e[6])):
        self.caps.append([e, e[6] + dist_m(x["lat"], x["lon"], e[0], e[1]), False, 0.0])   # 점에 닿기 조금 전에 잡힘
    a = min(1.1, max(0.5, DECEL + 5.0 * math.sin(math.radians(x["grade"]))))   # 내리막은 더 일찍, 오르막은 더 늦게
    late = -max(30.0, 1.2 * x["v"])         # 커브 자리를 이만큼 지나도록 길이 굽지 않으면 다른 길
    best, keep, shape = NONE, [], NONE
    self.r_top = max(self.r_top, x["v"])
    for c in self.caps:
      e = c[0]
      c[1] -= x["v"] * dt
      if c[1] < 60.0 and x["k"] > CURVE_ON:
        c[2], c[3] = True, 0.0
      elif c[2] and x["k"] < 1 / 600:
        c[3] += dt
      # 남은 거리로는 커브 시작점에 닿을 수 없으면 도중에 다른 길로 간 것(교차로 직진, 나들목 지나침)
      off = c[1] > 0.0 and dist_m(x["lat"], x["lon"], e[7], e[8]) > c[1] + OFF_PATH_M
      other = e[5] >= 3 and c[1] > 0.0 and x["turn"] in (3, 4) and x["turn"] != e[5] and 0.0 < x["turn_d"] < c[1] + 400.0
      straight = False
      if len(e) > 14 and not c[2]:          # R: 가까이 왔는데 카메라가 곧은 길로 보면(0.3초) 다른 길
        cam = x.get("cam_k")
        c[3] = c[3] + dt if cam is not None and 5.0 < c[1] < 35.0 and cam < SHAPE_CAM_K else 0.0
        straight = c[3] >= 0.3
      if straight or off or other or (c[2] and c[3] >= 1.0 and c[1] < 0.0) or (not c[2] and c[1] < late) or c[1] < -e[10] - 20.0:   # 배운 커브 길이를 지나면 끝(이어진 다음 커브까지 끌고 가지 않음)
        self.skip[id(e)] = 30.0
        if c[2]:
          self._use(e)
          if len(e) > 14:
            self.r_top = 0.0                # 정말 굽은 길을 지났으면 지금 속도부터 다시
        continue
      keep.append(c)
      if len(e) > 14:
        v = max(e[3], x.get("shape_min", 0.0), 0.0 if c[2] else self.r_top * 3.6 - SHAPE_CUT) * KPH
        shape = min(shape, approach_kph(v, c[1] - 15.0 - 0.7 * x["v"], a * SHAPE_DECEL / DECEL))
        continue
      cap = approach_kph(e[3] * KPH, c[1] - 15.0 - 0.7 * x["v"], a)
      past = -c[1] - e[11]                  # 올리기 시작한 자리를 지나 온 거리
      if e[11] >= 0.0 and past > 0.0 and e[12] > e[3]:
        cap = min(e[12], approach_kph(e[3] * KPH, past, OUT_ACCEL))
      best = min(best, cap)
      self._add_lift(c, x)
    self.caps = keep
    self.r_cap = shape
    rs = [c for c in keep if len(c[0]) > 14]
    self.r_free = 0.0 if rs else self.r_free + dt
    if self.r_free > 10.0:                  # 오래 없었으면 지금 속도부터 다시
      self.r_top = 0.0
    return best, "C" if best < NONE else ""

  @staticmethod
  def _same_curve(e, o):
    return hdg_diff(e[2], o[2]) < 60.0 and dist_m(e[7], e[8], o[7], o[8]) < 60.0

  def _shape(self, dt, x):
    """길 굽음 상한. 뚝 떨어지지 않게 SHAPE_DROP보다 빨리 내리지 않음."""
    if self.r_cap >= NONE:
      self.r_last = None
      return NONE, ""
    now = x["v"] * 3.6
    if self.r_cap < now:
      self.r_last = max(self.r_cap, min(now, now if self.r_last is None else self.r_last) - SHAPE_DROP * 3.6 * dt)
      return self.r_last, "R"
    self.r_last = None
    return self.r_cap, "R"

  def _add_lift(self, c, x):
    e = c[0]
    if e[13] != 0.0 and x["m_curve"] >= 2 and c[1] + e[10] > 0.0 and (c[2] or c[1] > -20.0):
      self.lift.append((max(0.0, c[1]), c[1] + e[10], e[13]))

  def _curve_learn(self, dt, x):
    c, k = self.curve, x["k"]
    turning = x["turn"] in (1, 2) and abs(x["turn_d"]) < 80.0        # 교차로 회전은 따로 배움
    if c is None:
      if k > CURVE_ON and x["v"] > 30 * KPH and not turning:
        back = next((t for t in self.trail if self.odo - t[0] <= CURVE_AHEAD_M), None)     # 300m 안에서 가장 먼 지나온 점
        self.curve = {"at": back, "ahead": self.odo - back[0] if back else 0.0, "flag": self._road_flag(x), "lim": x["limit"],
                      "lat": x["lat"], "lon": x["lon"], "fd": -x["turn_d"] if x["turn"] in (3, 4) and 0.0 < x["turn_d"] < 400.0 else self.fork_m, "s": x["k_sign"], "t": 0.0, "drv": 0.0, "lead": 0.0, "pk": 0.0, "vk": 0.0, "lat_a": 0.0, "off": 0.0, "touch": 0.0, "len": 0.0, "gap": 0.0,
                      "gas": 0.0, "brk": 0.0, "red": False, "brk_lead": False, "low": x["v"], "low_s": 0.0, "gas_up": 0.0, "out": x["v"],
                      "g_run": 0.0, "g_max": 0.0, "g_lat": 0.0, "cr": 0.0, "ks": 0.0, "kp": 0.0, "rad": 0.0, "blink": False}
      return
    c["lim"] = min(c["lim"], x["limit"])    # 램프 제한속도는 늦게 바뀌므로 커브 동안의 가장 낮은 값
    if turning or x["v"] < 20 * KPH or x["angle"] > 120.0:
      self.curve = None
      return
    same = k > CURVE_OFF and x["k_sign"] == c["s"]
    if same:
      c["red"] = c["red"] or x["light"] == 1
      c["gas"] += dt if x["gas"] else 0.0
      c["brk"] += dt if x["brake"] else 0.0
      c["brk_lead"] = c["brk_lead"] or bool(x["brake"] and x["lead_d"] is not None and x["lead_d"] < 4.0 * x["v"])
      if x["v"] <= c["low"] + 0.03:         # 가장 느렸던 자리. 여기부터 악셀을 밟은 시간만 '올려서 나감'으로 셈
        c["low"], c["low_s"], c["gas_up"] = min(c["low"], x["v"]), c["len"], 0.0
      c["gas_up"] += dt if x["gas"] else 0.0
      c["g_run"] = c["g_run"] + dt if x["gas"] else 0.0          # 이어서 밟은 시간(톡톡 친 것은 가르친 것으로 안 봄)
      c["g_max"] = max(c["g_max"], c["g_run"])
      c["g_lat"] = 0.0 if x["brake"] else max(c["g_lat"], x["v"] * x["v"] * k) if x["gas"] else c["g_lat"]     # 악셀로 지난 동안의 옆 힘만
      c["cr"] += dt if x["cruise"] and not x["gas"] else 0.0
      c["out"] = x["v"]
      c["t"] += dt
      c["ks"] += (k - c["ks"]) * min(1.0, dt / 0.5)              # 튀는 값에 속지 않게 0.5초 고른 굽음의 최대
      c["kp"] = max(c["kp"], c["ks"])
      c["rad"] += k * x["v"] * dt
      c["blink"] = c["blink"] or bool(x.get("blink"))
      c["len"] += x["v"] * dt + c["gap"]
      c["gap"] = 0.0
      c["off"] = 0.0
      hand = x["gas"] or x["brake"] or not x["cruise"]
      c["drv"] += dt if hand else 0.0
      c["touch"] += dt if (x["gas"] or x["brake"]) else 0.0
      c["lead"] += dt if x["lead_d"] is not None and x["lead_d"] < 2.5 * x["v"] else 0.0
      c["lat_a"] = max(c["lat_a"], x["v"] * x["v"] * k)
      if k > c["pk"]:
        c["pk"], c["vk"] = k, x["v"]
      return
    c["off"] += dt
    c["gap"] += x["v"] * dt
    if c["off"] < 0.5 and x["k_sign"] == c["s"]:
      return
    self.curve = None
    odd = c["brk"] > 0.0 and (c["red"] or c["brk_lead"])         # 빨간불·앞차 때문에 밟은 브레이크가 섞인 통과는 가르친 것으로 안 봄
    gas, brk = c["g_max"] >= TEACH_S and not odd, c["brk"] >= TEACH_S and not odd
    teach = gas or brk
    kph = math.sqrt(SHAPE_LAT / c["kp"]) * 3.6 if c["kp"] > 0.0 else NONE
    if (x.get("m_shape", 0) > 0 and c["t"] >= CURVE_MIN_S and c["flag"] in (0, 3, 4) and c["at"] is not None and c["ahead"] >= 60.0 and
        SHAPE_KPH[0] <= kph <= SHAPE_KPH[1] and (c["flag"] >= 3 or (kph >= SHAPE_CITY_KPH and not (c["rad"] > SHAPE_TURN_RAD and c["len"] < SHAPE_TURN_M))) and not (c["blink"] and c["flag"] < 3)):
      self._store_shape(c, kph)             # 고속도로 본선은 제한속도로 도는 길이라 안 배움. 깜빡이를 켠 통과(차로 변경·교차로)는 램프가 아니면 안 배움
    if (c["t"] >= CURVE_MIN_S and c["lat_a"] >= (TEACH_LAT if brk else CURVE_MIN_LAT) and c["lead"] <= 0.3 * c["t"] and c["flag"] is not None and c["at"] is not None and
        c["ahead"] >= 60.0 and (c["drv"] >= 0.7 * c["t"] or c["touch"] >= 0.5) and c["vk"] >= 30 * KPH):
      if c["flag"] == 1 and c["lim"] < 80:
        return                              # 본선인 줄 알았는데 램프였음
      _, lat, lon, hdg = c["at"]
      v, g_at, out, lat_ok = c["vk"], -1.0, 0.0, 0.0
      if gas:
        lat_ok = LIFT_K * c["g_lat"]
        lat_ok = math.copysign(min(LIFT_MAX, lat_ok), c["s"]) if lat_ok >= LIFT_MIN else 0.0
        if c["gas_up"] >= TEACH_S and c["low"] >= 30 * KPH and c["out"] - c["low"] >= UP_MIN * KPH:      # 줄였다가 악셀로 올려서 나감
          v, g_at, out = c["low"], c["low_s"], min(150.0, c["out"] * 3.6)
      self._store("C", lat, lon, hdg, round(v * 3.6, 1), c["flag"], 30.0, f"C{v * 3.6:.0f}" + (f">{out:.0f}@{g_at:.0f}" if g_at >= 0.0 else ""), c["ahead"],
                  (c["lat"], c["lon"], min(5000.0, c["fd"]) if c["flag"] >= 3 else 0.0, min(1500.0, c["len"]), g_at, out, lat_ok), teach, gas and not brk and c["cr"] > 0.0)

  # ---- 정지선 ----
  def _stop(self, dt, x):
    red, green = x["light"] == 1, x["light"] == 2
    self.stop_red_t = 0.0 if red else self.stop_red_t + dt
    self.stop_v_t = 0.0 if x["v"] > 20 * KPH else self.stop_v_t + dt
    if x["v"] < 0.1:
      self.stop_t += dt
      front = x["lead_d"] is None or x["lead_d"] > 12.0
      if (self.stop_t >= 3.0 and not self.stop_done and front and self.stop_red_t < 3.0 and self.stop_v_t < 40.0 and not x["highway"]):
        self.stop_done = True
        self._store("S", x["lat"], x["lon"], x["hdg"], 1.0, 0, 25.0, "S")
      self.hold = None
      return NONE, ""
    self.stop_t = 0.0
    if x["v"] > 10 * KPH:
      self.stop_done = False
    if x["highway"] or x["v"] < 10 * KPH or green:
      self.hold = None
      return NONE, ""
    near = [(d, e) for d, e in ((self._ahead(e, x, STOP_AHEAD_M), e) for e in self.near["S"]) if d is not None and d > 10.0]
    if not near:
      self.hold = None
      return NONE, ""
    d, e = min(near, key=lambda q: q[0])
    if red:
      return max(20.0, approach_kph(0.0, d - STOP_MARGIN_M, STOP_DECEL)), "S"
    if self.hold is None or self.hold[0] is not e:
      self.hold = [e, max(40.0, x["v"] * 3.6 + 2.0), 0.0]
      self._use(e)
    self.hold[2] += dt
    return (self.hold[1], "s") if self.hold[2] <= 20.0 else (NONE, "")

  # ---- 터널 ----
  def _tunnel(self, dt, x, ok):
    if x["m_tunnel"] <= 0:
      self.tunnel, self.tun, self.tun_mem = False, None, None
      return
    step = x["v"] * dt
    self.vg_t = 0.0 if x["virtual_gps"] else self.vg_t + dt
    inside = self.vg_t < TUNNEL_VG_HOLD and x["v"] > 20 * KPH
    near_nav = x["tunnel_d"] is not None and 0.0 <= x["tunnel_d"] < TUNNEL_BEFORE_M
    if inside and self.tun is None and ok:
      self.tun = [x["lat"], x["lon"], x["hdg"], 0.0]
    if self.tun is not None:
      self.tun[3] += step
      if not inside:
        t, self.tun = self.tun, None
        if t[3] > 150.0 and x["v"] > 30 * KPH and t[3] < 15000.0:
          self._store("T", t[0], t[1], t[2], t[3], 0, 150.0, f"T{t[3]:.0f}")
    if self.tun_mem is not None:
      self.tun_mem -= step
      if self.tun_mem <= 0.0 or x["v"] < 0.1 * KPH and not inside:
        self.tun_mem = None
    elif ok:
      for e in self.near["T"]:
        d = self._ahead(e, x, TUNNEL_BEFORE_M)
        if d is not None:
          self.tun_mem = d + e[3] + TUNNEL_AFTER_M
          break
    self.tunnel = bool(inside or near_nav or self.tun_mem is not None)
    if self.tunnel:
      self.state = "T"

  # ---- 톨게이트 ----
  def _toll(self, dt, x):
    d = x["toll_d"]
    if d is not None and d > 0.0:
      # 티맵 거리는 띄엄띄엄 바뀌므로 그 사이는 달린 만큼 뺌
      self.toll = d if self.toll is None or d != self.toll_raw else self.toll - x["v"] * dt
      self.toll_raw, self.toll_age = d, 0.0
    elif self.toll is not None:
      self.toll -= x["v"] * dt
      self.toll_age += dt
      if self.toll > 80.0 or self.toll_age > 10.0:
        self.toll = None                   # 안내가 바뀜(그 톨게이트로 안 감)
    if self.toll is None:
      return NONE, ""
    if self.toll <= 0.0:
      self.toll = None
      if (x["gas"] or not x["cruise"]) and x["v"] > 20 * KPH and (x["lead_d"] is None or x["lead_d"] > 2.0 * x["v"]):
        v = min(80.0, max(30.0, x["v"] * 3.6))
        self._store("G", x["lat"], x["lon"], x["hdg"], v, 0, 120.0, f"G{v:.0f}")
      return NONE, ""
    for e in self.near["G"]:
      if self._ahead(e, x, 600.0, 200.0) is not None and self.toll < 500.0:
        return approach_kph(e[3] * KPH, self.toll - 10.0, DECEL), "G"
    return NONE, ""

  toll_raw = -1.0

  # ---- 방지턱 ----
  def _bump(self, dt, x):
    self.clock += dt
    j = x.get("shake")
    if j is not None and math.isfinite(j):
      self.shake.append((self.clock, abs(j)))
    while self.shake and self.clock - self.shake[0][0] > BUMP_BEFORE_S + BUMP_PAIR_S + 0.5:
      self.shake.pop(0)
    self._bump_learn(x)
    d = x.get("bump_d")
    if d is not None and d > 0.0:
      new = self.bump is None or d != self.bump_raw
      if new and self.bump is not None and d > self.bump + 8.0 and self.bump < 15.0:     # 안내가 다음 방지턱으로 넘어감 = 앞의 것을 지남
        self._bump_pass(x)
        self.bump_cap = None
      self.bump = d if new else self.bump - x["v"] * dt
      self.bump_raw, self.bump_age = d, 0.0
    elif self.bump is not None:
      self.bump -= x["v"] * dt
      self.bump_age += dt
      if self.bump > 40.0 or self.bump_age > 5.0:
        self.bump = None
    if self.bump is None:
      self.bump_cap = None
      return NONE, ""
    if self.bump <= 0.0:
      self._bump_pass(x)
      self.bump = self.bump_cap = None
      return NONE, ""
    best = NONE
    for e in self.near["B"]:
      a = self._ahead(e, x, 250.0, 25.0)
      if a is not None and abs(a - self.bump) < 40.0:                # 티맵이 말하는 그 방지턱
        best = min(best, approach_kph(e[3] * KPH, min(a, self.bump) - 12.0, BUMP_DECEL))
    if best >= NONE or (self.bump_cap is None and self.bump < BUMP_LATE_M):
      return NONE, ""
    now = x["v"] * 3.6
    if best >= now:
      self.bump_cap = None if self.bump_cap is None else best
      return best, "B"
    self.bump_cap = max(best, min(now, now if self.bump_cap is None else self.bump_cap) - BUMP_DROP * 3.6 * dt)
    return self.bump_cap, "B"

  def _bump_pass(self, x):
    self.bump_times = [t for t in self.bump_times if self.clock - t < 20.0] + [self.clock]
    if len(self.bump_wait) < 4 and all(dist_m(x["lat"], x["lon"], w[1], w[2]) > 15.0 for w in self.bump_wait):
      self.bump_wait.append((self.clock, x["lat"], x["lon"], x["hdg"], x["v"] * 3.6))

  def _bump_learn(self, x):
    """넘고 나서 앞 4초·뒤 1.5초의 흔들림을 보고 다음 속도를 정함."""
    while self.bump_wait and self.clock - self.bump_wait[0][0] > BUMP_PAIR_S:
      t, lat, lon, hdg, kph = self.bump_wait.pop(0)
      w = [j for s, j in self.shake if -BUMP_BEFORE_S <= s - t <= BUMP_AFTER_S]
      if len(w) < 20 or not BUMP_V[0] <= kph <= BUMP_V[1] or any(-BUMP_BEFORE_S - 0.2 < q - t < 0.0 or 0.0 < q - t < 2.5 for q in self.bump_times):
        continue                             # 자료가 모자라거나, 너무 느리거나 빠르거나, 방지턱이 붙어 있어 어느 것인지 모름
      j = max(w)
      old = min((e for e in self.p["B"] if hdg_diff(e[2], hdg) < 40.0), key=lambda e: dist_m(lat, lon, e[0], e[1]), default=None)
      if old is not None and dist_m(lat, lon, old[0], old[1]) > 30.0:
        old = None
      if j >= BUMP_LEARN:
        v = max(BUMP_V[0], kph * max(0.75, BUMP_OK / j))              # 한 번에 1/4까지만 줄임
        if old is not None:
          v = min(v, old[3])
      elif old is not None and j <= BUMP_SOFT and kph > old[3] - 4.0:
        v = old[3] * 1.1
      else:
        continue
      if old is not None:
        if v >= BUMP_KEEP:
          self.p["B"].remove(old)
        else:
          self.q += 1
          old[3], old[4] = v, self.q
        self.dirty, self.near_t = True, 1e9
        self.learned, self.learned_t = f"B{v:.0f}", 2.0
      elif v < BUMP_KEEP:
        self._store("B", lat, lon, hdg, v, 0, 30.0, f"B{v:.0f}")

  def log(self):
    s = self.state
    if self.learned_t > 0.0:
      s += f"+{self.learned}"
    return s
