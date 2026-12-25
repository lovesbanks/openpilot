"""K9 합류 차 비켜 주기 (12-24 진욱님: 합류 구간 1km 전에 맨 오른쪽 차로면 왼쪽이 비었을 때 한 차로 옮겨 주고, 지나면 돌아옴). 외부 의존성 없음.

티맵은 합류 지점을 알려 주지 않는다. 그래서
  (1) 바로 앞에서: 맨 오른쪽 차로로 가는데 오른쪽에 새 차로가 나타나고 거기서 달리는 차가 앞쪽에 보이면(내 차로에 있다 나간 차는 뺌) 비켜 줌
  (2) 그 자리를 GPS로 기억했다가, 다음부터는 900m 앞에서 미리 옮김
로그 237km에서 (1)에 맞는 장면은 9번(그중 1번은 그 차가 내 앞으로 들어와 급히 줄임). 새 차로가 나타난 곳 자체는 58번이라
차로만 보고는 옮기지 않는다(나가는 길·비상 주차대에서 쓸데없이 옮기지 않게).
옆 차·사각지대·차선 종류 확인은 부르는 쪽(desire_helper)이 하고, 여기서는 2초 이어졌는지만 본다."""
import json
import math

KPH = 1 / 3.6
MIN_V = 70 * KPH
NEAR_EDGE_M = 3.2         # 오른쪽 선에서 도로 끝까지 이보다 좁으면 맨 오른쪽 차로
BASE_S = 3.0              # 맨 오른쪽 차로로 이만큼 달린 뒤
FAR_S = 7.0               # 맨 오른쪽 차로가 아닌 채 이만큼 지나면 처음부터 다시 셈
HAND_M = 0.7              # 차로 변경 중이 아닌데 선이 이보다 가까우면 진욱님이 손으로 차로를 옮기는 중
OPEN_S = 0.5              # 오른쪽에 새 선이 이만큼 보이면 '새 차로'
LIVE_S = 15.0             # 새 차로가 나타난 뒤 이 안에서만 합류 차를 봄
CAR_S = 0.6
CAR_MAX_M = 110.0
CAR_FAST = 15 * KPH       # 나보다 이만큼 넘게 빠르면 알아서 앞서 가므로 비켜 줄 일 없음
SIDE_MIN_M = 2.8          # K9(12-25): 처음 보였을 때 옆으로 이만큼은 떨어져 있어야 '옆 차로에서 오는 차'. 내 차로 선에 걸쳐 보이면 나가는 차
OUT_DRIFT_M = 0.4         # 처음보다 이만큼 넘게 바깥으로 멀어지면 나가는 차
MINE_S = 10.0             # 이 안에 내 차로에 있던 차 = 나가는 차
SAFE_S = 2.0              # 깜빡이를 켜고 이만큼 계속 안전해야 옮김
SPOT_MIN_M, SPOT_MAX_M = 150.0, 900.0
SAME_M = 250.0            # 이 안이면 같은 합류 지점
LIMIT = 80
TRY_S = 12.0              # 차를 보고 비켜 주려는 시간 한도
AFTER_M = 600.0           # 합류 지점을 지나 이만큼 간 뒤 돌아옴
BACK_MAX_S = 60.0         # 이만큼 해 보고 못 돌아오면 그대로 둠
COOL_S = 40.0


def _ahead(lat, lon, hdg, e):
  """그 자리까지 (앞쪽 거리, 옆 거리) m."""
  dy = (e[0] - lat) * 111320.0
  dx = (e[1] - lon) * 111320.0 * math.cos(math.radians(lat))
  h = math.radians(hdg)
  return dx * math.sin(h) + dy * math.cos(h), dx * math.cos(h) - dy * math.sin(h)


class MergeYield:
  def __init__(self, data=""):
    self.p = []                # [위도, 경도, 방향, 순서]
    self.dirty = False
    try:
      for e in json.loads(data) if data else []:
        v = [float(e[0]), float(e[1]), float(e[2]) % 360.0, int(e[3])]
        if all(math.isfinite(x) for x in v) and abs(v[0]) > 1.0 and abs(v[1]) > 1.0:
          self.p.append(v)
    except Exception:
      self.p = []
    self.p = sorted(self.p, key=lambda x: x[3])[-LIMIT:]
    self.mine = {}
    self.t = 0.0
    self.cool = 0.0
    self.reset()

  def dumps(self):
    return json.dumps([[round(e[0], 5), round(e[1], 5), round(e[2]), e[3]] for e in self.p], separators=(",", ":"))

  def reset(self):
    self.far_t = self.outer_t = self.near_t = 0.0
    self.settled = False       # 비켜 준 차로 변경이 끝남
    self.base_t = self.open_t = self.live_t = self.safe_t = 0.0
    self.seen = {}
    self.first_y = {}
    self.car_t = 0.0           # 합류 차를 본 뒤 남은 시간
    self.open_at = None
    self.state = ""            # '' | CAR | SPOT | MOVE(왼쪽으로 옮기는 중) | OUT(왼쪽 차로) | BACK(돌아오는 중)
    self.left_m = 0.0          # 합류가 끝날 때까지 남은 거리
    self.back_t = 0.0
    self.move_t = 0.0
    self.wants = ""            # 지금 깜빡이를 켜고 기다리는 쪽('L'/'R')

  def _spot(self, lat, lon, hdg):
    best = None
    for e in self.p:
      a, s = _ahead(lat, lon, hdg, e)
      if SPOT_MIN_M <= a <= SPOT_MAX_M and abs(s) <= 40.0 + 0.12 * a and abs((e[2] - hdg + 180.0) % 360.0 - 180.0) < 35.0:
        best = a if best is None else min(best, a)
    return best

  def _learn(self, at):
    lat, lon, hdg = at
    if abs(lat) < 1.0 or abs(lon) < 1.0:
      return
    q = max([e[3] for e in self.p], default=0) + 1
    for e in self.p:
      a, s = _ahead(lat, lon, hdg, e)
      if math.hypot(a, s) < SAME_M and abs((e[2] - hdg + 180.0) % 360.0 - 180.0) < 35.0:
        e[3] = q
        break
    else:
      self.p.append([lat, lon, hdg % 360.0, q])
      if len(self.p) > LIMIT:
        self.p.remove(min(self.p, key=lambda x: x[3]))
    self.dirty = True

  def update(self, dt, road_ok, v_ego, pos, lc, right_p, right_w, right_gap, right_std, objs, own_ids, quiet, left_ok, right_ok, crossed_left,
             line_near=1.7):
    """road_ok: 고속도로 본선·핸들 보조 켜짐, pos: (위도, 경도, 방향), lc: 'off'|'left'|'right'(옮기는 중인 쪽),
    right_p/right_w: 오른쪽 옆 차로의 바깥 선이 보이는 정도·그 차로 폭, right_gap/right_std: 내 오른쪽 선에서 도로 끝까지와 그 값의 흔들림,
    objs: 오른쪽 물체 [(번호, 앞거리, 속도)], own_ids: 지금 내 차로에 있는 차 번호, quiet: 비켜 주기를 하면 안 되는 때(진출 앞·추월 중),
    left_ok/right_ok: 그쪽으로 지금 옮겨도 안전, crossed_left: 왼쪽 옮기기에서 선을 넘음, line_near: 내 차로 두 선 가운데 가까운 쪽까지(m). 돌려주는 값: 'laneLeft'|'laneRight'|None"""
    self.t += dt
    self.cool = max(0.0, self.cool - dt)
    self.wants = ""
    for i in own_ids:
      self.mine[i] = self.t
    if len(self.mine) > 60:
      self.mine = {k: v for k, v in self.mine.items() if self.t - v < MINE_S}
    if not road_ok or v_ego < (MIN_V if self.state in ("", "CAR", "SPOT") else 30 * KPH):
      self.reset()
      return None
    outer = right_p < 0.2 and right_gap < NEAR_EDGE_M and right_std < 0.8
    if self.state in ("MOVE", "OUT", "BACK"):
      return self._after(dt, v_ego, lc, quiet, right_ok, crossed_left, outer, line_near)
    if lc != "off":            # 다른 까닭으로 옮기는 중
      self.reset()
      return None

    # 맨 오른쪽 차로인지, 새 차로가 나타났는지
    self.far_t = 0.0 if outer else self.far_t + dt
    if self.far_t > FAR_S:
      self.base_t = 0.0        # 맨 오른쪽 차로가 아닌 채 오래 지남: 처음부터
    if right_p > 0.4 and right_w > 2.5:
      self.open_t += dt
      if self.open_t >= OPEN_S and self.base_t >= BASE_S:
        self.live_t, self.base_t, self.seen, self.open_at = LIVE_S, 0.0, {}, pos
    else:
      self.open_t = 0.0
      if outer:
        self.base_t = min(9.0, self.base_t + dt)
    self.live_t = max(0.0, self.live_t - dt)
    if self.live_t > 0.0:
      now = {}
      for o in objs:
        i, d, v = o[:3]
        y = abs(o[3]) if len(o) > 3 else None    # 옆으로 떨어진 거리(없으면 보지 않음)
        if y is not None:
          y0 = self.first_y.setdefault(i, y)
          # K9(12-25 진욱님, 로그 00000207 2425초): 내 차로에서 오른쪽 출구로 빠지는 차를 합류 차로 보고 1차로로 옮기려 함.
          # 그 차는 처음에 내 차로 선에 걸쳐(옆 2.5m) 보였음. 합류 차는 처음부터 옆 차로에 있고 바깥으로 멀어지지 않음
          if y0 < SIDE_MIN_M or y > y0 + OUT_DRIFT_M:
            continue
        if 0.0 < d < CAR_MAX_M and v > 30 * KPH and v < v_ego + CAR_FAST and self.t - self.mine.get(i, -99.0) > MINE_S:
          now[i] = self.seen.get(i, 0.0) + dt
      self.seen = now
      if len(self.first_y) > 80:
        self.first_y = {k: v for k, v in self.first_y.items() if k in now}
      if self.open_at is not None and any(t >= CAR_S for t in now.values()):
        self._learn(self.open_at)
        self.open_at = None
        self.car_t = TRY_S
    else:
      self.seen = {}
      self.first_y = {}
      self.open_at = None
    self.car_t = max(0.0, self.car_t - dt)

    spot = self._spot(*pos) if self.car_t <= 0.0 and self.cool <= 0.0 and self.base_t >= BASE_S and outer else None
    want = "CAR" if self.car_t > 0.0 and self.cool <= 0.0 else "SPOT" if spot is not None else ""
    if not want or quiet:
      self.state, self.safe_t = "", 0.0
      return None
    self.state = want
    self.left_m = AFTER_M + (spot or 0.0)
    if not left_ok:
      self.safe_t = 0.0
      return None
    self.wants = "L"
    self.safe_t += dt
    if self.safe_t < SAFE_S:
      return None
    self.state, self.safe_t, self.move_t = "MOVE", 0.0, 0.0
    self.cool = COOL_S
    return "laneLeft"

  def _after(self, dt, v_ego, lc, quiet, right_ok, crossed_left, outer, line_near):
    self.left_m -= v_ego * dt
    if self.state == "MOVE":
      self.move_t += dt
      if crossed_left:
        self.state, self.back_t, self.settled, self.outer_t = "OUT", 0.0, False, 0.0
      elif lc == "right" or (lc == "off" and self.move_t > 1.5) or self.move_t > 15.0:
        self.reset()           # 시작하지 못했거나 진욱님이 되돌림
      return None
    if self.state == "BACK":
      self.move_t += dt
      if (lc == "off" and self.move_t > 1.5) or self.move_t > 15.0:
        self.reset()
      return None
    if lc == "right" or quiet:
      self.reset()             # 진욱님이나 다른 기능이 차로를 정함
      return None
    if lc == "left":
      if self.settled:
        self.reset()           # 진욱님이 한 차로 더 왼쪽으로 감
      return None
    # 교차검증(12-24): 손으로만 차로를 옮겼으면(맨 오른쪽으로 돌아왔거나 선을 밟음) 돌아올 일이 없음 → 끝
    self.settled = True
    self.outer_t = self.outer_t + dt if outer else 0.0
    self.near_t = self.near_t + dt if line_near < HAND_M else 0.0
    if self.outer_t > 1.0 or self.near_t > 0.2:
      self.reset()
      return None
    if self.left_m > 0.0:
      return None
    self.back_t += dt
    if self.back_t > BACK_MAX_S:
      self.reset()
      return None
    if not right_ok:
      self.safe_t = 0.0
      return None
    self.wants = "R"
    self.safe_t += dt
    if self.safe_t < SAFE_S:
      return None
    self.state, self.safe_t, self.move_t = "BACK", 0.0, 0.0
    self.cool = COOL_S
    return "laneRight"

  def log(self):
    return f"K9MY:{self.state}:{max(0, int(self.left_m))}" if self.state else ""


class CamPoor:
  """카메라가 내 차로 양쪽 선을 모두 못 믿는 상태. low: 지금 흐림, alert: 화면·소리 알림."""
  LOW, OK = 0.35, 0.5
  LOW_S, OK_S, ALERT_S, AGAIN_S, MAX_S = 2.0, 2.0, 3.0, 30.0, 20.0
  MIN_V = 60 * KPH

  def __init__(self):
    self.low_t = self.ok_t = self.on_t = self.alert_t = 0.0
    self.again = 0.0
    self.low = False

  def update(self, dt, use, v_ego, best_p):
    """use: 핸들 보조 켜짐·차로 변경이나 회전·분기 앞이 아님, best_p: 양쪽 선 가운데 더 잘 보이는 쪽의 확신."""
    self.again = max(0.0, self.again - dt)
    self.alert_t = max(0.0, self.alert_t - dt)
    if not use or (v_ego < self.MIN_V and not self.low) or v_ego < 50 * KPH:
      self.low, self.low_t, self.ok_t, self.on_t = False, 0.0, 0.0, 0.0
      self.alert_t = 0.0
      return self.low
    if self.low:
      self.on_t += dt
      self.ok_t = self.ok_t + dt if best_p >= self.OK else 0.0
      if self.ok_t >= self.OK_S or self.on_t >= self.MAX_S:
        self.low, self.low_t = False, 0.0
        self.again = max(self.again, 10.0)
      return self.low
    self.low_t = self.low_t + dt if best_p < self.LOW else 0.0
    if self.low_t >= self.LOW_S and self.again <= 0.0:
      self.low, self.on_t, self.ok_t = True, 0.0, 0.0
      self.alert_t, self.again = self.ALERT_S, self.AGAIN_S
    return self.low

  @property
  def alert(self):
    return self.alert_t > 0.0
