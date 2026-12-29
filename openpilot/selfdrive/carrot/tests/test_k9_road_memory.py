"""K9 길 기억(12-23): 커브 속도·정지선·터널·톨게이트."""
import math

from openpilot.selfdrive.carrot.k9_road_memory import LIMITS, NONE, RoadMemory, approach_kph

LAT0, LON0 = 35.3, 126.5
DEG = 1 / 111320.0


def x(s=0.0, v=20.0, **kw):
  """북쪽으로 s(m) 간 곳."""
  d = dict(lat=LAT0 + s * DEG, lon=LON0, hdg=0.0, v=v, k=0.0, k_sign=1, angle=0.0, gas=False, brake=False, cruise=True, lead_d=None, highway=False,
           turn=0, turn_d=0.0, grade=0.0, light=0, limit=100, virtual_gps=False, tunnel_d=None, toll_d=None, m_curve=2, m_stop=2, m_tunnel=2, m_toll=2)
  d.update(kw)
  return d


def drive(m, s0, s1, v=20.0, **kw):
  """s0에서 s1까지. 값이 함수면 s를 넣어 부름. (s, 상한, 까닭) 목록."""
  out, s = [], s0
  while s < s1:
    vv = v(s) if callable(v) else v
    out.append((s,) + m.update(0.1, x(s, vv, **{k: (f(s) if callable(f) else f) for k, f in kw.items()})))
    s += vv * 0.1
  return out


def curve(s):
  return 0.006 if 1000 <= s < 1100 else 0.0


def test_curve_learn_once_then_slow_down_before_it():
  m = RoadMemory()
  drive(m, 0, 1300, 15.0, k=curve, cruise=False)
  assert len(m.p["C"]) == 1 and abs(m.p["C"][0][3] - 54.0) < 1.0
  m2 = RoadMemory(m.dumps())
  out = drive(m2, 0, 1300, 22.0, k=curve)
  cap = {round(s): c for s, c, w in out}
  first = next(s for s, c, w in out if c < 22 * 3.6)
  assert 700 < first < 960                                       # 커브 전에 미리
  assert min(c for s, c, w in out if 1000 < s < 1090) <= 55.0
  assert out[-1][1] == NONE and cap                               # 지나면 풀림
  assert abs(m2.p["C"][0][3] - 54.0) < 1.0                        # 크루즈로 손대지 않고 지나면 그대로


def test_curve_not_learned():
  for kw in (dict(cruise=True), dict(cruise=False, lead_d=20.0), dict(cruise=False, turn=1, turn_d=20.0)):
    m = RoadMemory()
    drive(m, 0, 1300, 15.0, k=curve, **kw)
    assert not m.p["C"], kw


def test_ramp_curve_only_when_route_goes_there():
  m = RoadMemory()
  fork = lambda s: max(0.0, 900.0 - s)
  drive(m, 0, 1300, 15.0, k=curve, cruise=False, highway=True, turn=lambda s: 4 if s < 900 else 0, turn_d=fork)
  assert m.p["C"][0][5] == 4
  straight = drive(RoadMemory(m.dumps()), 0, 1300, 28.0, highway=True)
  assert all(c == NONE for _, c, _ in straight)                   # 본선으로 지나가면 줄이지 않음
  far = drive(RoadMemory(m.dumps()), 0, 1300, 28.0, highway=True, turn=4, turn_d=5000.0)
  assert all(c == NONE for _, c, _ in far)
  go = drive(RoadMemory(m.dumps()), 0, 1300, 28.0, highway=True, k=curve, turn=lambda s: 4 if s < 900 else 0, turn_d=fork)
  assert min(c for _, c, _ in go) < 56.0
  left = drive(RoadMemory(m.dumps()), 0, 1300, 28.0, highway=True, turn=lambda s: 3 if s < 900 else 0, turn_d=fork)
  assert all(c == NONE for _, c, _ in left)                       # 같은 자리에서 왼쪽 분기로 가면 줄이지 않음


def test_highway_curve_kind_must_be_known():
  for kw, flag in ((dict(limit=100), 1), (dict(limit=50), None), (dict(limit=100, turn=4, turn_d=1500.0), None), (dict(limit=100, turn=3, turn_d=200.0), 3)):
    m = RoadMemory()
    drive(m, 0, 1300, 15.0, k=curve, cruise=False, highway=True, **kw)
    assert [e[5] for e in m.p["C"]] == ([] if flag is None else [flag]), kw
  m = RoadMemory()
  drive(m, 0, 1300, 15.0, k=curve, cruise=False, highway=True)    # 본선 커브로 54를 배웠더라도 제한 100 길에서는 쓰지 않음
  assert all(c == NONE for _, c, _ in drive(RoadMemory(m.dumps()), 0, 1300, 28.0, highway=True, k=curve))


def test_parallel_road_and_no_bend():
  m = RoadMemory()
  drive(m, 0, 1300, 15.0, k=curve, cruise=False)
  for off in (20.0, 40.0, 60.0):
    lon = LON0 + off * DEG / math.cos(math.radians(LAT0))
    assert all(c == NONE for _, c, _ in drive(RoadMemory(m.dumps()), 0, 1300, 22.0, lon=lon)), off
  out = drive(RoadMemory(m.dumps()), 0, 1300, 22.0)               # 같은 점을 지났지만 길이 굽지 않음(갈림길에서 다른 길)
  assert all(c == NONE for s, c, _ in out if s > 1035)


def test_gps_jump_clears_trail():
  m = RoadMemory()
  drive(m, 0, 900, 15.0)
  drive(m, 5000, 5200, 15.0, k=lambda s: 0.006 if s < 5100 else 0.0, cruise=False)
  assert not m.p["C"]                                             # 지나온 길이 짧아 배우지 않음


def test_other_road_and_opposite_direction():
  m = RoadMemory()
  drive(m, 0, 1300, 15.0, k=curve, cruise=False)
  assert all(c == NONE for _, c, _ in drive(RoadMemory(m.dumps()), 700, 1100, 22.0, highway=True))
  assert all(c == NONE for _, c, _ in drive(RoadMemory(m.dumps()), 700, 1100, 22.0, hdg=180.0))


def test_downhill_starts_earlier():
  m = RoadMemory()
  drive(m, 0, 1300, 15.0, k=curve, cruise=False)
  start = lambda g: next(s for s, c, w in drive(RoadMemory(m.dumps()), 0, 1300, 22.0, k=curve, grade=g) if c < 22 * 3.6)
  assert start(-4.0) < start(0.0) < start(3.0)


def test_stop_line():
  m = RoadMemory()
  drive(m, 0, 490, 12.0, light=1)
  for _ in range(40):
    m.update(0.1, x(490, 0.0, light=1))
  assert len(m.p["S"]) == 1
  red = drive(RoadMemory(m.dumps()), 200, 480, 15.0, light=lambda s: 1 if s > 330 else 0)
  assert all(c >= 40.0 for s, c, w in red if s < 330)             # 색을 모르면 더 빨라지지만 않음
  assert min(c for s, c, w in red if s > 440) <= 40.0
  assert all(c == NONE for _, c, _ in drive(RoadMemory(m.dumps()), 200, 480, 15.0, light=2))
  m = RoadMemory()                                                # 앞차 뒤에 선 것은 배우지 않음
  drive(m, 0, 490, 12.0, light=1, lead_d=6.0)
  for _ in range(40):
    m.update(0.1, x(490, 0.0, light=1, lead_d=6.0))
  assert not m.p["S"]


def test_tunnel():
  m = RoadMemory()
  vg = lambda s: 1000 < s < 1600
  tun = []
  for s in range(0, 2000, 2):
    m.update(0.1, x(s, 20.0, virtual_gps=vg(s)))
    tun.append((s, m.tunnel))
  assert len(m.p["T"]) == 1 and all(t for s, t in tun if 1010 < s < 1600) and not tun[400][1] and not tun[-1][1]
  m2, on = RoadMemory(m.dumps()), []
  for s in range(0, 2000, 2):
    m2.update(0.1, x(s, 20.0))
    on += [s] if m2.tunnel else []
  assert 880 < on[0] < 1000 and 1600 < on[-1] < 1800              # 신호가 없어도 기억으로
  m2 = RoadMemory()
  m2.update(0.1, x(0, 20.0, tunnel_d=60.0))
  assert m2.tunnel


def test_toll():
  m = RoadMemory()
  toll = lambda s: 1000.0 - 50 * int(s / 50) if s < 990 else None
  drive(m, 0, 1100, 17.0, toll_d=toll, turn=lambda s: 6 if s < 990 else 0, cruise=False)
  assert len(m.p["G"]) == 1 and 58 < m.p["G"][0][3] < 64
  out = drive(RoadMemory(m.dumps()), 0, 1100, 25.0, toll_d=toll)
  assert min(c for _, c, _ in out) < 66.0 and out[-1][1] == NONE


def test_modes_limits_and_bad_data():
  m = RoadMemory()
  drive(m, 0, 1300, 15.0, k=curve, cruise=False)
  assert all(c == NONE for _, c, _ in drive(RoadMemory(m.dumps()), 0, 1300, 22.0, k=curve, m_curve=1))
  for i in range(400):
    m._store("C", LAT0 + i * 0.01, LON0, 0.0, 50.0, 0, 60.0, "")
  assert len(m.p["C"]) == LIMITS["C"] and m.p["C"][-1][0] > LAT0 + 3.9
  full = {k: [[35.12345, 126.12345, 123, 55.5, i, 0] for i in range(n)] for k, n in LIMITS.items()}
  m = RoadMemory(__import__("json").dumps(full))
  assert len(m.dumps()) < 40000                                   # 다 차도 40KB 아래
  for bad in ("", "x", "[]", '{"C":5}', '{"C":[[1]]}', '{"C":[["a",2,3,4,5,6]]}', '{"C":[[35,126,0,null,1,0]]}'):
    assert RoadMemory(bad).update(0.1, x())[0] == NONE
  assert RoadMemory().update(0.1, x(lat=0.0, lon=0.0))[0] == NONE
  assert math.isclose(approach_kph(10.0, -5.0, 1.0), 36.0)


def test_save_not_too_often():
  m = RoadMemory()
  m._store("S", LAT0, LON0, 0.0, 1.0, 0, 25.0, "")
  assert not m.save_due()
  for _ in range(210):
    m.update(0.1, x())
  assert m.save_due() and not m.save_due()


def test_carrot_serv_glue():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.carrot.carrot_serv import CarrotServ as C

  class SM(dict):
    alive = {"radarState": True, "longitudinalPlan": True, "carrotNavi": True}
  store = {}
  me = NS(k9RoadModes=(2, 2, 2, 2), params=NS(get=lambda k: store.get(k), put_nonblocking=lambda k, v: store.update({k: v})),
          vpPosPointLat=LAT0, vpPosPointLon=LON0, bearing=0.0, xTurnInfo=0, xDistToTurn=0)
  m = RoadMemory()
  drive(m, 0, 1300, 15.0, k=curve, cruise=False)
  store["K9RoadMemData"] = m.dumps().encode()
  cs = NS(vEgo=22.0, steeringAngleDeg=0.0, gasPressed=False, brakePressed=False)
  sm = SM(controlsState=NS(curvature=0.0), radarState=NS(leadOne=NS(status=False, dRel=0.0)), longitudinalPlan=NS(trafficState=0),
          carControl=NS(orientationNED=[0.0, -0.08, 0.0], longActive=True),
          carrotNavi=NS(vehicle=NS(virtualGps=False), guidanceCurrent=NS(meta=NS(present=True), turnType=121, distanceM=50)))
  me.nRoadLimitSpeed = 70
  for i in range(130):
    me.vpPosPointLat = LAT0 + (690 + 2.2 * i) * DEG
    cap, why = C._k9_road_memory(me, sm, cs, 1.0 + 0.1 * i, False)
  assert why == "C" and cap < 75.0 and me.k9_tunnel and me.k9_road_log
  sm.alive["carControl"] = True
  me.k9RoadModes = (0, 0, 0, 0)                                    # 길 기억을 꺼도 내리막은 따로 작동
  C._k9_update_grade(me, sm, 1.0)
  me.k9RoadModes = (2, 2, 2, 2)
  me.k9DownhillMode = 2
  assert 0.93 < C._k9_downhill_factor(me) < 1.0
  me.k9DownhillMode = 1
  assert C._k9_downhill_factor(me) == 1.0
  me.k9DownhillMode = 2
  sm.alive["carControl"] = False
  C._k9_update_grade(me, sm, 2.0)
  assert C._k9_downhill_factor(me) == 1.0                          # 값이 끊기면 원래대로
  sm.pop("controlsState")                                          # 자료가 깨져도 주행에는 영향 없음
  assert C._k9_road_memory(me, sm, cs, 15.0, False) == (250, "") and me.k9_road_log.startswith("ERR")
  me.k9RoadModes = (0, 0, 0, 0)
  assert C._k9_road_memory(me, sm, cs, 15.1, False) == (250, "") and not me.k9_tunnel


def test_straight_on_at_junction_after_anchor():
  def go(m, turn, v, cruise):
    """0~800m 북쪽, 교차로(800m)에서 동쪽으로 꺾거나 곧장. 꺾은 뒤 200~300m에 커브."""
    out, s = [], 0.0
    kx = DEG / math.cos(math.radians(LAT0))
    while s < 1300:
      east = turn and s > 800
      p = dict(lat=LAT0 + 800 * DEG, lon=LON0 + (s - 800) * kx, hdg=90.0) if east else dict(lat=LAT0 + s * DEG, lon=LON0, hdg=0.0)
      out.append((s,) + m.update(0.1, x(0, v, cruise=cruise, k=0.006 if east and 1000 < s < 1100 else 0.0, **p)))
      s += v * 0.1
    return out
  m = RoadMemory()
  go(m, True, 15.0, False)
  assert len(m.p["C"]) == 1
  low = [s for s, c, _ in go(RoadMemory(m.dumps()), False, 22.0, True) if c < 22 * 3.6]
  assert all(s < 865 for s in low)                                # 곧장 가면 교차로에서 바로 풀림
  assert min(c for s, c, _ in go(RoadMemory(m.dumps()), True, 22.0, True) if s > 990) < 56.0


def test_late_ramp_limit_is_not_mainline():
  m = RoadMemory()
  drive(m, 0, 1300, 18.0, k=curve, cruise=False, highway=True, limit=lambda s: 100 if s < 1040 else 50)
  assert not m.p["C"]


def test_other_ramp_on_same_side():
  m = RoadMemory()
  drive(m, 0, 1300, 15.0, k=curve, cruise=False, highway=True, turn=lambda s: 4 if s < 900 else 0, turn_d=lambda s: max(0.0, 900.0 - s))
  use = lambda fork: drive(RoadMemory(m.dumps()), 0, 1300, 28.0, highway=True, turn=lambda s: 4 if s < fork else 0, turn_d=lambda s: max(0.0, fork - s))
  assert min(c for _, c, _ in use(900.0)) < 60.0
  assert all(c == NONE for _, c, _ in use(1350.0)) and all(c == NONE for _, c, _ in use(400.0))


def test_two_curves_in_a_row():
  two = lambda s: 0.006 if 1000 <= s < 1100 else 0.012 if 1250 <= s < 1350 else 0.0
  m = RoadMemory()
  drive(m, 0, 1500, lambda s: 15.0 if s < 1150 else 9.5, k=two, cruise=False)
  assert len(m.p["C"]) == 2
  out = drive(RoadMemory(m.dumps()), 0, 1500, 16.0, k=two)
  assert min(c for s, c, _ in out if 1230 < s < 1340) < 36.0 and 50.0 < min(c for s, c, _ in out if s < 1050) < 56.0


def test_cap_ends_with_the_learned_curve():
  long = lambda s: 0.006 if 1000 <= s < 1100 else 0.003 if 1100 <= s < 1900 else 0.0
  m = RoadMemory()
  drive(m, 0, 1300, 15.0, k=curve, cruise=False)
  assert 90 < m.p["C"][0][10] < 115
  out = drive(RoadMemory(m.dumps()), 0, 2000, 20.0, k=long)
  assert all(c == NONE for s, c, _ in out if s > 1150)


def test_carrot_serv_highway_light_and_turn_mode():
  from types import SimpleNamespace as N
  from openpilot.selfdrive.carrot.carrot_serv import CarrotServ
  S = CarrotServ
  o = N(szPosRoadName="서해안 고속도로", last_update_gps_time_navi=100.0)
  assert S._k9_highway(o, False, 105.0) and not S._k9_highway(o, False, 111.0)      # 램프에서 도로 종류가 빠져도 이름으로 앎, 오래된 이름은 안 씀
  assert S._k9_highway(N(szPosRoadName="", last_update_gps_time_navi=0), True, 5.0)
  o.szPosRoadName = "무평로"
  assert not S._k9_highway(o, False, 101.0)
  t = lambda auto, mode, hw: S._k9_turn_mode(N(k9TurnSpeedAuto=auto, turnSpeedControlMode=mode, k9_on_highway=hw))
  assert [t(1, 2, True), t(1, 2, False), t(1, 1, True), t(1, 1, False)] == [2, 1, 2, 1]
  assert [t(0, 2, False), t(0, 1, True), t(1, 0, True), t(1, 3, False)] == [2, 1, 0, 3]


def test_carrot_serv_light_uses_real_signal_color():
  from types import SimpleNamespace as N
  from openpilot.selfdrive.carrot.carrot_serv import CarrotServ
  seen = {}

  class RM:
    tunnel = False
    def update(self, dt, q):
      seen.update(q)
      return 250, ""
    def save_due(self):
      return False
    def log(self):
      return ""

  class SM(dict):
    alive = {'longitudinalPlan': True, 'carrotNavi': False, 'radarState': False}
  o = N(k9RoadModes=(2, 2, 2, 2), _k9_rm=RM(), _k9_rm_t=0.0, vpPosPointLat=35.0, vpPosPointLon=126.0, bearing=0.0, xTurnInfo=0, xDistToTurn=0, nRoadLimitSpeed=60)
  def light(state, color):
    sm = SM(controlsState=N(curvature=0.0), radarState=N(leadOne=N(status=False, dRel=0.0)), carControl=N(longActive=True),
            longitudinalPlan=N(trafficState=state, signalObservationColor=color))
    CarrotServ._k9_road_memory(o, sm, N(vEgo=10.0, steeringAngleDeg=0.0, gasPressed=False, brakePressed=False), 1.0, False)
    assert not o.k9_road_log.startswith("ERR"), o.k9_road_log
    return seen["light"]
  assert light(2, 0) == 0          # 모델이 '계속 간다'(달리는 동안 거의 늘 2): 초록불로 보지 않음
  assert light(2, 2) == 2 and light(1, 0) == 1 and light(2, 1) == 1 and light(0, 0) == 0


def bump(m, v, shake, at=(1000.0,), s0=700.0, s1=1100.0, **kw):
  """at 자리에 방지턱. v km/h로 지나며 흔들림 shake."""
  def near(s):
    r = [a - s for a in at if a - s > 0]
    return float(round(min(r))) if r and min(r) < 250 else None
  return drive(m, s0, s1, v / 3.6, bump_d=near, shake=lambda s: shake if any(0 <= s - a < 3 for a in at) else 0.02, m_bump=2, **kw)


def test_bump():
  m = RoadMemory()
  assert all(c == NONE for s, c, w in bump(m, 38.0, 0.32))
  assert len(m.p["B"]) == 1 and 28.0 <= m.p["B"][0][3] <= 29.0      # 한 번에 1/4까지만
  m2 = RoadMemory(m.dumps())
  out = bump(m2, 38.0, 0.10)
  assert min(c for s, c, w in out if s > 980) < 30.0 and next(s for s, c, w in out if c < 38.0) > 900
  assert out[-1][1] == NONE                                          # 넘고 나면 풀림
  assert 31.0 < m2.p["B"][0][3] < 32.0                               # 가볍게 넘으면 조금 풀림
  for _ in range(6):
    bump(m2, 38.0, 0.10)
  assert not m2.p["B"]                                               # 다 풀리면 지움


def test_bump_late_notice_is_gentle():
  m = RoadMemory()
  bump(m, 38.0, 0.32)
  data = m.dumps()
  for show in (30.0, 16.0, 8.0):
    m = RoadMemory(data)
    out = drive(m, 700.0, 1100.0, 45 / 3.6, bump_d=lambda s: 1000.0 - s if 0 < 1000.0 - s <= show else None, m_bump=2)
    caps = [c for s, c, w in out if c < NONE]
    assert all(a - b <= 0.37 for a, b in zip([45.0] + caps, caps)), show      # 1.0m/s²보다 빨리 낮아지지 않음
    assert bool(caps) == (show > 12.0)                                         # 코앞에서 처음 알면 그냥 둠


def test_bump_not_learned():
  for kw in (dict(shake=0.20), dict(shake=0.5, v=60.0), dict(shake=0.5, v=12.0)):
    m = RoadMemory()
    bump(m, kw.pop("v", 38.0), **kw)
    assert not m.p["B"], kw
  m = RoadMemory()
  bump(m, 38.0, 0.32)
  assert all(c == NONE for s, c, w in drive(m, 700, 1100, 10.5, m_bump=2))      # 티맵이 방지턱을 안 알리면 안 줄임
  assert all(c == NONE for s, c, w in bump(m, 38.0, 0.02, at=(1300.0,), s0=1010.0, s1=1200.0))
  m = RoadMemory()
  bump(m, 38.0, 0.5, at=(1000.0, 1050.0))
  assert len(m.p["B"]) == 2                                          # 50m 떨어진 둘은 따로
  m = RoadMemory()
  for gap in (12.0, 16.0, 20.0, 25.0):                               # 시속 38에서 2.5초 안
    m = RoadMemory()
    bump(m, 38.0, 0.5, at=(1000.0, 1000.0 + gap))
    assert not m.p["B"], gap                                         # 붙은 둘은 어느 것인지 몰라 배우지 않음
  m = RoadMemory()
  bump(m, 38.0, 0.5, at=(1000.0, 1035.0))
  assert [round((e[0] - LAT0) / DEG) // 20 for e in m.p["B"]] == [50]      # 3.3초 뒤의 둘째는 첫째 흔들림과 섞여 안 배움
  m = RoadMemory()
  for _ in range(5):
    bump(m, 30.0, 0.9)
  assert m.p["B"][0][3] >= 20.0



# ---- 예습(12-27) ----
def _seed(kph=48.0):
  """커브가 1000m에 있는 길을 직접 돌아 만든 예습."""
  m = RoadMemory(seed={})
  drive(m, 0, 1300, kph / 3.6, k=curve, cruise=False)
  assert len(m.p["C"]) == 1
  return {"C": [list(m.p["C"][0])]}


def test_seed_slows_first_visit_and_is_not_saved():
  m = RoadMemory(seed=_seed())
  out = drive(m, 0, 1300, 20.0, k=curve)
  assert min(c for s, c, w in out if 1000 < s < 1090) <= 49.0
  assert all(c == NONE for s, c, w in out if s < 600) and out[-1][1] == NONE
  assert not m.p["C"] and not m.save_due()
  other = drive(RoadMemory(seed=_seed()), 0, 1300, 20.0, k=curve, hdg=180.0)
  assert all(c == NONE for _, c, _ in other)                      # 반대 방향은 쓰지 않음
  assert all(c == NONE for _, c, _ in drive(RoadMemory(seed=_seed()), 0, 1300, 20.0, k=curve, highway=True))
  assert all(c == NONE for _, c, _ in drive(RoadMemory(seed=_seed()), 0, 1300, 20.0, k=curve, m_curve=0))


def test_own_memory_beats_seed_and_is_not_averaged():
  m = RoadMemory(seed=_seed(48.0))
  drive(m, 0, 1300, 16.0, k=curve, cruise=False)                   # 진욱님이 57.6으로 돎
  assert len(m.p["C"]) == 1 and abs(m.p["C"][0][3] - 57.6) < 1.0   # 예습과 섞지 않음
  out = drive(RoadMemory(m.dumps(), seed=_seed(48.0)), 0, 1300, 20.0, k=curve)
  assert min(c for _, c, _ in out) > 55.0                          # 더 낮은 예습이 이기지 않음


def test_seed_curve_released_when_road_is_straight():
  out = drive(RoadMemory(seed=_seed()), 0, 1500, 20.0)
  assert out[-1][1] == NONE and all(c == NONE for s, c, w in out if s > 1060)


def test_seed_stop_line():
  seed = {"S": [[LAT0 + 1000 * DEG, LON0, 0.0, 1.0, 0, 0, 0.0]]}
  assert any(w == "S" for _, _, w in drive(RoadMemory(seed=seed), 700, 980, 14.0, light=1))
  assert all(c == NONE for _, c, _ in drive(RoadMemory(seed=seed), 700, 980, 14.0, light=2))
  own = RoadMemory('{"S":[[%f,%f,0,1.0,5,0,0]]}' % (LAT0 + 1010 * DEG, LON0), seed=seed)
  drive(own, 700, 800, 14.0)
  assert len(own.near["S"]) == 1 and own.near["S"][0] is own.p["S"][0]


def test_often_used_curve_survives_new_road():
  m = RoadMemory(seed={})
  drive(m, 0, 1300, 15.0, k=curve, cruise=False)
  for i in range(LIMITS["C"] - 1):
    m._store("C", 36.0 + i * 0.01, 127.0, 0.0, 50.0, 0, 30.0, "", 250.0, (36.0 + i * 0.01, 127.01, 0.0, 100.0))
  drive(m, 0, 1300, 15.0, k=curve)                                  # 크루즈로 지나기만 함
  m._store("C", 40.0, 127.0, 0.0, 50.0, 0, 30.0, "", 250.0, (40.0, 127.01, 0.0, 100.0))
  assert len(m.p["C"]) == LIMITS["C"] and any(abs(e[0] - LAT0) < 0.02 for e in m.p["C"])


def test_shipped_seed_is_valid():
  from openpilot.selfdrive.carrot.k9_road_seed import SEED
  m = RoadMemory("")
  assert {k: len(v) for k, v in m.seed.items()} == {k: len(v) for k, v in SEED.items()}
  assert all(len(e) == 11 and 35.0 <= e[3] <= 75.0 and 60 <= e[6] <= 330 and e[5] == 0 for e in SEED["C"])
  assert all(len(e) == 7 and 150 <= e[3] <= 6000 for e in SEED["T"]) and all(len(e) == 7 for e in SEED["S"])
  assert m.dumps() == RoadMemory("", seed={}).dumps()


def test_shipped_seed_curves_do_not_release_early():
  """앞쪽 점에서 커브 시작까지 곧은 거리가 저장한 거리보다 길면 '다른 길'로 보고 일찍 풀림."""
  from openpilot.selfdrive.carrot.k9_road_memory import dist_m
  from openpilot.selfdrive.carrot.k9_road_seed import SEED
  assert all(dist_m(e[0], e[1], e[7], e[8]) <= e[6] + 1.0 for e in SEED["C"])


def test_often_passed_stop_line_is_kept():
  m = RoadMemory('{"S":[[%f,%f,0,1.0,1,0,0],[36.0,127.0,0,1.0,2,0,0]]}' % (LAT0 + 1000 * DEG, LON0), seed={})
  drive(m, 700, 980, 14.0)
  assert max(m.p["S"], key=lambda e: e[4])[0] < 36.0 and m.dirty


def test_seed_tunnel():
  seed = {"T": [[LAT0 + 1000 * DEG, LON0, 0.0, 600.0, 0, 0, 0.0]]}
  m, on = RoadMemory(seed=seed), []
  for s in range(700, 1900, 2):
    m.update(0.1, x(s, 20.0))
    on.append((s, m.tunnel))
  t = [s for s, q in on if q]
  assert 880 < t[0] < 1000 and 1600 < t[-1] < 1800 and not m.p["T"]
  own = RoadMemory('{"T":[[%f,%f,0,300,5,0,0]]}' % (LAT0 + 1130 * DEG, LON0), seed=seed)
  drive(own, 850, 900, 20.0)
  assert len(own.near["T"]) == 1 and own.near["T"][0] is own.p["T"][0]


# ---- 발로 가르치기(12-27) ----
LONG = lambda s: 0.006 if 1000 <= s < 1200 else 0.0


def _slow_then_gas(m, gas_at=1090.0):
  """60으로 와서 커브에서 48까지 줄이고, gas_at부터 악셀로 60까지 올려 나감."""
  v = lambda s: 60 / 3.6 if s < 950 else (48 / 3.6 if s < gas_at else min(60.0, 48 + (s - gas_at) * 0.12) / 3.6)
  return drive(m, 0, 1400, v, k=LONG, brake=lambda s: 950 < s < 1020, gas=lambda s: gas_at <= s < 1210)


def test_teach_slow_then_speed_up_to_exit():
  m = RoadMemory(seed={})
  _slow_then_gas(m)
  e = m.p["C"][0]
  assert abs(e[3] - 48) < 1.0 and 80 < e[11] < 100 and 58 < e[12] <= 60.1 and e[13] > 1.2
  out = drive(RoadMemory(m.dumps(), seed={}), 0, 1400, 15.0, k=LONG)
  cap = lambda a, b: [c for s, c, w in out if a <= s < b]
  assert max(cap(1000, 1080)) < 50.0                              # 줄인 속도까지
  assert cap(1100, 1110)[0] < cap(1140, 1150)[0] < 60.2 and max(cap(1100, 1195)) <= 60.1   # 악셀 자리부터 올림, 나갈 때 속도까지만
  assert out[-1][1] == NONE


def test_teach_brake_replaces_at_once_and_gas_raises_by_ten():
  m = RoadMemory(seed={})
  drive(m, 0, 1300, 18.0, k=curve, cruise=False)
  drive(m, 0, 1300, 13.0, k=curve, brake=lambda s: 990 < s < 1050)
  assert len(m.p["C"]) == 1 and abs(m.p["C"][0][3] - 46.8) < 0.5 and m.p["C"][0][13] == 0.0
  m.skip.clear()
  drive(m, 0, 1300, 18.0, k=curve, gas=True)
  assert abs(m.p["C"][0][3] - 56.8) < 0.5 and m.p["C"][0][13] > 1.2     # 한 번에 10까지


def test_brake_for_lead_or_red_does_not_teach():
  for kw in (dict(lead_d=lambda s: 45.0), dict(light=1)):
    m = RoadMemory(seed={})
    drive(m, 0, 1300, 18.0, k=curve, cruise=False)
    drive(m, 0, 1300, 13.0, k=curve, brake=lambda s: 990 < s < 1050, m_stop=0, **kw)
    assert m.p["C"][0][3] > 54.0, kw                                # 바로 내리지 않고 예전처럼 반만 섞음


def test_same_curve_saved_twice_is_taught_together():
  m = RoadMemory(seed={})
  drive(m, 0, 1300, 15.0, k=curve, cruise=False)
  twin = list(m.p["C"][0]); twin[0] += 60 * DEG; twin[3], twin[6] = 45.0, twin[6] - 60
  m.p["C"].append(twin)
  drive(m, 0, 1300, 15.0, k=curve, gas=True)
  assert {round(e[3]) for e in m.p["C"]} == {54}


def test_lead_or_red_brake_then_gas_teaches_nothing():
  for kw in (dict(lead_d=lambda s: 45.0), dict(light=1)):
    m = RoadMemory(seed={})
    drive(m, 0, 1300, 18.0, k=curve, cruise=False)
    drive(m, 0, 1300, 13.0, k=curve, brake=lambda s: 990 < s < 1040, gas=lambda s: s >= 1040, m_stop=0, **kw)
    assert m.p["C"][0][3] > 54.0 and m.p["C"][0][13] == 0.0, kw


def test_gas_taps_and_cruise_gas_never_lower():
  m = RoadMemory(seed={})
  drive(m, 0, 1300, 18.0, k=curve, cruise=False)
  m.skip.clear()
  tap = drive(m, 0, 1300, 15.0, k=curve, gas=lambda s: int(s / 1.5) % 6 == 0)
  assert tap and m.p["C"][0][3] >= 59.0 and m.p["C"][0][13] == 0.0
  drive(m, 0, 1300, 15.0, k=curve, gas=lambda s: s > 1050)          # 크루즈가 느려서 밟은 악셀: 예전 값 아래로 안 내림
  assert m.p["C"][0][3] >= 59.0


def test_lift_uses_side_force_while_on_gas_only():
  m = RoadMemory(seed={})
  v = lambda s: max(13.0, 22.0 - max(0.0, s - 1000) * 0.12)          # 빠르게 들어와 급히 줄이고 나서 악셀
  drive(m, 0, 1400, v, k=LONG, brake=lambda s: 990 < s < 1090, gas=lambda s: s >= 1095, cruise=False)
  assert m.p["C"] and abs(m.p["C"][0][13]) < 1.0                     # 들어올 때의 큰 옆 힘은 쓰지 않음


def test_seed_value_also_limits_raise():
  m = RoadMemory(seed={"C": [_seed(48.0)["C"][0]]})
  drive(m, 0, 1300, 18.5, k=curve, gas=True)
  assert abs(m.p["C"][0][3] - 58.0) < 1.0


def test_short_gps_loss_in_curve_keeps_lift_then_expires():
  m = RoadMemory(seed={})
  drive(m, 0, 1300, 18.0, k=curve, gas=True)
  m2 = RoadMemory(m.dumps(), seed={})
  for s in range(600, 1040, 2):
    m2.update(0.1, x(s, 18.0, k=curve(s)))
  assert m2.lift
  bad = x(1040, 1.0, k=0.006, lat=0.0, lon=0.0)
  m2.update(0.1, bad)
  assert m2.lift
  for _ in range(25):
    m2.update(0.1, bad)
  assert not m2.lift and not m2.caps


def test_lift_side_follows_curve_side():
  for sg in (1, -1):
    m = RoadMemory(seed={})
    drive(m, 0, 1300, 18.0, k=curve, gas=True, k_sign=sg)
    assert m.p["C"][0][13] * sg > 1.2


def test_lift_only_near_taught_curve():
  m = RoadMemory(seed={})
  drive(m, 0, 1300, 18.0, k=curve, gas=True)
  assert m.p["C"][0][13] > 0
  m2, seen = RoadMemory(m.dumps(), seed={}), []
  for s in range(600, 1300, 2):
    m2.update(0.1, x(s, 20.0, k=curve(s)))
    if m2.lift:
      a, b, lat = m2.lift[0][0], m2.lift[0][1], abs(m2.lift[0][2])
      seen.append(s)
      assert abs(s + b - 1100) < 40 and lat <= 2.15
  assert seen and seen[0] > 690 and seen[-1] < 1140
  log_only = RoadMemory(m.dumps(), seed={})
  for s in range(600, 1300, 2):
    log_only.update(0.1, x(s, 20.0, k=curve(s), m_curve=1))
    assert log_only.lift == []                                    # 기록만(1)일 때는 올리지 않음


def test_old_saved_format_still_loads():
  d = '{"C":[[35.3,126.5,0,50.0,3,0,290,35.3026,126.5,0,100]]}'
  e = RoadMemory(d, seed={}).p["C"][0]
  assert len(e) == 14 and e[11:] == [-1.0, 0.0, 0.0]


def test_carrot_serv_lift_does_not_linger():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.carrot.carrot_serv import CarrotServ
  s = NS(k9RoadModes=(0, 0, 0, 0, 0), k9_curve_lift=((0.0, 50.0, 2.0),))
  CarrotServ._k9_road_memory(s, None, NS(), 0.0, False)
  assert s.k9_curve_lift == ()                                      # 꺼져 있으면
  s = NS(k9RoadModes=(2, 2, 2, 2, 2), k9_curve_lift=((0.0, 50.0, 2.0),))
  CarrotServ._k9_road_memory(s, None, NS(), 0.0, False)             # 읽다가 오류가 나도
  assert s.k9_road_log.startswith("ERR") and s.k9_curve_lift == ()


# ---- 길 굽음(R, 12-29) ----
def shape(m, s0=0, s1=1300, v=22.0, **kw):
  return drive(m, s0, s1, v, **{**dict(k=curve, m_shape=2), **kw})


def test_shape_learned_on_cruise_and_used_next_time():
  m = RoadMemory("", seed={})
  assert all(c == NONE for _, c, _ in shape(m))                   # 처음 지날 때는 안 줄임
  assert not m.p["C"] and len(m.p["R"]) == 1 and abs(m.p["R"][0][3] - math.sqrt(2.0 / 0.006) * 3.6) < 2.0
  m2 = RoadMemory(m.dumps(), seed={})
  out = shape(m2)
  first = next(s for s, c, w in out if c < 22 * 3.6)
  assert 700 < first < 960 and all(w == "R" for _, c, w in out if c < NONE)
  assert out[-1][1] == NONE and m2.p["R"][0][14] == 2


def test_shape_is_gentle_and_bounded_before_real_bend():
  m = RoadMemory("", seed={})
  shape(m, v=15.0, k=lambda s: 0.012 if 1000 <= s < 1060 else 0.0)  # 시속 46 커브
  assert 44.0 < m.p["R"][0][3] < 50.0
  out = shape(RoadMemory(m.dumps(), seed={}), k=0.0)
  caps = [min(c, 22 * 3.6) for _, c, _ in out]
  assert min(caps) >= 22 * 3.6 - 12.1 and min(caps) < 70.0         # 굽기 전에는 12까지만
  assert all(a - b <= 1.0 * 3.6 * 0.1 + 1e-6 for a, b in zip(caps, caps[1:]))
  assert out[-1][1] == NONE


def test_shape_released_when_camera_sees_straight_road():
  m = RoadMemory("", seed={})
  shape(m, v=20.0, k=lambda s: 0.010 if 1000 <= s < 1100 else 0.0)
  out = shape(RoadMemory(m.dumps(), seed={}), k=0.0, cam_k=0.0003)
  assert min(c for _, c, _ in out) < 80.0 and all(c == NONE for s, c, _ in out if s > 985)
  bend = shape(RoadMemory(m.dumps(), seed={}), k=lambda s: 0.010 if 1000 <= s < 1100 else 0.0, cam_k=0.009)
  assert min(c for s, c, _ in bend if 1005 < s < 1090) < 60.0


def test_shape_not_learned_from_turns_lane_changes_and_modes():
  for kw in (dict(blink=True), dict(turn=1, turn_d=20.0), dict(m_shape=0), dict(k=lambda s: 0.03 if 1000 <= s < 1050 else 0.0, v=9.0)):
    m = RoadMemory("", seed={})
    shape(m, **kw)
    assert not m.p["R"], kw
  m = RoadMemory("", seed={})
  shape(m)
  for kw in (dict(m_shape=1), dict(m_shape=0), dict(m_curve=0)):
    assert all(c == NONE for _, c, _ in shape(RoadMemory(m.dumps(), seed={}), **kw)), kw


def test_taught_curve_beats_shape():
  m = RoadMemory("", seed={})
  shape(m)
  shape(m, v=20.0, cruise=False)                                  # 직접 속도를 정함(시속 72)
  assert m.p["C"] and m.p["R"]
  out = shape(RoadMemory(m.dumps(), seed={}))
  assert {w for _, c, w in out if c < NONE} == {"C"}


def test_shape_other_road_and_ramp():
  m = RoadMemory("", seed={})
  fork = lambda s: max(0.0, 900.0 - s)
  shape(m, highway=True, turn=lambda s: 4 if s < 900 else 0, turn_d=fork)
  assert m.p["R"][0][5] == 4
  assert all(c == NONE for _, c, _ in shape(RoadMemory(m.dumps(), seed={}), highway=True, k=0.0))
  assert all(c == NONE for _, c, _ in shape(RoadMemory(m.dumps(), seed={}), hdg=180.0, k=0.0))


def test_shape_bad_data_and_limit():
  assert not RoadMemory('{"R":[[35,126,0,60,1,0,300],[35,126,0,900,1,0,300,35,126,0,100,1],["a"]]}', seed={}).p["R"]
  e = [35.0, 126.0, 0, 60.0, 1, 0, 300, 35.003, 126.0, 0, 100, 3]
  m = RoadMemory('{"R":[' + ",".join(str(e) for _ in range(700)) + "]}", seed={})
  assert len(m.p["R"]) == LIMITS["R"] and m.p["R"][0][14] == 3


def test_shipped_shape_seed_is_valid_and_slows_first_visit():
  from openpilot.selfdrive.carrot.k9_road_seed import SEED
  assert SEED["R"] and all(len(e) == 11 and 30.0 <= e[3] <= 100.0 and 60 <= e[6] <= 330 and e[5] in (0, 3, 4) for e in SEED["R"])
  s = {"R": [[LAT0 + 700 * DEG, LON0, 0, 60.0, 0, 0, 300, LAT0 + 1000 * DEG, LON0, 0, 100]]}
  out = shape(RoadMemory("", seed=s))
  assert min(c for s_, c, _ in out if s_ < 1000) < 75.0


def test_carrot_serv_shape_glue():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.carrot.carrot_serv import CarrotServ as C
  m = RoadMemory("", seed={})
  shape(m)

  class SM(dict):
    alive = {"longitudinalPlan": True, "carrotNavi": False, "radarState": True, "modelV2": True}
  me = NS(k9RoadModes=(2, 0, 0, 0, 0, 2), params=NS(get=lambda k: m.dumps().encode(), put_nonblocking=lambda k, v: None), autoCurveSpeedLowerLimit=30,
          vpPosPointLat=LAT0, vpPosPointLon=LON0, bearing=0.0, xTurnInfo=0, xDistToTurn=0, nRoadLimitSpeed=80)
  cs = NS(vEgo=22.0, steeringAngleDeg=0.0, gasPressed=False, brakePressed=False, leftBlinker=False, rightBlinker=False)
  md = NS(position=NS(x=[0.0, 30.0]), velocity=NS(x=[22.0, 22.0]), orientationRate=NS(z=[0.0, 0.13]))
  sm = SM(controlsState=NS(curvature=0.0), radarState=NS(leadOne=NS(status=False, dRel=0.0)), longitudinalPlan=NS(trafficState=0),
          carControl=NS(longActive=True), modelV2=md)
  for i in range(125):
    me.vpPosPointLat = LAT0 + (690 + 2.2 * i) * DEG
    cap, why = C._k9_road_memory(me, sm, cs, 1.0 + 0.1 * i, False)
  assert why == "R" and cap < 79.0 and not me.k9_road_log.startswith("ERR")


def seed_r(*rows):
  return {"R": [[LAT0 + a * DEG, LON0, 0, v, 0, 0, b - a, LAT0 + b * DEG, LON0, 0, 100] for a, b, v in rows]}


def test_shape_cut_holds_when_armed_slow_then_accelerating():
  v = lambda s: min(22.0, 11.0 + max(0.0, s - 700) * 0.1)
  out = [(s, c) for s, c, _ in shape(RoadMemory("", seed=seed_r((700, 1000, 45.0))), v=v, k=0.0)]
  assert all(c >= v(s) * 3.6 - 12.1 for s, c in out)


def test_shape_cut_does_not_add_up_over_curves():
  m, v, s, low = RoadMemory("", seed=seed_r((400, 700, 50.0), (550, 850, 50.0), (900, 1200, 50.0))), 27.8, 300.0, 1e9
  while s < 1500:                                                 # 차가 상한을 따라 실제로 느려짐
    cap, _ = m.update(0.1, x(s, v, m_shape=2))
    v = max(v - 0.12, min(cap / 3.6, v + 0.08, 27.8))
    low, s = min(low, v), s + v * 0.1
  assert low * 3.6 >= 100.0 - 12.5


def test_shape_cap_has_no_step_after_gps_loss():
  m, prev = RoadMemory("", seed=seed_r((700, 1000, 50.0))), None
  for i in range(130):
    s = 690 + 2.2 * i
    cap, _ = m.update(0.1, x(s, 22.0, m_shape=2, **({} if not 60 <= i < 75 else dict(lat=0.0, lon=0.0))))
    now = min(cap, 22 * 3.6)
    assert prev is None or prev - now <= 1.0 * 3.6 * 0.1 + 1e-6
    prev = now


def test_shape_not_on_highway_mainline_and_ramp_reloads():
  m = RoadMemory("", seed={})
  shape(m, s1=3300, k=lambda s: 0.006 if 3000 <= s < 3100 else 0.0, highway=True, limit=100)
  assert not m.p["R"]
  fork = lambda s: max(0.0, 1200.0 - s)
  shape(m, s1=1400, highway=True, turn=4, turn_d=fork)            # 분기점 전에 굽기 시작한 램프
  assert m.p["R"][0][9] < 0.0 and len(RoadMemory(m.dumps(), seed={}).p["R"]) == 1
