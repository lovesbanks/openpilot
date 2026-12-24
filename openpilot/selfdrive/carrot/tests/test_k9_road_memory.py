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

