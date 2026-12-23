import math

from openpilot.selfdrive.controls.lib.desire_lib.edge_avoid import EdgeAvoider, EdgeConfig, EdgeInput

XS = [0.0, 100.0]


def step(e, n, v=4.3, obj_y=2.1, onc=(), road_ok=True, x0=22.0, busy=(False, False)):
  st = []
  for i in range(n):
    x = x0 - v * 0.05 * i
    inp = EdgeInput(dt=0.05, v_ego=v, lat_active=True, lane_change_active=False, driver_steering=False,
                    leads=[(0.9, x, obj_y, 0.0)], radar=[(x, obj_y, 0.0)], left_line=(XS, [-1.75] * 2), right_line=(XS, [1.75] * 2),
                    lane_probs=(0.9, 0.9), center_road_ok=road_ok, oncoming=onc, side_busy=busy)
    e.update(inp)
    st.append(e.state)
  return st


def test_center_pass_needs_clear_oncoming_lane():
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  st = step(e, 30)
  assert 'centerwait' in st and st[-1] in ('center', 'centermove') and e.target.offset < -0.9      # 1초 뒤 시작, 왼쪽으로
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  st = step(e, 40, onc=((120.0, -3.5, -15.0),))
  assert 'center' not in st and 'centermove' not in st and e.offset_cmd == 0.0                       # 마주 오는 차: 기다림
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  assert all(s not in ('center', 'centermove', 'centerwait') for s in step(e, 40, road_ok=False))   # 고속도로 등: 하지 않음
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=False))
  assert all(s not in ('center', 'centermove', 'centerwait') for s in step(e, 40))                 # 끔
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  step(e, 30)
  step(e, 3, onc=((100.0, -3.5, -15.0),), x0=15.3)                                                    # 옆에 닿기 전 발견: 거둠
  assert e.state == 'centerwait' and not e.target.center_go
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  assert all(s not in ('center', 'centermove') for s in step(e, 40, v=19.5, x0=60.0))             # 시속 70: 시작 안 함(상한 60)


def test_center_pass_with_far_oncoming_when_time_is_enough():
  # K9(12-19 진욱님): 마주 오는 차가 보여도 넘어갔다 돌아올 시간 + 3초 여유가 있으면 넘어감
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  st = step(e, 30, onc=((200.0, -3.5, -8.0),))          # 200m 앞, 시속 29로 다가옴 → 만나기까지 약 15초
  assert st[-1] in ('center', 'centermove')
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  st = step(e, 40, onc=((60.0, -3.5, -8.0),))           # 60m 앞 → 약 5초 → 기다림
  assert 'center' not in st and 'centermove' not in st


def test_crossing_is_limited_so_camera_keeps_my_lane():
  # 12-24 교차검증: 차 중심이 선에 가까워지면 카메라가 옆 차로를 내 차로로 바꿔 봄 → 선은 25cm까지만 밟고, 더 막은 차는 '막힘'(운전자가 피함)
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  step(e, 35, obj_y=1.9)
  assert e.state in ('center', 'centermove') and -1.06 < e.target.offset < -0.9
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  assert step(e, 35, obj_y=1.3)[-1] == 'blocked' and e.offset_cmd == 0.0


def sim(v0, x0=110.0, obj=1.33, see=90.0, onc=None, onc_v=70.0, half=1.75):
  """닫힌 고리 가상 주행: 판단부가 낸 조향·속도 상한대로 차가 움직이고, 모델은 차를 차로 가운데로 되돌리려 함."""
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  gx = [2.0 * i for i in range(91)]
  v, x, p, psi, t, vmax, gap, onc_gap = v0 / 3.6, x0, 0.0, 0.0, 0.0, 0.0, 9.0, 9.0
  while t < 40.0 and x > -14.0:
    vis = 0 < x < see
    onc_l = ((onc, -half * 2 - p, -onc_v / 3.6),) if onc is not None and 0 < onc < 160 else ()
    dk = e.update(EdgeInput(dt=0.05, v_ego=v, lat_active=True, lane_change_active=False, driver_steering=False,
                            leads=[(0.9, x, obj - p, 0.0)] if vis else [], radar=[(x, obj - p, 0.0)] if vis else [],
                            left_line=(gx, [-half - p] * 91), right_line=(gx, [half - p] * 91), lane_probs=(0.9, 0.9),
                            center_road_ok=True, oncoming=onc_l, slow_road=True))
    cap = v0 / 3.6 if e.cap_v is None else e.cap_v
    if e.state not in ('center', 'centermove', 'nudge') and vis and obj < 1.6:
      cap = min(cap, math.sqrt(5.0 * max(x - 6.0, 0.0)))         # 정지 판단(k9_stop_obstacle)
    v = max(0.0, v + max(-3.5, min(1.2, (cap - v) * 1.5)) * 0.05)
    ll = max(10.0, 3.0 * v)
    psi += v * max(-0.15, min(0.15, 2.0 * (-p - psi * ll) / ll ** 2 - dk)) * 0.05
    p += v * psi * 0.05
    x -= v * 0.05
    t += 0.05
    if -9.5 < x < 0.0:
      gap, vmax = min(gap, obj - 0.95 - (p + 0.95)), max(vmax, v * 3.6)
    if onc is not None:
      onc -= (v + onc_v / 3.6) * 0.05
      if -5.0 < onc < 3.0:
        onc_gap = min(onc_gap, (p - 0.95) - (-half * 2 + 0.95))
  return x <= -14.0, gap, vmax, onc_gap


def test_center_pass_at_50kph_with_wide_gap():
  # 12-24 진욱님: 시속 50, 넉넉히. 곧고 비어 있으면 1m 넘게 띄워 시속 50으로, 1.2m를 못 띄우면 시속 35쯤으로
  for obj, g, v0, v1 in ((2.6, 1.2, 48.0, 51.0), (2.2, 1.05, 45.0, 51.0), (1.95, 0.8, 30.0, 40.0)):
    ok, gap, v, _ = sim(50.0, obj=obj)
    assert ok and gap > g and v0 < v < v1, (obj, gap, v)


def test_center_pass_never_touches_with_oncoming_car():
  for obj in (2.3, 2.1, 1.9):
    for v0 in (30.0, 50.0):
      for onc in range(100, 620, 40):
        _, gap, _, onc_gap = sim(v0, obj=obj, onc=float(onc))
        assert gap > 0.4 and onc_gap > 0.6, (obj, v0, onc, gap, onc_gap)


def test_wide_block_waits_behind_and_leaves_when_it_moves():
  for obj in (1.5, 0.8, 0.0):
    assert not sim(50.0, obj=obj)[0]
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  XG = [0.0, 100.0]
  def tick(v, x, seen):
    e.update(EdgeInput(dt=0.05, v_ego=v, lat_active=True, lane_change_active=False, driver_steering=False,
                       leads=[(0.9, x, 0.0, 0.0)] if seen else [], radar=[(x, 0.0, 0.0)] if seen else [], left_line=(XG, [-1.75] * 2),
                       right_line=(XG, [1.75] * 2), lane_probs=(0.9, 0.9), center_road_ok=True, slow_road=True))
  for i in range(30):
    tick(6.0, 20.0 - 0.3 * i, True)
  for _ in range(100):
    tick(0.0, 11.0, True)
  assert e.state == 'blocked' and e.cap_v is not None
  for _ in range(40):
    tick(0.0, 11.0, False)                               # 떠남: 서 있어도 2초 안에 놓아줌
  assert e.target is None and e.cap_v is None


def test_lane_renumber_drops_offset():
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  step(e, 40)
  assert e.offset_cmd < -0.1
  e.update(EdgeInput(dt=0.05, v_ego=4.3, lat_active=True, lane_change_active=False, driver_steering=False, leads=[], radar=[],
                     left_line=(XS, [-5.25] * 2), right_line=(XS, [-1.75] * 2), lane_probs=(0.9, 0.9), center_road_ok=True))
  assert e.target is None and e.offset_cmd == 0.0 and e.dk == 0.0


def test_center_pass_only_on_straight_road_and_real_center_line():
  def run(left, onc=()):
    e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
    for i in range(40):
      x = 22.0 - 0.215 * i
      yl = left(x)
      e.update(EdgeInput(dt=0.05, v_ego=4.3, lat_active=True, lane_change_active=False, driver_steering=False,
                         leads=[(0.9, x, yl + 3.85, 0.0)], radar=[(x, yl + 3.85, 0.0)], left_line=(GX, [left(d) for d in GX]),
                         right_line=(GX, [left(d) + 3.5 for d in GX]), lane_probs=(0.9, 0.9), center_road_ok=True, oncoming=onc))
    return e
  GX = [2.0 * i for i in range(91)]
  assert run(lambda d: -1.75).target.center_go
  bend = run(lambda d: -1.75 + d * d / 400.0)                          # 반경 200m
  assert bend.center_why == 'curve' and not bend.target.center_go
  e = run(lambda d: -1.75 + d * d / 2000.0, onc=((120.0, 3.5, -15.0),))   # 반경 1000m: 휜 만큼 옮겨서 마주 오는 차를 봄
  assert e.onc_near == 120.0 and not e.target.center_go
  e = run(lambda d: -1.75, onc=((40.0, -3.5, 10.0),))                  # 왼쪽 차로 차가 같은 방향: 중앙선이 아님
  assert e.center_why == 'same' and not e.target.center_go


def test_wider_gap_and_side_car():
  def off(**kw):
    e = EdgeAvoider(EdgeConfig(mode=2))
    step(e, 20, v=13.9, x0=60.0, obj_y=2.6, **kw)
    return e.target.offset
  assert off() < -0.7                                    # 넉넉히(전에는 약 -0.6)
  assert off() < off(busy=(True, False)) < 0             # 왼쪽에 차가 있으면 덜 비키고 선에서 15cm 띄움
  assert off(busy=(True, False)) >= -0.65 - 1e-6


def test_speed_cap_log_is_parsed_like_carrot_serv():
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  step(e, 32)
  assert e.state in ('center', 'centermove')
  dl = "L:x |" + e.log() + " |K9NOO:x"
  cap = float(dl.split(" |K9EV:center", 1)[1].split(" |", 1)[0].split(":cap", 1)[1].split(":", 1)[0])
  assert abs(cap - e.cap_v * 3.6) <= 0.5 and 0.0 <= cap <= 50.0
