from openpilot.selfdrive.controls.lib.desire_lib.edge_avoid import EdgeAvoider, EdgeConfig, EdgeInput

XS = [0.0, 100.0]


def step(e, n, v=5.0, obj_y=1.33, onc=(), road_ok=True, x0=15.0):
  st = []
  for i in range(n):
    x = x0 - v * 0.05 * i
    inp = EdgeInput(dt=0.05, v_ego=v, lat_active=True, lane_change_active=False, driver_steering=False,
                    leads=[(0.9, x, obj_y, 0.0)], radar=[(x, obj_y, 0.0)], left_line=(XS, [-1.75] * 2), right_line=(XS, [1.75] * 2),
                    lane_probs=(0.9, 0.9), center_road_ok=road_ok, oncoming=onc)
    e.update(inp)
    st.append(e.state)
  return st


def test_center_pass_needs_clear_oncoming_lane():
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  st = step(e, 30)
  assert 'centerwait' in st and st[-1] in ('center', 'centermove') and e.target.offset < -1.0      # 1초 뒤 시작, 왼쪽으로
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  st = step(e, 40, onc=((120.0, -3.5, -15.0),))
  assert 'center' not in st and 'centermove' not in st and e.offset_cmd == 0.0                       # 마주 오는 차: 기다림
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  assert all(s not in ('center', 'centermove', 'centerwait') for s in step(e, 40, road_ok=False))   # 고속도로 등: 하지 않음
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=False))
  assert all(s not in ('center', 'centermove', 'centerwait') for s in step(e, 40))                 # 끔
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  step(e, 30)
  step(e, 3, onc=((100.0, -3.5, -15.0),), x0=12.0)                                                    # 옆에 닿기 전 발견: 거둠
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


def test_center_pass_can_cross_fully_when_object_blocks_most_of_lane():
  # 물체가 차로 안쪽 깊이(차로 중심에서 0.2m) 있으면 차 전체가 중앙선을 넘어야 함 → 이제 허용(전엔 1.2m까지만 넘어 '막힘')
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  st = step(e, 30, obj_y=0.2)
  assert st[-1] in ('center', 'centermove') and e.target.offset < -2.0


def test_center_pass_works_at_50kph():
  # 12-19 진욱님: 시속 60 이하에서 작동. 시속 50, 물체 45m 앞, 마주 오는 차 없음 → 넘어가기 시작
  e = EdgeAvoider(EdgeConfig(mode=2, center_mode=True))
  st = step(e, 30, v=13.9, x0=45.0)
  assert st[-1] in ('center', 'centermove')


def test_centermove_speed_cap_parse():
  dl = "L:x |K9EV:centermove:R18m/+1.3:off-1.20:dk-0.50 |K9NOO:x"
  ox = float(dl.split(" |K9EV:centermove:", 1)[1].split("m/", 1)[0][1:])
  assert ox == 18.0
