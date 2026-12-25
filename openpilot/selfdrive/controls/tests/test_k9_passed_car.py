from openpilot.selfdrive.controls.lib.desire_lib.k9_passed_car import PassedCar

DT = 0.05


def run(p, v_ego, seq):
  return [p.update(DT, v_ego, objs) for objs in seq]


def test_log_00000204_passed_car_blocks_until_far_behind():
  """시속 104, 오른쪽 차를 시속 15(4.2m/s) 차이로 앞지름. 1.6m에서 사라진 뒤 2.1초(자동 복귀가 실제로 시작한 때)에는 막혀 있어야 한다."""
  p, v = PassedCar(), 29.0
  d, seq = 24.0, []
  while d > 1.6:
    seq.append([(d, -3.5, -4.2)])
    d -= 4.2 * DT
  assert not any(run(p, v, seq))
  out = run(p, v, [[]] * int(20 / DT))
  assert all(out[:int(2.1 / DT)])
  clear = out.index(False) * DT
  assert 10.0 < clear < 13.0         # 내 차 5 + 상대 12 + 간격 29(1초) = 46m 뒤 → 약 11초
  assert not any(out[out.index(False):])


def test_guardrail_and_glitches_are_not_remembered():
  p, v = PassedCar(), 29.0
  assert not any(run(p, v, [[(d, -5.0, -29.0)] for d in (20, 15, 10, 5, 1)] + [[]] * 40))   # 서 있는 물체
  assert not any(run(p, v, [[(3.0, -3.5, -4.0)]] * 3 + [[]] * 40))                           # 0.15초만 보인 것
  assert not any(run(p, v, [[(10.0, 3.5, 3.0)]] * 20 + [[]] * 40))                            # 나보다 빠른 차(앞으로 감)


def test_far_lost_car_is_not_remembered_and_seen_car_is_left_to_existing_checks():
  p, v = PassedCar(), 29.0
  assert not any(run(p, v, [[(60.0, -3.5, -4.0)]] * 20 + [[]] * 40))
  assert not any(run(p, v, [[(10.0, -3.5, -4.0)]] * 40))


def test_same_speed_car_releases_after_hold_max():
  p, v = PassedCar(), 29.0
  run(p, v, [[(2.0, -3.5, -0.1)]] * 20)
  out = run(p, v, [[]] * int(30 / DT))
  assert all(out[:int(24 / DT)]) and not out[-1]


def test_last_sample_spike_does_not_change_speed():
  """로그: 사라지기 직전 한 번 +28km/h로 튐. 그 값으로 '앞으로 가는 차'라고 보면 안 됨."""
  p, v = PassedCar(), 29.0
  run(p, v, [[(5.0 - 0.2 * i, -3.5, -4.2)] for i in range(15)] + [[(1.8, -3.5, 7.8)]])
  assert p.update(DT, v, [])


def test_other_car_appearing_does_not_erase_memory():
  """교차검증(12-25): 화물차 줄. A가 옆에 있는 동안 앞쪽에 다른 차 B가 보였다 사라져도 A를 잊으면 안 됨."""
  p, v = PassedCar(), 29.0
  run(p, v, [[(5.0 - 0.2 * i, -3.5, -4.0)] for i in range(18)])
  assert all(run(p, v, [[]] * 20))                                  # A: 1초 뒤 약 -3m
  out = run(p, v, [[(22.0 + 0.1 * i, -3.5, 2.0)] for i in range(20)] + [[]] * 40)
  assert all(out)


def test_flickering_track_is_still_remembered():
  """교차검증: 0.4초마다 한 번씩 끊기는 차도 사라지면 기억."""
  p, v = PassedCar(), 29.0
  seq, d = [], 12.0
  for i in range(50):
    seq.append([] if i % 8 == 7 else [(d, -3.5, -4.2)])
    d -= 4.2 * DT
  run(p, v, seq)
  assert all(run(p, v, [[]] * 40)[8:])


def test_ego_slowing_keeps_block():
  """교차검증: 앞지른 뒤 내가 느려지면 그 차는 다시 옆으로 옴 — 풀리면 안 됨."""
  p = PassedCar()
  run(p, 29.0, [[(5.0 - 0.2 * i, -3.5, -4.2)] for i in range(18)])
  run(p, 29.0, [[]] * int(6 / DT))
  out = run(p, 23.0, [[]] * int(15 / DT))            # 상대 차(24.8m/s)보다 느려짐
  assert all(out)


def test_car_leaving_far_ahead_is_not_remembered():
  """교차검증: 같은 속도 차가 25m 밖으로 멀어지는 것은 사라진 것이 아님."""
  p, v = PassedCar(), 29.0
  assert not any(run(p, v, [[(24.0 + 0.05 * i, -3.5, 1.0)] for i in range(60)]))


def test_slow_car_ahead_keeps_pass_lane():
  """12-25 진욱님, 로그 00000204 857초: 시속 104, 106m 앞 시속 87 → 30초 안에 따라잡음 → 복귀하지 않음."""
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.controls.lib.desire_lib.lead_avoid import slow_ahead, AvoidConfig
  c = AvoidConfig()
  assert slow_ahead(NS(v_ego=104 / 3.6, ret_slow_drel=106.0, ret_slow_vlead=87 / 3.6), c)
  assert slow_ahead(NS(v_ego=104 / 3.6, ret_slow_drel=60.0, ret_slow_vlead=97 / 3.6), c)       # 80m 안의 느린 차
  assert not slow_ahead(NS(v_ego=104 / 3.6, ret_slow_drel=150.0, ret_slow_vlead=97 / 3.6), c)  # 멀고 속도 차이 작음
  assert not slow_ahead(NS(v_ego=104 / 3.6, ret_slow_drel=60.0, ret_slow_vlead=102 / 3.6), c)  # 거의 같은 속도
  assert not slow_ahead(NS(v_ego=104 / 3.6, ret_slow_drel=0.0, ret_slow_vlead=0.0), c)
  assert not slow_ahead(NS(v_ego=104 / 3.6, ret_slow_drel=230.0, ret_slow_vlead=60 / 3.6), c)  # 200m 밖


def test_ghost_blip_keeps_memory():
  """교차검증(12-25): 사라진 차가 0.5초 뒤 두 번 다시 보였다 사라져도 계속 막음."""
  p, v = PassedCar(), 29.0
  run(p, v, [[(8.0 - 0.2 * i, -3.5, -4.0)] for i in range(20)])
  assert all(run(p, v, [[]] * 10))
  out = run(p, v, [[(2.0, -3.5, -4.0)]] * 2 + [[]] * 60)
  assert all(out[2:])


def test_driver_blinker_uses_short_distance():
  """12-25 로그 00000206 542초: 사라진 지 4.4초(약 -20m)에는 아직 막고, 6초쯤이면 풀림. 스스로 옮길 때는 11초."""
  p, v = PassedCar(), 28.6
  run(p, v, [[(5.0 - 0.21 * i, -3.0, -4.2)] for i in range(20)])
  full, near = [], []
  for _ in range(int(14 / DT)):
    full.append(p.update(DT, v, []))
    near.append(p.near(v))
  assert all(near[:int(4 / DT)]) and 5.0 < near.index(False) * DT < 7.0
  assert 10.0 < full.index(False) * DT < 13.0


def _cross(frames, sec=0.5):
  from openpilot.selfdrive.controls.lib.desire_lib.k9_passed_car import HandCross
  x = HandCross()
  return [r for f in frames for _ in range(round(sec / 0.05)) for r in [x.update(0.05, *f)] if r]


def test_hand_cross():
  mid, end_l, end_r = (-1.7, 1.7, .9, .9), (-0.3, 3.0, .05, .03), (-3.0, 0.3, .05, .03)
  assert _cross([mid, end_l, (-3.1, 0.2, .8, .9), (-1.8, 1.5, .9, .9)]) == [-1]      # 넘는 동안은 줄 믿음이 낮음
  assert _cross([mid, end_r, (-0.2, 3.1, .9, .9), (-1.8, 1.5, .9, .9)]) == [1]
  assert _cross([mid, end_l, mid]) == []                                             # 선에 붙었다 돌아옴
  assert _cross([mid, (-3.1, 0.2, .9, .9), mid]) == []                               # 바뀌기 전 모습이 없음
  assert _cross([end_l] + [mid] * 4 + [(-3.1, 0.2, .9, .9)]) == []                   # 1.5초 넘게 지남
  assert _cross([mid, end_l, (-3.1, 0.2, .1, .1)]) == []                             # 넘은 뒤에도 줄이 안 보이면 인정 안 함


def test_crossed_into_forgets_only_guessed_cars():
  z = PassedCar()
  for _ in range(40):
    z.update(0.05, 14.0, [(6.0, 3.3, -1.0)])
  for _ in range(45):
    assert z.update(0.05, 14.0, [])
  past = len(z.past)
  assert z.ghosts and past
  z.crossed_into()
  r = [z.update(0.05, 14.0, []) for _ in range(70)]
  assert all(r[:58]) and not any(r[61:]) and len(z.past) == past      # 3초는 그대로 막고 그 뒤 잊음. 복귀용 기억은 남음


def test_crossed_into_keeps_cars_lost_after_the_crossing():
  z = PassedCar()
  z.crossed_into()
  for _ in range(20):
    z.update(0.05, 14.0, [(6.0, 3.3, -1.0)])
  assert all(z.update(0.05, 14.0, []) for _ in range(80))             # 넘은 뒤 새 옆 차로에서 사라진 차는 계속 막음


def test_out_and_back_keeps_the_car_beside():
  """교차검증(12-25): 왼쪽으로 넘었다 2초 뒤 돌아옴. 양쪽 다 원래 옆 차로의 차라 지우지 않음."""
  left, right = PassedCar(), PassedCar()
  for z in (left, right):
    for _ in range(40):
      z.update(0.05, 14.0, [(3.0, 3.3, -0.6)])
    for _ in range(20):
      z.update(0.05, 14.0, [])
  left.crossed_into()
  right.crossed_away()
  for _ in range(40):
    assert left.update(0.05, 14.0, []) and right.update(0.05, 14.0, [])
  right.crossed_into()
  left.crossed_away()
  assert all(left.update(0.05, 14.0, []) and right.update(0.05, 14.0, []) for _ in range(120))
