"""12-25 진욱님 '추월 후 2차로 복귀 규칙'."""
from openpilot.selfdrive.controls.lib.desire_lib.k9_passed_car import PassedCar
from openpilot.selfdrive.controls.lib.desire_lib.k9_return_rule import ReturnFront, front_car, set_speed_ms

DT, K = 0.05, 1 / 3.6


def feed(r, front, sec, v_set=105 * K):
  return [r.update(DT, v_set, front) for _ in range(int(round(sec / DT)))]


def test_set_speed_uses_real_speed():
  assert abs(set_speed_ms(110, 100 * K, 104.7 * K) / K - 105.06) < 0.1
  assert abs(set_speed_ms(110, 100 * K, 0.0) / K - 105.06) < 0.1          # 계기판 값이 없으면 기록의 비율


def test_front_slow_keeps_passing_fast_or_none_returns():
  r = ReturnFront()
  assert all(feed(r, None, 2.8)) and not feed(r, None, 1.0)[-1]           # 앞차 없음: 3초 뒤 복귀
  assert feed(r, (100.0, 87 * K), 0.1)[0] and all(feed(r, (100.0, 87 * K), 10))   # 느린 차: 바로 멈추고 계속 추월
  assert all(feed(r, (100.0, 106 * K), 2.8)) and not feed(r, (100.0, 106 * K), 1.0)[-1]   # 설정과 같거나 빠름: 3초 뒤 복귀


def test_flicker_does_not_flip():
  r = ReturnFront()
  feed(r, (80.0, 95 * K), 5)
  for _ in range(20):                                                    # 1초씩 번갈아 흔들림
    assert all(feed(r, (80.0, 106 * K), 1.0)) and all(feed(r, (80.0, 95 * K), 1.0))
  r2 = ReturnFront()
  feed(r2, (80.0, 107 * K), 5)
  assert not any(feed(r2, (80.0, 103.5 * K), 10))                         # 설정보다 1.5 느림: 앞 판단(복귀) 유지


def test_front_car_selection():
  v = 104 * K
  assert front_car(v, [], [(106.0, 87 * K, 0.2)]) == (106.0, 87 * K)      # 로그 857초: 멀리서는 '앞차'로 잡힘
  assert front_car(v, [], [(40.0, 87 * K, 0.2)]) is None                  # 가까운 내 차로 앞차
  assert front_car(v, [(70.0, 90 * K)], [(106.0, 87 * K, 0.0)])[0] == 70.0
  assert front_car(v, [(30.0, 0.0), (180.0, 80 * K)], []) is None         # 멈춘 물체, 너무 멂


def pass_car(p, v, va, sec=6.0):
  """d=15m에서 1.5m까지 앞지르고 사라짐."""
  d = 15.0
  while d > 1.5:
    p.update(DT, v, [(d, -3.5, va - v)])
    d += (va - v) * DT
  for _ in range(int(sec / DT)):
    p.update(DT, v, [])


def test_rear_gap_grows_with_time_and_never_times_out():
  v = 104 * K
  p = PassedCar()
  pass_car(p, v, v - 15 * K, 0.5)
  n = 0
  while p.return_block(v):
    p.update(DT, v, [])
    n += 1
    assert n < 40 / DT
  assert 15.0 < n * DT < 22.0                                             # 시속 15 차이: 46m + 1.5m/초
  p = PassedCar()
  pass_car(p, v, v - 3 * K, 60.0)                                         # 속도가 거의 같음: 1분이 지나도 막음(전에는 25초면 잊음)
  assert p.return_block(v)


def test_rear_car_closing_blocks_and_lane_change_clears():
  v = 104 * K
  p = PassedCar()
  pass_car(p, v, v - 20 * K, 25.0)
  assert not p.return_block(v)
  for _ in range(int(10 / DT)):
    p.update(DT, 70 * K, [])                                              # 내가 느려져 그 차가 다가옴
  assert p.return_block(70 * K)
  p.forget_past()
  assert not p.return_block(70 * K)
  assert p.return_block(float('nan'))


def test_blip_does_not_erase_a_remembered_car():
  """교차검증(12-25): 26초 지난 차가 레이더에 0.2초 다시 보였다 사라져도 계속 기억."""
  v = 104 * K
  p = PassedCar()
  pass_car(p, v, v - 1 * K, 26.0)
  p.ghosts = []
  p.past[0]["d"] = 6.0
  for _ in range(4):
    p.update(DT, v, [(6.0, -3.4, -1 * K)])
  for _ in range(int(3 / DT)):
    p.update(DT, v, [])
  assert p.return_block(v)


def test_automatic_return_sees_stopped_cars_far_ahead():
  """교차검증(12-27): 오른쪽 차로 120m 앞 멈춘 차 쪽으로 스스로 들어가던 것."""
  from openpilot.selfdrive.controls.lib.desire_lib.k9_return_rule import SlowRight
  def go(sec, *objs):
    s = SlowRight()
    return [s.update(0.05, objs) for _ in range(int(sec / 0.05))][-1]
  assert go(1.0, (120.0, -27.8, 3.5)) and go(1.0, (120.0, -22.8, 3.0))
  assert not go(1.0, (120.0, -27.8, 7.5))        # 길 밖 가드레일·표지판
  assert not go(1.0, (120.0, -27.8, 0.3))        # 내 차로
  assert not go(1.0, (120.0, -5.0, 3.5))         # 조금 느린 차는 '그 차까지 추월' 규칙이 봄
  assert not go(0.1, (120.0, -27.8, 3.5))       # 한순간 헛것
  s = SlowRight()
  for _ in range(10):
    s.update(0.05, [(120.0, -27.8, 3.5)])
  assert s.update(0.05, [])                      # 잠깐 놓쳐도 1.5초 이어 감
