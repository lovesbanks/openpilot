from openpilot.selfdrive.controls.lib.desire_lib.exit_hug import ExitHug

X = [0.0, 10.0, 30.0, 60.0]


def _lines(pos, width=3.5):
  # 차로 중심 기준 내 위치 pos(오른쪽 +) → 왼쪽·오른쪽 차선 y(오른쪽 +)
  return (X, [-width / 2 - pos] * 4), (X, [width / 2 - pos] * 4)


def _run(hug, side, pos=0.0, width=3.5, n=60, allowed=True, dist=250.0, v=22.0):
  dk = 0.0
  for _ in range(n):
    l, r = _lines(pos, width)
    dk = hug.update(0.05, v, side, dist, allowed, l, r, (0.9, 0.9))
  return dk


def test_moves_toward_exit_side_and_is_bounded():
  h = ExitHug(); h.mode = 2
  dk = _run(h, +1)
  assert h.offset_cmd == 0.30 or abs(h.offset_cmd - 0.30) < 1e-6
  assert dk < 0.0                               # 모듈 안 부호: 왼쪽 + → 오른쪽으로 가려면 음수(desire_helper가 뒤집어 넣음)
  assert abs(dk) * 22.0 * 22.0 <= 0.3 + 1e-9    # 옆 방향 가속 상한
  h2 = ExitHug(); h2.mode = 2
  assert _run(h2, -1) > 0.0


def test_stops_at_target_position_and_keeps_margin_in_narrow_lane():
  h = ExitHug(); h.mode = 2
  _run(h, +1, pos=0.0)
  near = _run(h, +1, pos=0.30, n=1)             # 목표 위치에 있으면 보정이 거의 없음(적분분만)
  assert abs(near) < abs(_run(ExitHug.__new__(ExitHug) if False else h, +1, pos=0.0, n=1))
  n = ExitHug(); n.mode = 2
  _run(n, +1, width=3.0)                        # 폭 3.0m: 여유 = 1.5 - 0.95 - 0.45 = 0.10
  assert abs(n.offset_cmd - 0.10) < 1e-6
  z = ExitHug(); z.mode = 2
  assert _run(z, +1, width=2.9) == 0.0 and z.offset_cmd == 0.0     # 너무 좁으면 안 붙음


def test_releases_at_once_and_log_only_mode():
  h = ExitHug(); h.mode = 2
  _run(h, +1)
  assert _run(h, +1, n=1, allowed=False) == 0.0 and h.offset_cmd == 0.0     # 핸들 힘·옆 차·차선변경 시작 → 즉시 0
  for kw in ({"dist": 400.0}, {"dist": 30.0}, {"v": 10.0}, {"side": 0}):
    g = ExitHug(); g.mode = 2
    side = kw.pop("side", +1)
    assert _run(g, side, **kw) == 0.0
  m = ExitHug(); m.mode = 1
  assert _run(m, +1) == 0.0 and m.offset_cmd > 0.0 and m.log().startswith("K9HUG:R")


def test_guards_overshoot_and_wrong_way():
  h = ExitHug(); h.mode = 2
  _run(h, +1, pos=0.0, n=40)
  assert _run(h, +1, pos=0.45, n=1) == 0.0                   # 목표(0.30)보다 12cm 넘게 붙음 → 보정 0
  w = ExitHug(); w.mode = 2
  _run(w, +1, pos=0.0, n=20)
  assert _run(w, +1, pos=-0.20, n=60) == 0.0 and w.fault     # 3초 뒤에도 반대로 20cm → 끔
  assert _run(w, +1, pos=0.0, n=20) == 0.0                   # 같은 분기에서는 계속 끔
  _run(w, 0, n=1)                                            # 분기 구간을 벗어나면 풀림
  assert _run(w, +1, pos=0.0, n=20) != 0.0


# 12-23 진욱님: 왼쪽 Y자 분기는 300~400m 전부터 왼쪽으로, 톨게이트 직후 200~300m 분기는 안내가 뜨는 즉시
def _split_lines(left_gap, width):
  # 내 위치에서 왼쪽 차선까지 left_gap, 두 차선 폭 width
  return (X, [-left_gap] * 4), (X, [width - left_gap] * 4)


def test_left_starts_at_400m_and_low_speed():
  h = ExitHug(); h.mode = 2
  assert _run(h, -1, dist=390.0) > 0.0 and h.offset_cmd < -0.29
  assert _run(ExitHug(), +1, dist=390.0) == 0.0                 # 오른쪽은 전과 같음(350m)
  t = ExitHug(); t.mode = 2
  assert _run(t, -1, dist=220.0, v=10.0) > 0.0                  # 톨게이트 직후: 시속 36, 220m에서 처음 떠도 바로
  r = ExitHug(); r.mode = 2
  assert _run(r, +1, dist=220.0, v=10.0) == 0.0


def test_left_split_follows_left_line():
  h = ExitHug(); h.mode = 2
  _run(h, -1, pos=-0.28, dist=150.0)
  dk = 0.0
  for k in range(21):                                           # 차로가 3.5 → 5.2m로 서서히 넓어지며 왼쪽 차선에서 멀어짐
    l, r = _split_lines(1.47 + 0.63 * k / 20, 3.5 + 1.7 * k / 20)
    dk = h.update(0.05, 22.0, -1, 60.0, True, l, r, (0.9, 0.9))
  assert h.split and dk > 0.0 and ":Y" in h.log()               # 왼쪽으로
  assert abs(dk) * 22.0 ** 2 <= 0.3 + 1e-9
  assert h.update(0.05, 22.0, -1, 20.0, True, l, r, (0.9, 0.9)) > 0.0    # 40m 안쪽에서도 갈라지는 동안은 이어 감
  assert h.update(0.05, 22.0, -1, 20.0, False, l, r, (0.9, 0.9)) == 0.0  # 핸들 힘·옆 차 → 즉시 0


def test_split_needs_normal_lane_first_and_left_only():
  l, r = _split_lines(2.1, 5.2)
  for side in (-1, +1):
    h = ExitHug(); h.mode = 2
    for _ in range(40):                                         # 처음부터 넓은 곳(톨게이트 광장): 기준으로 삼지 않음
      assert h.update(0.05, 22.0, side, 150.0, True, l, r, (0.9, 0.9)) == 0.0
  g = ExitHug(); g.mode = 2
  _run(g, +1, dist=150.0)
  assert g.offset_cmd > 0.29
  g.update(0.05, 22.0, +1, 100.0, True, l, r, (0.9, 0.9))
  assert not g.split and g.goal == 0.0


def test_split_gives_up_when_car_takes_right_branch():
  h = ExitHug(); h.mode = 2
  _run(h, -1, pos=-0.28, dist=150.0)
  for k in range(100):
    l, r = _split_lines(1.47 + 0.02 * k, 3.5 + 0.03 * k)
    dk = h.update(0.05, 22.0, -1, 60.0, True, l, r, (0.9, 0.9))
    assert abs(dk) * 22.0 ** 2 <= 0.3 + 1e-9
    if h.fault:
      break
  assert h.fault and dk == 0.0


def test_left_line_jump_to_next_lane_is_not_a_split():
  """카메라가 왼쪽 차선을 한 차로 바깥 줄로 잘못 잡으면(폭 3.5 → 7.0) 바로 0이고, 그 뒤에도 왼쪽으로 가지 않는다."""
  for steps in (1, 5, 10):                                      # 한 번에, 또는 0.25~0.5초에 걸쳐 튀는 경우
    h = ExitHug(); h.mode = 2
    _run(h, -1, pos=-0.28, dist=200.0)
    out = []
    for k in range(80):
      f = min(1.0, (k + 1) / steps)
      l, r = _split_lines(1.47 + 3.5 * f, 3.5 + 3.5 * f)
      out.append(h.update(0.05, 25.0, -1, 150.0, True, l, r, (0.9, 0.9)))
    assert max(out) <= 0.0 and not h.split


def test_split_follow_time_is_capped():
  h = ExitHug(); h.mode = 2
  _run(h, -1, pos=-0.28, dist=300.0)
  n = 0
  for k in range(400):
    w = min(5.2, 3.5 + 0.05 * k)
    l, r = _split_lines(1.47, w)
    h.update(0.05, 22.0, -1, 100.0, True, l, r, (0.9, 0.9))
    n += h.split
  assert 90 <= n <= 101                                         # 5초


def test_fault_does_not_carry_to_next_fork():
  w = ExitHug(); w.mode = 2
  _run(w, +1, pos=0.0, n=20, dist=60.0)
  _run(w, +1, pos=-0.20, n=60, dist=60.0)
  assert w.fault
  assert _run(w, -1, dist=60.0, pos=0.0) > 0.0 and _run(w, +1, dist=60.0, pos=0.0) < 0.0 and not w.fault   # 쪽이 바로 바뀌어도
  assert _run(w, +1, dist=300.0) != 0.0                         # 거리가 갑자기 늘어남 = 다음 분기
