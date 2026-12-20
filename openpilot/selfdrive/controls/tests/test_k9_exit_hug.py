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
