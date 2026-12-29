"""12-25 진욱님 "서행에서 중앙 유지 못 함": 저속 차로 중앙 잡기(K9LowCenter)."""
import math
from openpilot.selfdrive.controls.lib.k9_low_center import K_MAX, K_RATE, LowCenter

DT = 0.05
X = [192.0 * (i / 32) ** 2 for i in range(33)]


def step(c, n=1, v=5.0, off=0.0, psi=0.0, road=0.0, w=3.4, model_k=None, path=None, probs=(0.9, 0.9), lat=True, busy=False, hand=False, side=(), w_far=None, std=0.1):
  """off: 차가 가운데보다 오른쪽(+, m). psi: 차가 오른쪽을 봄(+)."""
  mid = [-off - psi * x + road * x * x / 2 for x in X]
  half = [(w + ((w_far or w) - w) * min(1.0, x / 20.0)) / 2 for x in X]
  py = path if path is not None else [road * x * x / 2 for x in X]
  for _ in range(n):
    c.update(DT, v, lat, busy, hand, *probs, X, [m - h for m, h in zip(mid, half)], [m + h for m, h in zip(mid, half)], X, py,
             road if model_k is None else model_k, side, std)
  return c.k


def test_pulls_toward_the_middle_and_is_small():
  assert step(LowCenter(), 100, off=-0.4) > 0.0 and step(LowCenter(), 100, off=0.4) < 0.0        # 왼쪽에 있으면 오른쪽(+)
  assert abs(step(LowCenter(), 100, off=0.7)) <= K_MAX + 1e-9
  assert abs(step(LowCenter(), 100, off=0.0)) < 1e-9
  assert abs(step(LowCenter(), 100, off=0.0, road=0.003)) < 1e-4                                    # 굽은 길 가운데: 더하지 않음
  c, last = LowCenter(), 0.0
  for _ in range(100):
    k = step(c, off=-0.5)
    assert abs(k - last) <= 2 * K_RATE * DT + 1e-9
    last = k


def test_waits_and_stops():
  assert step(LowCenter(), 8, off=-0.4) == 0.0                                                      # 0.5초 이어져야
  for kw in (dict(v=12.0), dict(v=0.1), dict(busy=True), dict(hand=True), dict(probs=(0.4, 0.9)), dict(std=0.8), dict(std=float("nan")), dict(w=4.5), dict(w=2.3),
             dict(w_far=4.0), dict(off=-0.9), dict(road=0.01), dict(model_k=0.01), dict(off=float("nan")), dict(model_k=float("nan")),
             dict(side=[(5.0, 2.0, True)]), dict(path=[-0.6 * min(1.0, x / 15.0) for x in X]), dict(probs=(float("nan"), 0.9))):
    c = LowCenter()
    assert step(c, 100, **{"off": -0.4, **kw}) == 0.0, kw
    c = LowCenter()
    assert step(c, 100, off=-0.4) > 0.0
    step(c, 60, **{"off": -0.4, **kw})
    assert c.k == 0.0, kw                                                                           # 하던 중이면 천천히 0으로
  assert step(LowCenter(), 100, off=-0.4, side=[(5.0, 2.0, False), (5.0, 3.4, True), (40.0, 2.0, True)]) > 0.0


def test_driver_hand_and_disengage():
  c = LowCenter()
  step(c, 100, off=-0.4)
  assert step(c, lat=False, off=-0.4) == 0.0                                                        # 자동조향이 꺼지면 바로 0
  c = LowCenter()
  step(c, 2, off=-0.4, hand=True)
  assert step(c, 18, off=-0.4) == 0.0 and c.why == "hand"                                           # 놓은 뒤 1초 쉼


def test_fades_out_with_speed():
  k = [abs(step(LowCenter(), 200, v=x / 3.6, off=-0.6)) for x in (20, 30, 35, 39.9)]
  assert k[0] >= k[2] > k[3] and k[1] > k[2] and k[3] < 1e-4


def test_closed_loop_settles_without_swinging():
  for v in (1.5, 3.0, 5.0, 8.0):
    for gain in (0.6, 1.0, 1.3):                                                                    # 차가 목표보다 덜 돌거나 더 돌아도
      c, y, psi, kf, q, ys = LowCenter(), -0.5, 0.0, 0.0, [0.0] * 6, []
      for i in range(int(120.0 / v / DT)):
        # 모델은 지금 방향만 바로잡고 가운데로는 안 돌아옴(로그의 Scarab)
        mk = -psi / 15.0
        k = step(c, v=v, off=y, psi=psi, model_k=mk, path=[0.0] * 33)
        q.append(mk + k)
        kf += (gain * q.pop(0) - kf) * DT / 0.3
        psi += v * kf * DT
        y += v * psi * DT
        ys.append(y)
      assert abs(ys[-1]) < 0.12 and max(ys) < 0.12, (v, gain, ys[-1], max(ys))
      assert math.isfinite(y)


def test_narrow_lane_keeps_more_room_from_a_side_car():
  near = [(5.0, 2.5, True)]
  assert step(LowCenter(), 100, off=-0.3, w=2.6, side=near) == 0.0                # 좁은 차로: 2.7m 안이면 안 감
  assert step(LowCenter(), 100, off=-0.3, w=3.4, side=near) > 0.0                 # 보통 차로: 예전 그대로
  assert step(LowCenter(), 100, off=-0.3, w=2.6) > 0.0


def test_line_gate_does_not_flicker():
  """12-29: 켜는 기준과 끄는 기준이 달라 살짝 흐려졌다 돌아와도 꺼지지 않음."""
  c = LowCenter()
  assert step(c, 100, off=-0.4, probs=(0.55, 0.9)) == 0.0 and c.why == "line"        # 흐릿하면 처음부터 켜지는 않음
  c = LowCenter()
  full = step(c, 100, off=-0.4)
  for i in range(200):                                                               # 옛 기준(0.7·0.3) 위아래로 계속 오감
    k = step(c, off=-0.4, probs=(0.55, 0.9) if i % 6 < 3 else (0.9, 0.9), std=0.45 if i % 6 < 3 else 0.1)
    assert c.why == "on" and k > 0.0
  step(c, 100, off=-0.45, probs=(0.6, 0.6), std=0.45)
  assert c.why == "on" and 0.0 < c.k <= K_MAX / 2 + 1e-9 and full <= K_MAX + 1e-9     # 흐린 동안은 한도 절반


def test_line_gate_lets_go():
  c = LowCenter()
  step(c, 100, off=-0.4)
  step(c, 6, off=-0.4, probs=(0.4, 0.9))
  assert c.why == "on"                                                               # 0.4초까지는 버팀
  step(c, 4, off=-0.4, probs=(0.4, 0.9))
  assert c.why == "line"
  for kw in (dict(probs=(0.1, 0.9)), dict(probs=(float("nan"), 0.9)), dict(off=-0.05, probs=(0.6, 0.9), std=0.5)):   # 사라짐, 이상한 값, 흐린데 35cm 튐
    c = LowCenter()
    step(c, 100, off=-0.4)
    step(c, 1, **{"off": -0.4, **kw})
    assert c.why == "line", kw


def test_fuzzy_lines_are_stricter():
  """흐린 동안은 넓은 차로(합류부)·많이 벗어남에서 쉬고, 가운데가 옆 선으로 서서히 옮겨 가도 놓음."""
  fuzzy = dict(probs=(0.6, 0.9), std=0.4)
  for kw in (dict(w=3.85), dict(off=-0.6), dict(w=3.3, w_far=3.68)):
    assert step(LowCenter(), 100, **{"off": -0.4, **kw}) > 0.0, kw
    assert step(LowCenter(), 100, **{"off": -0.4, **kw, **fuzzy}) == 0.0, kw
  c = LowCenter()
  step(c, 100, off=0.0, **fuzzy)
  whys = [(step(c, off=-0.08 * i, **fuzzy), c.why)[1] for i in range(1, 7)]     # 0.3초 동안 48cm 옮겨 감
  assert "line" in whys


def test_scale_change_keeps_rate_limit():
  c, last = LowCenter(), 0.0
  for i in range(400):
    k = step(c, off=-0.45, **(dict(probs=(0.6, 0.9), std=0.4) if i % 10 < 5 else {}))
    assert abs(k - last) <= 2 * K_RATE * DT + 1e-9
    last = k
