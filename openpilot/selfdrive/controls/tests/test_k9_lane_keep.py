"""K9 차로 안 자리잡기(12-23): 화물차 옆 비켜 가기, 램프 가운데 잡기 기억."""
from types import SimpleNamespace
from openpilot.selfdrive.controls.lib.desire_lib.k9_lane_keep import BINS, RampCenter, TruckShift, beside, long_vehicle

P = (0.9, 0.9)


def lines(pos_left=0.0, w=3.6):
  """차가 가운데에서 왼쪽으로 pos_left만큼 벗어난 때의 차선(오른쪽 +)."""
  xs = [0.0, 10.0, 50.0, 100.0]
  return (xs, [-w / 2 + pos_left] * 4), (xs, [w / 2 + pos_left] * 4)


TRUCK = [(15.0, 3.5, 23.0), (21.0, 3.6, 23.1)]


def truck(t, left=(), right=(), mode=2, v=26.0, road=True, allowed=True, bl=False, br=False, fl=True, fr=True, n=100):
  ll, rl = lines()
  return [t.update(0.05, mode, v, road, allowed, list(left), list(right), bl, br, fl, fr, ll, rl, P) for _ in range(n)]


def test_long_vehicle():
  assert long_vehicle(TRUCK) == 15.0
  assert long_vehicle([(15.0, 3.5, 23.0)]) is None
  assert long_vehicle([(15.0, 3.5, 23.0), (30.0, 3.5, 23.0)]) is None      # 승용차 두 대
  assert long_vehicle([(15.0, 3.5, 0.0), (21.0, 3.5, 0.0)]) is None        # 서 있는 물체


def test_truck_shift():
  t = TruckShift()
  out = truck(t, left=TRUCK)
  assert t.side == 1 and out[-1] < 0 and max(abs(o) for o in out) * 26.0 ** 2 <= 0.31    # 오른쪽으로 조금
  assert t.hug.offset_cmd <= 0.2 + 1e-6
  truck(t, bl=True, n=40)
  assert t.side == 1                                                       # 사각지대에 있는 동안 유지
  out = truck(t, n=160)
  assert t.side == 0 and out[-1] == 0.0                                    # 지나가면 가운데로
  t = TruckShift()
  assert truck(t, right=TRUCK)[-1] > 0 and t.side == -1
  for kw in (dict(fr=False), dict(road=False), dict(allowed=False), dict(right=TRUCK), dict(mode=0)):
    assert all(o == 0.0 for o in truck(TruckShift(), left=TRUCK, **kw)), kw
  t = TruckShift()
  assert all(o == 0.0 for o in truck(t, left=TRUCK, mode=1)) and t.log()


def test_truck_fault_only_for_that_truck():
  t = TruckShift()
  truck(t, left=TRUCK, n=60)
  t.hug.fault = True
  truck(t, n=160)
  assert t.side == 0
  assert truck(t, left=TRUCK)[-1] < 0                                      # 다음 화물차에는 다시


def ramp(r, bias=-0.9, mode=2, hands=0.0):
  """단순한 차: 모델은 가운데에서 bias(왼쪽 +)만큼 벗어난 길을 고집하고(초당 0.8rad 스프링), 보정 옆 가속이 더해짐. 벗어난 양 목록을 돌려줌."""
  y, vy, v, out = 0.0, 0.0, 16.0, []
  for i in range(int(400 / v / 0.05)):
    ll, rl = lines(y)
    s = i * v * 0.05
    k = -0.008 if 20 < s < 360 else 0.0
    dk = r.update(0.05, mode, True, 35.3, 126.5 + s * 1e-5, 90.0, v, k, True, True, hands != 0.0, hands, ll, rl, P)
    assert abs(dk) * v * v <= 0.4 + 1e-6
    b = bias if k else 0.0
    vy += (-0.64 * (y - b) - 1.12 * vy + dk * v * v) * 0.05
    y += vy * 0.05
    out.append(y)
  return out


def test_ramp_learns_and_reduces_drift():
  raw = max(abs(y) for y in ramp(RampCenter(), mode=1))                    # 보정 없이
  r = RampCenter()
  worst = [max(abs(y) for y in ramp(r)) for _ in range(6)]
  assert len(r.p) == 1 and r.dirty
  assert raw > 0.8 and max(worst) < 0.75 * raw and max(worst[2:]) < 0.65 * raw, (raw, worst)   # 처음부터 줄고, 되풀이해도 커지지 않음
  assert min(ramp(r)) < 0.0 and max(ramp(r)) < 0.35                        # 반대쪽으로 넘어가지 않음
  left = RampCenter()
  worst = [max(abs(y) for y in ramp(left, bias=0.9)) for _ in range(5)]
  assert max(worst[2:]) < 0.65 * raw


def test_ramp_small_drift_and_modes():
  r = RampCenter()
  ramp(r, bias=-0.15)
  assert not r.p                                                          # 잘 돈 램프는 저장 안 함
  ramp(r)
  assert max(abs(y) for y in ramp(r, mode=1)) > 0.8 and len(r.p) == 1       # 기록만
  assert RampCenter(r.dumps()).p[0][5] == [round(v, 2) for v in r.p[0][5]]
  for bad in ("", "x", "{}", "[[1]]", '[[35,126,0,1,1,[0,1]]]', '[[35,126,0,1,1,["a"]]]'):
    assert RampCenter(bad).p == []
  assert len(r.p[0][5]) == BINS


def test_ramp_hands_stop_correction():
  r = RampCenter()
  for _ in range(3):
    ramp(r)
  free, held = ramp(r), ramp(r, hands=-1.0)
  assert max(abs(y) for y in held) > max(abs(y) for y in free) and r.lat_cmd == 0.0   # 손으로 잡으면 보정 없음


def spin(r, pos, n=60, k=-0.008, dy=0.0, mode=2, lat=36.0, p=P, t0=0):
  """차 위치를 정해 놓고 돌림(보정이 위치를 바꾸지 않음). 마지막 옆 가속 보정(왼쪽 +)."""
  a = 0.0
  for i in range(n):
    ll, rl = lines(pos + dy * i * 0.05)
    a = r.update(0.05, mode, True, lat, 127.0, 0.0, 16.0, k, True, True, False, 0.0, ll, rl, p) * 256
  return a


def test_first_visit_pushes_outward_on_both_sides():
  assert spin(RampCenter(seed=[]), -0.6) > 0.1                             # 오른쪽 커브에서 오른쪽으로 붙음 → 왼쪽으로
  assert spin(RampCenter(seed=[]), 0.6, k=0.008) < -0.1
  assert abs(spin(RampCenter(seed=[]), -0.6, mode=1)) == 0.0
  assert abs(spin(RampCenter(seed=[]), -0.6, k=-0.001)) == 0.0             # 완만한 길에서는 안 함
  assert abs(spin(RampCenter(seed=[]), -0.6, p=(0.9, 0.3))) == 0.0         # 차선이 흐리면 안 함


def test_no_push_past_center_and_brakes_when_drifting_out():
  assert abs(spin(RampCenter(seed=[]), 0.3)) < 0.02                        # 이미 바깥쪽
  still, moving = spin(RampCenter(seed=[]), -0.2), spin(RampCenter(seed=[]), -0.8, n=40, dy=0.35)
  assert moving < still                                                    # 바깥으로 가는 중이면 미리 뺌
  assert spin(RampCenter(seed=[]), -0.5, n=20, dy=0.05) >= 0.0             # 아직 안쪽이면 안쪽으로 되밀지 않음


def test_ramp_seed_used_until_learned_and_not_saved():
  seed = [[36.0, 127.0, 0.0, -1, 0, [0.7] * 5]]
  assert spin(RampCenter(seed=seed), -0.3, n=40) > spin(RampCenter(seed=[]), -0.3, n=40)
  r = RampCenter(seed=seed)
  assert r.dumps() == "[]"
  own = RampCenter('[[36.0,127.0,0,-1,3,%s]]' % ([0.2] * BINS), seed=seed)
  assert own._find(36.0, 127.0, 0.0, -1) is own.p[0]


def test_ramp_seed_becomes_own_memory_after_drive():
  seed = [[35.3, 126.5, 90.0, -1, 0, [0.5] * 20]]
  r = RampCenter(seed=seed)
  ramp(r)
  assert len(r.p) == 1 and r.seed[0][5][:20] == [0.5] * 20                 # 예습 표는 안 바뀜
  ramp(r)
  assert len(r.p) == 1


def test_shipped_ramp_seed_is_valid():
  from openpilot.selfdrive.controls.lib.desire_lib.k9_ramp_seed import SEED
  assert SEED and all(len(e) == 6 and e[3] in (-1, 1) and 3 <= len(e[5]) <= BINS and all(abs(v) <= 0.8 for v in e[5]) for e in SEED)


def test_noise_does_not_push_inside():
  import random
  rnd = random.Random(1)
  for u in (0.08, 0.3):
    r, tot = RampCenter('[[36.0,127.0,0,-1,3,%s]]' % ([u] * BINS), seed=[]), 0.0
    for _ in range(300):
      ll, rl = lines(-0.2 + rnd.gauss(0.0, 0.04))
      a = r.update(0.05, 2, True, 36.0, 127.0, 0.0, 8.5, -0.008, True, True, False, 0.0, ll, rl, P) * 8.5 ** 2
      assert a > -0.005                                                     # 아직 안쪽인데 안쪽으로 밀면 안 됨
      tot += a
    assert (tot == 0.0) if u < 0.15 else tot > 1.0


def test_ramp_rests_for_blindspot_and_widening_lane():
  def go(w=lambda i: 3.6, **kw):
    r, a = RampCenter(seed=[]), 0.0
    for i in range(60):
      ll, rl = lines(-0.5, w(i))
      a = r.update(0.05, 2, True, 36.0, 127.0, 0.0, 16.0, -0.008, True, True, False, 0.0, ll, rl, P, **kw) * 256
    return a
  assert go() > 0.1 and go(blind_r=True) > 0.1                             # 안쪽 차는 상관없음
  assert go(blind_l=True) == 0.0                                           # 바깥쪽 후측방 경고
  assert go(w=lambda i: 3.0 + i * 0.022) < 0.05 and go(w=lambda i: 4.4) == 0.0


def test_shipped_ramp_seed_never_pushes_inside():
  from openpilot.selfdrive.controls.lib.desire_lib.k9_ramp_seed import SEED
  assert all(v * e[3] <= 0.02 for e in SEED for v in e[5])


def test_beside_counts_only_moving_cars_close_ahead():
  car = lambda d, v: SimpleNamespace(dRel=d, vLead=v)  # noqa: E731
  assert beside([car(3.0, 16.0)]) and beside([car(40.0, 16.0), car(12.0, 15.0)])
  assert not beside([]) and not beside([car(5.0, 0.0), car(30.0, 16.0), car(-3.0, 16.0), car(float("nan"), 16.0)])


def test_ramp_stops_when_road_name_goes_stale():
  r = RampCenter(seed=[])
  assert spin(r, -0.6) > 0.1
  ll, rl = lines(-0.6)
  assert r.update(0.05, 2, False, 36.0, 127.0, 0.0, 16.0, -0.008, True, True, False, 0.0, ll, rl, P) == 0.0 and r.cur is None
