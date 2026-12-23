"""K9 차로 안 자리잡기(12-23): 화물차 옆 비켜 가기, 램프 가운데 잡기 기억."""
from openpilot.selfdrive.controls.lib.desire_lib.k9_lane_keep import BINS, RampCenter, TruckShift, long_vehicle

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
  r = RampCenter()
  worst = [max(abs(y) for y in ramp(r)) for _ in range(6)]
  assert len(r.p) == 1 and r.dirty
  assert worst[0] > 0.8 and max(worst[2:]) < 0.65 * worst[0], worst        # 줄고, 되풀이해도 커지지 않음
  assert min(ramp(r)) < 0.0 and max(ramp(r)) < 0.35                        # 반대쪽으로 넘어가지 않음
  left = RampCenter()
  worst = [max(abs(y) for y in ramp(left, bias=0.9)) for _ in range(5)]
  assert max(worst[2:]) < 0.65 * worst[0]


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
