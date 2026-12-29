"""K9 차로 안 자리잡기(12-23): 화물차 옆 비켜 가기, 램프 가운데 잡기 기억."""
from types import SimpleNamespace
from openpilot.selfdrive.controls.lib.desire_lib.k9_lane_keep import (BINS, ROAD_LAT, ROAD_PRIOR, ROAD_WIDE_M, RampCenter, TruckShift, beside,
                                                                              long_vehicle, oncoming, road_curve_ok)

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


# ---- 일반 도로 커브(12-29) ----
def road():
  return RampCenter("", seed=[], prior=ROAD_PRIOR, lat_max=ROAD_LAT, learn=False, tag="K9CC", wide=ROAD_WIDE_M)


def test_road_curve_pushes_outward_within_limit_and_learns_nothing():
  for k, pos, sign in ((-0.006, -0.35, 1), (0.006, 0.35, -1)):      # 오른쪽 커브에서 오른쪽으로 붙음 → 왼쪽으로 / 그 반대
    r = road()
    ll, rl = lines(pos, 3.3)
    out = [r.update(0.05, 2, True, 1e2, 1e2, 0.0, 15.0, k, True, True, False, 0.0, ll, rl, P) for _ in range(400)]
    assert out[-1] * sign > 0 and max(abs(o) for o in out) * 225.0 <= ROAD_LAT + 1e-6
    assert max(abs(b - a) for a, b in zip(out, out[1:])) * 225.0 <= 0.4 * 0.05 + 1e-9
    assert r.log().startswith("K9CC:")
    for _ in range(40):
      r.update(0.05, 2, True, 1e2, 1e2, 0.0, 15.0, 0.0, True, True, False, 0.0, ll, rl, P)
    assert r.cur is None and not r.p and not r.dirty


def test_road_curve_rests():
  ll, rl = lines(-0.35, 3.3)
  base = dict(mode=2, highway=True, active=True, lane_ok=True, pressed=False, left_line=ll, right_line=rl, probs=P)
  for kw in (dict(mode=1), dict(highway=False), dict(active=False), dict(lane_ok=False), dict(pressed=True), dict(probs=(0.3, 0.9)), dict(blind_l=True),
             dict(zip(("left_line", "right_line"), lines(0.25, 3.3))), dict(zip(("left_line", "right_line"), lines(-0.35, 2.7)))):
    r = road()
    a = {**base, **kw}
    out = [r.update(0.05, a["mode"], a["highway"], 1e2, 1e2, 0.0, 15.0, -0.006, a["active"], a["lane_ok"], a["pressed"], 0.0, a["left_line"], a["right_line"], a["probs"],
                    a.get("blind_l", False)) for _ in range(60)]
    assert all(o == 0.0 for o in out), kw


def test_road_curve_only_on_ordinary_roads():
  ok = lambda **kw: road_curve_ok(**{**dict(v=15.0, curv_left=0.005, highway=False, turn=0, turn_d=0.0, atc="none", blinker=False), **kw})
  assert ok() and ok(atc="") and ok(turn=2, turn_d=900.0)
  assert not any((ok(v=10.0), ok(curv_left=0.03), ok(highway=True), ok(turn=2, turn_d=80.0), ok(atc="turn left"), ok(atc="fork right"), ok(blinker=True), ok(v=28.0)))
  # 길 안내 중의 '준비' 단계는 가까워질 때까지 켬(12-29 가상 시험장)
  assert ok(turn=8, turn_d=12246.0, atc="straight prepare") and ok(turn=4, turn_d=2386.0, atc="fork right prepare") and ok(turn=2, turn_d=300.0, atc="turn right prepare")
  assert not any((ok(turn=4, turn_d=380.0, atc="fork right prepare"), ok(turn=2, turn_d=140.0, atc="turn right prepare"), ok(turn=3, turn_d=900.0, atc="fork left")))
  assert ok(v=11.0, running=True) and not ok(v=11.0) and not ok(v=10.0, running=True)      # 문턱에서 떨리지 않게


def _helper(**kw):
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
  dh = DesireHelper()
  dh.k9CurveCenter, dh.k9RampMemMode, dh.k9TruckShift = 2, 0, 0
  dh.k9_live_tracks = SimpleNamespace(points=kw.pop("tracks", []))
  ll, rl = lines(kw.pop("pos", -0.35), 3.3)
  ln = lambda q: SimpleNamespace(x=q[0], y=q[1])
  cs = SimpleNamespace(vEgo=15.0, steeringPressed=False, steeringTorque=0.0, leftBlindspot=False, rightBlindspot=False, leftBlinker=False, rightBlinker=False)
  md = SimpleNamespace(laneLines=[ln(ll), ln(ll), ln(rl), ln(rl)], laneLineProbs=[0.9] * 4, orientationRate=SimpleNamespace(z=[kw.pop("rz", 0.09)]))
  rs = SimpleNamespace(leadsLeft=[], leadsRight=[])
  cm = SimpleNamespace(xTurnInfo=0, xDistToTurn=0, atcType="none", szPosRoadName=kw.pop("name", "국도22호선"), k9Highway=False, nRoadLimitSpeed=60, xPosLat=35.0, xPosLon=126.0, xPosAngle=0.0)
  return dh, [dh._k9_lane_keep(cs, md, rs, cm, True, True) for _ in range(80)]


def test_glue_direction_and_oncoming():
  dh, out = _helper()                                               # 오른쪽 커브(rz +), 오른쪽(안쪽)으로 붙음
  assert out[-1] > 0 and out[-1] * 225.0 <= ROAD_LAT + 1e-6 and dh.k9_road_curve.log().startswith("K9CC:+")
  assert all(o == 0.0 for o in _helper(tracks=[SimpleNamespace(dRel=80.0, yRel=3.2, vLead=-14.0)])[1])
  dh, out = _helper(rz=-0.09, pos=0.35, tracks=[SimpleNamespace(dRel=80.0, yRel=3.2, vLead=-14.0)])
  assert out[-1] < 0                                                # 왼쪽 커브에서 중앙선에서 멀어지는 쪽은 마주 오는 차가 있어도 됨
  assert all(o == 0.0 for o in _helper(name="남해고속도로")[1])


def test_center_learning_rests_while_road_curve_pushes():
  from openpilot.selfdrive.controls.lib.lane_center_blend import k9_offset_active
  assert k9_offset_active("x |K9CC:+0.20") and not k9_offset_active("x")


def step_road(r, ll, rl, k=-0.006, n=60, mode=2):
  return [r.update(0.05, mode, True, 1e2, 1e2, 0.0, 15.0, k, True, True, False, 0.0, ll, rl, P) for _ in range(n)]


def test_road_curve_gives_up_when_a_line_jumps_outward():
  xs = [0.0, 10.0, 50.0, 100.0]
  r = road()
  step_road(r, *lines(0.0, 3.0), k=0.006)
  out = step_road(r, (xs, [-1.5] * 4), (xs, [2.1] * 4), k=0.006, n=200)      # 오른쪽 선이 0.6m 밖(갓길 선)
  assert all(abs(o) * 225.0 < 0.06 for o in out[:20]) and all(o == 0.0 for o in out[20:])
  assert all(o == 0.0 for o in step_road(road(), *lines(-0.35, 3.8)))


def test_road_curve_log_only_and_s_curve():
  r = road()
  assert all(o == 0.0 for o in step_road(r, *lines(-0.35, 3.3), mode=1)) and r.log().startswith("K9CC:+")
  r = road()
  assert step_road(r, *lines(-0.35, 3.3))[-1] > 0
  assert all(o <= 0.0 for o in step_road(r, *lines(0.35, 3.3), k=0.006))


def test_oncoming_follows_the_bend():
  p = lambda d, y, v=-14.0: [SimpleNamespace(dRel=d, yRel=y, vLead=v)]
  assert oncoming(p(80.0, 3.2), 0.0) and not oncoming(p(80.0, 3.2, 5.0), 0.0) and not oncoming(p(80.0, -16.0), 0.0)
  assert oncoming(p(80.0, 3.2 - 0.006 * 3200), -0.006)                       # 오른쪽 커브 너머 반대 차로


def test_glue_keeps_resting_after_oncoming_and_resets_when_off():
  dh, _ = _helper(tracks=[SimpleNamespace(dRel=80.0, yRel=3.2, vLead=-14.0)])
  assert dh._k9_curve_onc == 3.0
