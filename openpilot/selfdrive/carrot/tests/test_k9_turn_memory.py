"""K9 교차로 기억: 배우기(두 번부터), 잊기, 한도, 다른 교차로·방향 구별, 속도·일찍 감기 연결."""
import json

from openpilot.selfdrive.carrot.k9_turn_memory import MAX_ENTRIES, TurnMemory, level, load, turn_speed_kph

DT = 0.05
LAT, LON = 35.27700, 126.51600
M = 1 / 111320.0


def _turn(mem, side="R", help_s=0.0, against_s=0.0, active=True, peak=200.0, nav=True, lat=LAT, hdg=0.0):
  """남쪽 60m에서 북으로 접근해 한 번 돈다. 새로 배웠으면 True."""
  sg = 1.0 if side == "L" else -1.0
  got, early = False, 0.0
  for k in range(120):                                   # 접근
    y = lat - (60 - k * 0.5) * M
    got |= mem.update(DT, y, LON, hdg, 5.0, 0.0, False, 0.0, active, side if nav else "", 60 - k * 0.5)
    early = max(early, mem.early)
  for k in range(140):                                   # 7초 동안 돎
    a = peak * (1 - abs(k - 70) / 70)
    t = k * DT
    press = 1.0 <= t < 1.0 + help_s + against_s
    tq = sg * (100 if t < 1.0 + help_s else -100)
    got |= mem.update(DT, lat, LON, hdg + 90 * k / 140, 4.0, sg * a, press, tq, active, side if nav and k < 60 else "", 0.0)
  for _ in range(10):
    got |= mem.update(DT, lat, LON, hdg + 90, 4.0, 0.0, False, 0.0, active, "", 0.0)
  return got, early


def test_two_helps_then_active_then_forgets():
  m = TurnMemory()
  assert _turn(m, help_s=2.0) == (True, 0.0) and [level(e) for e in m.entries] == [0]
  assert _turn(m, help_s=2.0) == (True, 0.0) and level(m.entries[0]) == 1
  got, early = _turn(m, help_s=2.0)
  assert early == 0.10 and level(m.entries[0]) == 2      # 세 번째부터 일찍 감고, 또 거들면 2단계
  m = TurnMemory(m.dumps())                              # 껐다 켜도 남음
  assert _turn(m)[1] == 0.20 and m.entries[0]["s"] == 2  # 손 없이 잘 돌면 한 점씩 내려감
  _turn(m)
  _turn(m)
  assert m.entries == []                                 # 원래대로
  m = TurnMemory()
  for _ in range(3):
    _turn(m, help_s=2.0)
  _turn(m, against_s=2.0)
  assert level(m.entries[0]) == 0                        # 너무 깎아 반대로 밀면 바로 멈춤


def test_what_is_not_learned():
  for kw in ({}, {"help_s": 0.6}, {"help_s": 2.0, "active": False}, {"help_s": 2.0, "peak": 60.0}, {"help_s": 2.0, "nav": False},
             {"help_s": 1.5, "against_s": 1.4}):
    m = TurnMemory()
    assert _turn(m, **kw)[0] is False and m.entries == [], kw


def test_other_place_side_or_heading_is_separate():
  m = TurnMemory()
  for _ in range(2):
    _turn(m, help_s=2.0)
  data = load(m.dumps())
  p = (LAT - 100 * M, LON)
  assert turn_speed_kph(data, *p, 0.0, "R", 100.0) == 13.0
  assert turn_speed_kph(data, *p, 0.0, "L", 100.0) is None
  assert turn_speed_kph(data, *p, 90.0, "R", 100.0) is None
  assert turn_speed_kph(data, *p, 0.0, "R", 20.0) is None              # 100m 앞의 다른 교차로에서 도는 경우
  assert turn_speed_kph(data, LAT - 400 * M, LON, 0.0, "R", 400.0) is None
  assert _turn(m, lat=LAT + 300 * M)[1] == 0.0
  assert turn_speed_kph(data, 0.0, 0.0, 0.0, "R", 0.0) is None          # GPS 없음


def test_limit_drops_the_oldest():
  m = TurnMemory()
  for k in range(MAX_ENTRIES + 3):
    _turn(m, help_s=2.0, lat=LAT + 200 * k * M)
  assert len(m.entries) == MAX_ENTRIES and len(m.dumps()) < 9000        # 100곳에 9KB 미만
  assert min(e["lat"] for e in m.entries) > LAT + 500 * M


def test_bad_data_is_ignored():
  assert TurnMemory("not json").entries == [] and load('[{"side":"R"}]') == [] and load(json.dumps([{"side": "X"}])) == []


def test_speed_target_in_carrot_serv():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.carrot.carrot_serv import CarrotServ
  m = TurnMemory()
  for _ in range(3):
    _turn(m, help_s=2.0)
  me = NS(params=NS(get=lambda k: m.dumps().encode()), vpPosPointLat=LAT - 80 * M, vpPosPointLon=LON, bearing=0.0)
  assert CarrotServ._k9_turn_mem_speed(me, "R", 80.0) == 11.0
  assert CarrotServ._k9_turn_mem_speed(me, "L", 80.0) is None
  me = NS(params=NS(get=lambda k: None), vpPosPointLat=LAT, vpPosPointLon=LON, bearing=0.0)
  assert CarrotServ._k9_turn_mem_speed(me, "R", 80.0) is None


def _drive(mem, over_at=None, over=0.02, help_=False, active=True, base=True, side="L", against=False):
  """접근 → 회전. over_at(도): 이 각도를 넘어 감는 동안 과하게 돔. 돌아온 값: 회전 중 일찍 감은 최대·마지막 값."""
  sg, seen = (1.0 if side == "L" else -1.0), []
  for k in range(120):
    mem.update(DT, LAT - (60 - k * 0.5) * M, LON, 0.0, 5.0, 0.0, False, 0.0, active, side, 60 - k * 0.5, 0.0, base)
    seen.append(mem.early)
  for k in range(140):
    a = 250.0 * (1 - abs(k - 70) / 70)
    o = over if over_at is not None and a > over_at and k <= 70 else 0.0
    pr = (help_ or against) and 10 <= k < 50
    mem.update(DT, LAT, LON, 90 * k / 140, 4.0, sg * a, pr, sg * (-100 if against else 100), active, side if k < 80 else "", 0.0, o, base)
    if a < 200 and k < 60:
      seen.append(mem.early)
  for _ in range(10):
    mem.update(DT, LAT, LON, 90.0, 4.0, 0.0, False, 0.0, active, "", 0.0, 0.0, base)
  return max(seen), seen[-1]


def test_base_early_everywhere_only_in_mode3():
  assert _drive(TurnMemory(), base=False) == (0.0, 0.0)
  m = TurnMemory()
  assert _drive(m) == (0.05, 0.05) and m.entries == []     # 잘 돌면 저장하지 않음


def test_over_rotation_stops_now_and_winds_less_next_time():
  m = TurnMemory()
  assert _drive(m, over_at=60) == (0.05, 0.0)              # 일찍 감다가 과하면 그 회전에서 멈춤
  assert m.entries[0]["s"] == -1
  m = TurnMemory(m.dumps())
  assert _drive(m) == (0.0, 0.0) and m.entries[0]["s"] == -1   # 다음엔 일찍 감지 않고, 잘 돌면 그대로
  _drive(m, help_=True)
  assert m.entries == []                                   # 거들면 보통(0.05초)으로
  for _ in range(3):
    _drive(m, help_=True)
  assert _drive(m, over_at=60)[0] == 0.20 and level(m.entries[0]) == 1   # 2단계에서 과하면 1단계로


def test_short_blip_driver_help_or_unwinding_is_not_over_rotation():
  m = TurnMemory()
  for k in range(60):
    m.update(DT, LAT, LON, 0.0, 4.0, 20.0 + k, False, 0.0, True, "L", 5.0, 0.02 if k % 4 < 2 else 0.0, True)
  assert not m.cut                                         # 0.1초짜리 튐
  m = TurnMemory()
  m.update(DT, LAT, LON, 0.0, 4.0, 0.0, False, 0.0, True, "L", 20.0, 0.0, True)
  for k in range(20):
    m.update(DT, LAT, LON, 0.0, 4.0, 20.0 + k, True, 150.0, True, "L", 5.0, 0.03, True)
  assert not m.cut                                         # 진욱님이 그쪽으로 감는 중
  for k in range(20):
    m.update(DT, LAT, LON, 0.0, 4.0, 35.0 - k, False, 0.0, True, "L", 0.0, 0.03, True)
  assert not m.cut                                         # 푸는 중


def test_driver_push_back_after_base_early_is_remembered():
  m = TurnMemory()
  _drive(m, against=True)
  assert m.entries[0]["s"] == -2 and _drive(m)[0] == 0.0


def test_over_curvature_sign_and_guards():
  from openpilot.selfdrive.carrot.k9_turn_memory import OVER_T, over_curvature
  # 오른쪽으로 0.1rad/s로 도는데 길은 0.05rad/s만 → 오른쪽 회전이면 더 도는 것
  z, r = [0.05 * 10.0 * (i / 32) ** 2 for i in range(33)], [0.1] * 33
  assert abs(over_curvature(z, r, 4.0, "R") - 2 * 0.05 / 4.0) < 1e-6 and OVER_T < 0.5
  assert over_curvature(z, r, 4.0, "L") < 0
  assert over_curvature([], [], 4.0, "R") == over_curvature(z, r, 0.3, "R") == over_curvature(z, r, 4.0, "") == 0.0


def test_cut_always_means_less_next_time():
  for score, after in ((4, 2), (3, 2), (2, None), (1, -1)):
    m = TurnMemory()
    m.entries = [{"lat": LAT, "lon": LON, "hdg": 0.0, "side": "L", "s": score, "q": 1}]
    _drive(m, over_at=60)
    assert (m.entries[0]["s"] if m.entries else None) == after, score


def _wind(m, side, d0, a0, a1, over, n=40):
  sg, seen = (1.0 if side == "L" else -1.0), []
  for k in range(n):
    m.update(DT, LAT, LON, 0.0, 4.0, sg * (a0 + (a1 - a0) * k / n), False, 0.0, True, side, d0 - k * 0.2, over, True)
    seen.append(m.early)
  return seen


def test_back_to_back_turns_are_judged_separately():
  for second in ("L", "R"):
    m = TurnMemory()
    m.update(DT, LAT, LON, 0.0, 4.0, 0.0, False, 0.0, True, "L", 20.0, 0.0, True)
    _wind(m, "L", 10.0, 0, 190, 0.0)                       # 첫 회전 정상, 많이 감음
    _wind(m, "L", 2.0, 190, 0, 0.0)
    assert _wind(m, second, 55.0, 0, 80, 0.02)[-1] == 0.0 and m.cut   # 바로 이어진 둘째 회전이 과하면 멈춤
    m = TurnMemory()
    m.update(DT, LAT, LON, 0.0, 4.0, 0.0, False, 0.0, True, "L", 20.0, 0.0, True)
    _wind(m, "L", 10.0, 0, 190, 0.02)                      # 첫 회전이 과해 멈춤
    assert m.cut and m.turn["cut"]
    _wind(m, "L", 2.0, 190, 0, 0.0)
    assert m.entries[0]["s"] == -1                         # 첫 회전 것으로 기억
    m.entries = []
    assert _wind(m, second, 55.0, 0, 80, 0.0)[-1] == 0.05 and not m.turn["cut"]   # 둘째 회전은 새로 시작


def test_slow_unwind_nav_blink_and_log_only_mode():
  m = TurnMemory()
  m.update(DT, LAT, LON, 0.0, 4.0, 0.0, False, 0.0, True, "L", 20.0, 0.0, True)
  _wind(m, "L", 10.0, 0, 150, 0.0)
  _wind(m, "L", 2.0, 150, 110, 0.02, n=80)                 # 천천히 푸는 중
  assert not m.cut
  _wind(m, "L", 0.0, 110, 170, 0.02)
  assert m.cut
  m.update(DT, LAT, LON, 0.0, 4.0, 170.0, False, 0.0, True, "", 0.0, 0.0, True)   # 안내가 한 번 끊김
  _wind(m, "L", 0.0, 170, 171, 0.0, n=3)
  assert m.cut and m.early == 0.0
  m = TurnMemory()
  for k in range(60):
    m.update(DT, LAT, LON, 0.0, 4.0, float(k), False, 0.0, True, "L", 5.0, 0.03, False, applied=False)
  assert not m.cut and m.cut_t["L"] == 99.0                # 기록만(모드 1)이면 과함을 세지 않음


def test_cut_then_long_stop_is_still_remembered():
  m = TurnMemory()
  m.update(DT, LAT, LON, 0.0, 4.0, 0.0, False, 0.0, True, "L", 20.0, 0.0, True)
  _wind(m, "L", 10.0, 0, 40, 0.02)
  assert m.cut
  for _ in range(200):                                     # 10초 정지
    m.update(DT, LAT, LON, 0.0, 0.0, 40.0, False, 0.0, True, "L", 2.0, 0.0, True)
  _wind(m, "L", 2.0, 40, 190, 0.0)
  _wind(m, "L", 0.0, 190, 0, 0.0)
  assert m.entries[0]["s"] == -1


def _gains(mem, side="R", help_s=0.0, against_s=0.0):
  """_turn과 같은 회전을 돌며 회전 중 꺾는 양(gain)의 최솟값을 돌려줌."""
  sg = 1.0 if side == "L" else -1.0
  lo = 1.0
  for k in range(120):
    mem.update(DT, LAT - (60 - k * 0.5) * M, LON, 0.0, 5.0, 0.0, False, 0.0, True, side, 60 - k * 0.5)
    assert mem.gain == 1.0                               # 회전 전에는 줄이지 않음
  for k in range(140):
    a = 200.0 * (1 - abs(k - 70) / 70)
    t = k * DT
    press = 1.0 <= t < 1.0 + help_s + against_s
    tq = sg * (100 if t < 1.0 + help_s else -100)
    mem.update(DT, LAT, LON, 90 * k / 140, 4.0, sg * a, press, tq, True, side if k < 60 else "", 0.0)
    lo = min(lo, mem.gain)
  for _ in range(10):
    mem.update(DT, LAT, LON, 90, 4.0, 0.0, False, 0.0, True, "", 0.0)
  assert mem.gain == 1.0                                 # 회전이 끝나면 원래대로
  return lo


def test_push_back_yields_now_and_turns_wider_next_time():
  """12-25 진욱님 "우회전 너무 많이 감아"(로그 00000203 1519.9초: 반대로 0.6초 밂)."""
  m = TurnMemory()
  assert _gains(m) == 1.0                                # 손 없이 잘 돈 회전: 그대로
  assert _gains(m, against_s=0.6) == 1.0                 # 미는 그 회전에서는 바꾸지 않고 배우기만 함
  assert m.entries and m.entries[0]["w"] == 1 and m.state.endswith("W+1")
  m = TurnMemory(m.dumps())                              # 껐다 켜도 남음
  assert _gains(m) == 0.90                               # 다음부터 그 교차로는 10% 덜 꺾음
  assert m.entries[0]["w"] == 1                          # 손 없이 돌면 그대로 유지
  assert _gains(m, against_s=0.6) == 0.90 and m.entries[0]["w"] == 2
  assert _gains(m) == 0.85
  assert _gains(m, against_s=0.6) == 0.85 and m.entries[0]["w"] == 2    # 2단계가 끝
  assert _gains(m, help_s=1.5) == 0.85 and m.entries[0]["w"] == 1      # 줄였더니 모자라 회전 쪽으로 거들면 한 단계 되돌림
  assert _gains(m, help_s=1.5) == 0.90
  assert _gains(m, side="L") == 1.0                      # 같은 곳 반대쪽 회전은 별개


def test_short_touch_does_not_change_turn():
  m = TurnMemory()
  assert _gains(m, against_s=0.3) == 1.0 and m.entries == []


def test_old_entry_pushed_back_counts_as_wide_1():
  """예전 기록: 반대로 밀어 -2점인 교차로(12-25 아침 좌회전)는 바로 1단계."""
  m = TurnMemory(json.dumps([{"lat": LAT, "lon": LON, "hdg": 0.0, "side": "L", "s": -2, "q": 1}]))
  assert _gains(m, side="L", against_s=0.6) == 0.90 and m.entries[0]["w"] == 1   # 예전 기록은 한 번 더 밀어도 1단계부터
  assert _gains(m, side="L", against_s=0.6) == 0.90 and m.entries[0]["w"] == 2
