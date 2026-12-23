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
  assert early == 0.15 and level(m.entries[0]) == 2      # 세 번째부터 일찍 감고, 또 거들면 2단계
  m = TurnMemory(m.dumps())                              # 껐다 켜도 남음
  assert _turn(m)[1] == 0.30 and m.entries[0]["s"] == 2  # 손 없이 잘 돌면 한 점씩 내려감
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
