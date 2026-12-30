from openpilot.selfdrive.carrot.k9_lane_memory import LaneMemory, lane_offset

LAT0, LON0, DEG = 35.0, 127.0, 1 / 111320.0


def drive(m, lane=0, side=4, off_at=None, std=0.3, width=10.0, blink=False, start=0, end=3900, fork=3000, miss=False, hdg=0.0):
  """북쪽으로 시속 90. lane: 왼쪽에서 몇 번째 차로(0부터). 분기점은 fork m."""
  logs, y = [], float(start)
  while y < end:
    d = fork - y
    left = 1.8 + 3.5 * lane
    m.update(0.1, 25.0, LAT0 + y * DEG, LON0, hdg, side if d > 0 else 0, d if d > 0 else 0.0, left, width - left, std, std, blink,
             off_at is not None and y > off_at, 20000.0 - y + (2000.0 if miss and d < -200 else 0.0))
    logs.append(m.log())
    y += 2.5
  return [q for q in logs if q]


def test_offset():
  assert lane_offset(1.8, 8.2, 1.9, 8.1) == 0
  assert lane_offset(5.3, 4.7, 1.8, 8.2) == 1 and lane_offset(1.8, 8.2, 5.3, 4.7) == -1
  assert lane_offset(8.8, 1.8, 1.8, 8.8) == 2
  assert lane_offset(3.6, 6.4, 1.8, 8.2) == "?"          # 차로를 넘는 중
  assert lane_offset(1.8, 11.7, 1.8, 8.2) is None        # 차로가 늘어 폭이 달라짐


def test_learn_and_compare():
  m = LaneMemory()
  assert drive(m, 1) == [] and len(m.forks) == 1         # 처음 가는 길은 침묵, 지나간 뒤 외움
  m = LaneMemory(m.dumps())                              # 껐다 켜도 그대로
  assert len(m.forks) == 1 and 15 <= len(m.forks[0][5]) <= 20
  same = drive(m, 1)
  assert same and all(":Sn1" in q for q in same)
  assert all(p[5] == 2 for p in m.forks[0][5])
  left = drive(m, 0)                                     # 기억한 차로는 오른쪽으로 한 차로 옆
  assert left and all(":R1n2" in q for q in left)
  assert all(p[5] == 1 for p in m.forks[0][5])           # 한 번 다르게 지났다고 바로 바꾸지 않음
  assert all(":L1" in q for q in drive(LaneMemory(LaneMemoryFrom(0)), 1))


def LaneMemoryFrom(lane):
  m = LaneMemory()
  drive(m, lane)
  return m.dumps()


def test_not_learned():
  for kw in (dict(off_at=3050), dict(std=0.9), dict(end=3300), dict(blink=True), dict(side=1), dict(fork=300, end=1200), dict(miss=True)):
    m = LaneMemory()
    drive(m, 1, **kw)
    assert m.forks == [], kw


def test_silent():
  data = LaneMemoryFrom(1)
  assert drive(LaneMemory(data), 1, side=3) == []        # 다른 쪽 분기
  assert drive(LaneMemory(data), 1, std=0.9) == []       # 도로 끝이 흐림
  assert drive(LaneMemory(data), 1, hdg=180.0) == []     # 반대 방향으로 지남
  assert drive(LaneMemory(data), 1, width=17.0) == []    # 폭이 다름


def test_bad_data_and_glue():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.carrot.carrot_serv import CarrotServ as C
  for bad in ("x", "{}", "[1]", '[[1,2,3,4,5,[["a"]]]]', "[[NaN,1,1,4,1,[]]]"):
    assert LaneMemory(bad).forks == []

  class SM(dict):
    alive = {"modelV2": True, "carrotNavi": True}
  store = {"K9LaneMemData": LaneMemoryFrom(0).encode()}
  me = NS(k9LaneMemMode=1, params=NS(get=lambda k: store.get(k), put_nonblocking=lambda k, v: store.update({k: v})), vpPosPointLon=LON0, bearing=0.0, xTurnInfo=4, nGoPosDist=9000)
  cs = NS(vEgo=25.0, leftBlinker=False, rightBlinker=False)
  sm = SM(modelV2=NS(roadEdges=[NS(y=[-5.3]), NS(y=[4.7])], roadEdgeStds=[0.3, 0.3]), carrotNavi=NS(navigationStatus=NS(offRoute=False)))
  out = []
  for i in range(400):
    me.vpPosPointLat, me.xDistToTurn = LAT0 + (1000 + 2.5 * i) * DEG, 2000 - 2.5 * i
    out.append(C._k9_lane_memory(me, sm, cs, 1.0 + 0.1 * i))
  assert any(q.startswith("LM4@") and ":L1" in q for q in out)      # 카메라 y는 오른쪽이 +: 왼쪽 끝 5.3m = 둘째 차로
  sm.pop("modelV2")
  assert C._k9_lane_memory(me, sm, cs, 100.0).startswith("LMERR")   # 자료가 깨져도 주행에는 영향 없음
  me.k9LaneMemMode = 0
  assert C._k9_lane_memory(me, sm, cs, 100.1) == ""
