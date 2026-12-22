"""K9(12-20) NOO 옆 차로 증거: 달리는 옆 차(레이더), 지난번 차로를 옮긴 곳(GPS 기억)."""
from types import SimpleNamespace as N

from openpilot.selfdrive.carrot.k9_noo import NooObserver, side_traffic, TRAFFIC_HOLD_S
from openpilot.selfdrive.carrot.k9_noo_moves import NooMoves
from openpilot.selfdrive.carrot.tests.test_k9_noo import run


def obj(d, y, v_kph):
  return N(dRel=d, yRel=y, vLead=v_kph / 3.6)


def test_side_traffic_moving_only():
  assert side_traffic([obj(40, -3.5, 70)], left=False)            # 오른쪽 차로를 달리는 차
  assert not side_traffic([obj(40, -3.5, 5)], left=False)         # 갓길에 선 차·가드레일(멈춤)
  assert not side_traffic([obj(40, 3.5, 70)], left=False)         # 반대쪽
  assert side_traffic([obj(40, 3.5, 70)], left=True)
  assert not side_traffic([obj(40, -1.0, 70)], left=False)        # 내 차로 안
  assert not side_traffic([obj(40, -7.0, 70)], left=False)        # 두 차로 건너
  assert not side_traffic([obj(200, -3.5, 70)], left=False)       # 너무 멀리
  assert not side_traffic([N(dRel=None, yRel=0, vLead=0)], left=False)   # 이상한 자료
  assert not side_traffic([], left=False)


def test_traffic_overrides_noline_only():
  o = NooObserver()
  assert run(o, lane_seen_frames=3).endswith(":NOLINE")
  assert ":OK" in run(o, lane_seen_frames=3, traffic=True)         # 달리는 옆 차를 봤으면 줄 대신 증거
  r = [run(o, lane_seen_frames=3) for _ in range(int((TRAFFIC_HOLD_S - 1) / 0.05))]
  assert not any(":NOLINE" in x for x in r) and any(":START" in x for x in r)   # 6초 동안 기억, 그 사이 시작
  o.cool_t = 0.0
  o.traffic_t = 1.0
  assert ":OK" in run(o, n=15, lane_seen_frames=3) and run(o, n=10, lane_seen_frames=3).endswith(":NOLINE")      # 기억이 끝나면 다시 막음
  o = NooObserver()
  assert run(o, lane_seen_frames=3, traffic=True, line_raw=1).split(":")[3] == "SOLID"     # 실선은 그대로 막음
  assert run(o, lane_seen_frames=3, traffic=True, bsd=True).split(":")[3] == "BSD"
  assert run(o, lane_seen_frames=3, traffic=True, front_clear=False).split(":")[3] == "FRONT"
  assert run(o, lane_seen_frames=3, traffic=True, is_last_lane=True) == ""                  # 끝 차로면 그대로


def test_learned_here_overrides_noline():
  o = NooObserver()
  r = run(o, lane_seen_frames=3, learned_here=600.0)
  assert r.split(":")[3] == "OK" and r.endswith(":M600")
  assert run(o, lane_seen_frames=3, learned_here=600.0, line_raw=1).split(":")[3] == "SOLID"


def test_noo_moves_learn_and_hit():
  m = NooMoves()
  lat, lon = 34.80000, 127.60000
  m.note_start(lat, lon, 90.0, 'R', 574.0)
  assert m.note_end(True) and len(m.entries) == 1
  assert m.here(lat, lon + 0.001, 90.0, 'R', 600.0) == 574.0        # 약 90m 옆, 남은 거리 비슷
  assert m.here(lat, lon, 90.0, 'L', 600.0) == 0.0                  # 반대쪽 분기
  assert m.here(lat, lon, 270.0, 'R', 600.0) == 0.0                 # 반대 방향 도로
  assert m.here(lat, lon, 90.0, 'R', 900.0) == 0.0                  # 아직 너무 멀리(574+250 초과)
  assert m.here(lat + 0.01, lon, 90.0, 'R', 600.0) == 0.0           # 1km 떨어진 곳
  m.note_start(lat, lon + 0.0005, 90.0, 'R', 520.0)                 # 같은 곳 다시 → 평균
  assert m.note_end(True) and len(m.entries) == 1 and m.entries[0]["n"] == 2 and abs(m.entries[0]["dist"] - 547.0) < 1
  m.note_start(lat, lon, 90.0, 'R', 500.0)
  assert not m.note_end(False) and m.entries[0]["n"] == 2           # 취소된 차선변경은 배우지 않음
  m.note_start(lat, lon, 90.0, 'R', 100.0)                          # 분기 150m 안은 배우지 않음
  assert not m.note_end(True)
  m2 = NooMoves(m.dumps())
  assert m2.entries[0]["n"] == 2 and m2.here(lat, lon, 90.0, 'R', 560.0) > 0
  assert NooMoves("깨진 자료").entries == []
