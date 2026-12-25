"""12-25 진욱님 "지나온 길도 기억하게": 오른쪽 차로가 새로 생기는 자리 기억."""
import json
import math

from openpilot.selfdrive.carrot.k9_lane_spots import MAX_ENTRIES, STAY_M, LaneSpots
from openpilot.selfdrive.carrot.k9_lane_spots_seed import SEED

DT, V = 0.05, 20.0
LAT0, LON0 = 36.0, 127.0


def drive(z, segs, x0=0.0, fork_at=None, seen=None, limit=80):
  """segs: (거리 m, 내 줄 바깥 폭, 줄 위치, 차선변경). 북쪽으로 달림."""
  x = x0
  for length, w, y, lc in segs:
    for _ in range(int(length / (V * DT))):
      x += V * DT
      fork = max(0.0, fork_at - x) if fork_at else 0.0
      z.update(DT, V, LAT0 + x / 111320.0, LON0, 0.0, limit, y, 0.9, y + w, 0.4, lc, fork)
      if seen is not None:
        seen.append((x, z.advice(fork) if fork else ""))
  return x


def merge(n):
  z = LaneSpots("", [])
  for _ in range(n):
    z.reset()
    drive(z, [(100, .6, 1.6, 0), (200, 3.6, 1.6, 0), (100, .6, 1.6, 0)])
  return z


def test_learns_length_and_says_merge_only_after_two_passes():
  z = merge(1)
  assert len(z.entries) == 1 and abs(z.entries[0][3] - 200) < 30 and z.entries[0][4] == 1 and z.dirty
  for n, want in ((1, set()), (2, {"MERGE"})):
    z = merge(n)
    z.reset()
    s = []
    drive(z, [(100, .6, 1.6, 0), (190, 3.6, 1.6, 0)], fork_at=900, seen=s)
    assert {a for _, a in s if a} == want


def test_go_when_the_lane_reaches_the_fork():
  for n, fork, want in ((1, 320, set()), (2, 320, {"GO"}), (2, 500, set())):   # 100m에서 열려 300m에서 끝남. 애매하면(500m) 예전 규칙
    z = merge(n)
    z.reset()
    s = []
    drive(z, [(100, .6, 1.6, 0), (150, 3.6, 1.6, 0)], fork_at=fork, seen=s)
    assert {a for _, a in s if a} == want, (n, fork)


def test_unseen_edge_and_far_fork_teach_nothing():
  z = LaneSpots("", [])
  drive(z, [(100, .6, 1.6, 0), (60, 3.6, 1.6, 0)])
  for _ in range(1300):
    z.update(DT, V, LAT0, LON0, 0.0, 80, 1.6, 0.9, 5.2, 2.0, 0, 0.0)            # 비·큰 차로 도로 끝이 안 보임
  assert z.entries == [] and z.open is None
  drive(z, [(100, .6, 1.6, 0), (100, 3.6, 1.6, 0), (40, .6, 1.6, 2), (1500, .6, 1.6, 0)], fork_at=1700)
  assert z.entries == []                                                        # 들어간 차로가 합쳐졌을 수 있음
  far = [(100, .6, 1.6, 0), (100, 3.6, 1.6, 0), (40, .6, 1.6, 2), (760, .6, 1.6, 0)]
  drive(z, far, fork_at=1000)
  assert z.entries[0][4] == 1                                                   # 분기까지 멀면 한 번으로는 안 믿음
  z.entries[0][4] = 2
  s = []
  z.reset()
  drive(z, far, fork_at=1000, seen=s)
  assert "GO" in {a for _, a in s} and z.entries[0][4] == 2                     # 기억 때문에 간 것은 다시 세지 않음


def test_wrong_memory_lets_go():
  z = merge(3)
  z.reset()
  s = []
  drive(z, [(100, .6, 1.6, 0), (500, 3.6, 1.6, 0)], fork_at=2000, seen=s)
  assert s[int(250 / (V * DT))][1] == "MERGE" and s[-1][1] == ""              # 기억보다 100m 넘게 이어지면 예전 규칙


def test_disagreeing_pass_lowers_trust():
  z = merge(2)
  z.reset()
  drive(z, [(100, .6, 1.6, 0), (700, 3.6, 1.6, 0), (100, .6, 1.6, 0)])
  assert len(z.entries) == 1 and z.entries[0][4] == 1


def test_entered_exit_lane_is_learned_at_the_fork():
  for segs in ([(60, 3.6, 1.6, 1), (40, 0.6, 1.6, 2)], [(40, 3.6, 0.3, 0), (40, 0.6, 2.5, 0)]):    # 차가 옮김 / 손으로 넘어감
    z = LaneSpots("", [])
    drive(z, [(100, .6, 1.6, 0), (100, 3.6, 1.6, 0)] + segs + [(500, .6, 1.6, 0)], fork_at=700)
    assert len(z.entries) == 1 and z.entries[0][3] > 500 and z.entries[0][4] == 2
  z = LaneSpots("", [])                                                         # 들어갔다가 왼쪽으로 나옴: 안 배움
  drive(z, [(100, .6, 1.6, 0), (100, 3.6, 1.6, 0), (40, .6, 1.6, 2), (300, .6, 1.6, 0), (40, 3.6, 1.6, 3), (400, 3.6, 1.6, 0)], fork_at=700)
  assert z.entries == []


def test_ignores_city_flicker_and_bad_input():
  z = LaneSpots("", [])
  drive(z, [(100, .6, 1.6, 0), (200, 3.6, 1.6, 0), (100, .6, 1.6, 0)], limit=50)
  drive(z, [(100, .6, 1.6, 0), (15, 3.6, 1.6, 0), (100, .6, 1.6, 0)])
  assert z.entries == []
  for bad in (float("nan"), float("inf")):
    z.update(DT, V, bad, bad, 0.0, 80, bad, 0.9, bad, 0.4, 0, 0.0)
  assert z.advice(500) == ""
  for data in ("x", "{}", "[1]", '[["a"]]', "[[1,2,3,4,null]]"):
    assert LaneSpots(data, []).entries == []


def test_seed_and_storage():
  z = LaneSpots("")
  assert len(z.entries) == len(SEED) <= MAX_ENTRIES
  assert all(33 < e[0] < 39 and 124 < e[1] < 132 and 0 <= e[2] < 360 and 0 < e[3] <= STAY_M and e[4] >= 1 for e in SEED)
  back = LaneSpots(z.dumps())
  assert len(back.entries) == len(SEED) and all(math.isclose(a[0], b[0], abs_tol=1e-4) for a, b in zip(back.entries, z.entries))
  mine = LaneSpots(json.dumps([[SEED[0][0], SEED[0][1], SEED[0][2], 900, 3]]))
  assert mine.find(*SEED[0][:3])[3] == 900 and len(mine.entries) == len(SEED)      # 차가 배운 것이 먼저


def test_helper_uses_the_memory():
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
  dh = DesireHelper()
  dh.k9_spots = LaneSpots("", [])
  dh.k9_spots.open, dh.k9_spots.s = [0, 0, 0, True], 10.0
  dh.k9_new_right.open_t, dh._k9_v = 3.0, 14.0
  dh.k9_spots.hit = (500.0, 2)
  assert dh._k9_lane_hold(False, 500.0) == ""           # 분기까지 이어지는 차로: 바로
  dh.k9_spots.hit = (200.0, 2)
  dh.k9_new_right.open_t = 1e3
  assert dh._k9_lane_hold(False, 500.0) == "NEW" and dh._k9_lane_hold(False, 300.0) == ""
  dh._k9_v = 25.0
  assert dh._k9_lane_hold(False, 900.0) == ""           # 시속 70 넘으면 기다리지 않음


def test_push_hint_leaves_at_once_and_needs_a_clear_dashed_lane():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.controls.lib import desire_helper as d
  def run(dh, cs, n):
    for _ in range(n):
      out = dh._k9_why_wait(cs, None)
    return out
  def make(raw=0):
    dh = d.DesireHelper()
    dh.lane_change_state, dh.lane_change_direction = d.LaneChangeState.preLaneChange, d.LaneChangeDirection.right
    dh._k9_why_push = True
    r = dh.right
    r.lane_available = r.lane_change_available = r.lane_change_available_geom = True
    r.lane_line_info_raw, r.lane_line_info_mod, r.lane_exist_count.counter = raw, raw % 10, 40
    return dh, NS(leftBlinker=False, rightBlinker=True, leftBlindspot=False, rightBlindspot=False)
  keep, d.target_front_clear = d.target_front_clear, lambda rs, left=False: True
  try:
    dh, cs = make()
    assert run(dh, cs, 10) == "" and run(dh, cs, 20).endswith(":PUSH")
    cs.rightBlindspot = True
    assert run(dh, cs, 1).endswith(":BSD")
    dh, cs = make(raw=11)
    assert run(dh, cs, 40).endswith(":SOLID")
    for raw in (20, 25):                          # 노란 점선도 안내하지 않음
      dh, cs = make(raw=raw)
      assert run(dh, cs, 40).endswith(":YELLOW")
    for raw, want in ((0, ":CHECK"), (10, ":PUSH")):   # 왼쪽은 흰 점선이 확실할 때만
      dh, cs = make()
      dh.left, dh.right = dh.right, dh.left
      dh.lane_change_direction = d.LaneChangeDirection.left
      dh.left.lane_line_info_raw, cs.leftBlinker, cs.rightBlinker = raw, True, False
      assert run(dh, cs, 40).endswith(want)
    dh, cs = make()
    d.target_front_clear = lambda rs, left=False: False
    assert run(dh, cs, 40).endswith(":CHECK")
    cs.leftBlinker, cs.rightBlinker = True, False
    assert run(dh, cs, 1) == ""
  finally:
    d.target_front_clear = keep


def test_reason_is_shown_instead_of_silence():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.selfdrived import events
  a = lambda ev, txt: events.EVENTS[ev][events.ET.WARNING](None, None, {'modelV2': NS(meta=NS(desireLog=txt))}, True, 0, 0)   # noqa: E731
  E = events.EventName
  for code in events.K9_WHY:
    x = a(E.preLaneChangeRight, f"x |K9WHY:R:{code} |K9BL:R")
    assert x.alert_size == events.AlertSize.small and x.alert_text_1 and "{" not in x.alert_text_1
  assert a(E.preLaneChangeRight, "x").alert_size == events.AlertSize.none == a(E.laneChangeBlocked, "x |K9WHY:R").alert_size
  assert a(E.laneChangeBlocked, "x |K9WHY:L:BSD").audible_alert == events.AudibleAlert.bsdWarning
