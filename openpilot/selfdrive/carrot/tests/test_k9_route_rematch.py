from openpilot.selfdrive.carrot.carrot_man import get_path_after_distance, k9_position_ok, k9_rematch_route

M = 1 / 111320.0
LON, LAT = 126.5, 36.0
ROUTE = [(LON, LAT + i * 100 * M) for i in range(240)]      # 북쪽으로 24km 곧은 길


def at(start, pos, hdg=0.0):
  _, i, p = get_path_after_distance(start, ROUTE, pos, 0., hdg)
  return k9_rematch_route(start, i, p, ROUTE, pos, hdg)


def test_zero_position_is_rejected():
  assert not k9_position_ok((0.0, 0.0)) and not k9_position_ok((float('nan'), 36.0)) and k9_position_ok((LON, LAT))


def test_start_index_stuck_far_ahead_recovers():
  """12-25 로그 00000205 96초: 위치 0일 때 240번째 점에 붙어 새 길을 받을 때까지 안 풀림."""
  idx, p, off = at(238, (LON, LAT + 1050 * M))
  assert idx == 10 and not off and abs(p[1] - (LAT + 1050 * M)) < 2 * M


def test_normal_match_is_unchanged_and_far_route_is_off():
  assert at(10, (LON, LAT + 1050 * M))[0] == 10
  assert not at(10, (LON + 90 * M, LAT + 1050 * M))[2]       # 90m 안팎(지도 오차): 그대로 씀
  assert at(10, (LON + 400 * M, LAT + 1050 * M))[2]          # 약 320m 밖: 쓰지 않음
