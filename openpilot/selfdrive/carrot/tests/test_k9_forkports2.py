"""K9: kan-sky 포크 접목 시험 — 경로 반대 방향 구간 무시, 로터리 통과 후 ATC 속도 풀기, 박자 다시 맞추기."""
import time
from types import SimpleNamespace as NS
from openpilot.selfdrive.carrot.carrot_man import get_path_after_distance, segment_heading_diff
from openpilot.selfdrive.carrot.carrot_serv import CarrotServ
from openpilot.common.realtime import Ratekeeper


def test_heading_diff():
  assert segment_heading_diff((127.0, 35.0), (127.0, 35.001), 0.0) < 1.0      # 북쪽 선분, 북쪽 진행
  assert segment_heading_diff((127.0, 35.0), (127.0, 35.001), 180.0) > 179.0  # 반대 방향


def test_opposite_segment_skipped():
  # 지나온 길(남→북)과 겹치는 돌아오는 구간(북→남)이 같은 자리에 있을 때 진행 방향(북)으로는 앞 구간을 고름
  coords = [(127.0, 35.0), (127.0, 35.002), (127.00001, 35.002), (127.00001, 35.0)]
  pos = (127.000005, 35.001)
  _, idx_n, _ = get_path_after_distance(0, coords, pos, 0.0, 0.0)
  _, idx_s, _ = get_path_after_distance(0, coords, pos, 0.0, 180.0)
  assert idx_n == 0 and idx_s == 2


def _serv():
  s = CarrotServ.__new__(CarrotServ)
  s.rotary_curve_seen = False
  s.rotary_passed = False
  s.rotary_clear_time = 0.0
  s.rotary_dist_last = 0.0
  return s


def _sm(k):
  return {"controlsState": NS(curvature=k)}


def test_rotary_released_after_curve_clears(monkeypatch):
  s = _serv()
  t = [100.0]
  monkeypatch.setattr(time, "monotonic", lambda: t[0])
  assert not s._update_rotary_passed(_sm(0.03), 5, 80)        # 로터리 안 큰 곡률
  assert not s._update_rotary_passed(_sm(0.001), 5, 60)       # 풀리기 시작
  t[0] += 1.1
  assert s._update_rotary_passed(_sm(0.001), 5, 40)           # 1초 넘게 풀림 → 해제
  assert not s._update_rotary_passed(_sm(0.001), 1, 300)      # 다른 안내로 바뀌면 초기화


def test_rotary_not_released_without_curve():
  s = _serv()
  assert not s._update_rotary_passed(_sm(0.001), 5, 200)      # 아직 로터리에 안 들어감


def test_ratekeeper_resyncs_after_stall(monkeypatch):
  t = [0.0]
  monkeypatch.setattr(time, "monotonic", lambda: t[0])
  monkeypatch.setattr(time, "sleep", lambda d: None)
  rk = Ratekeeper(100, print_delay_threshold=None)
  rk.monitor_time()
  t[0] = 0.5                                                   # 0.5초 멈춤
  rk.monitor_time()
  assert rk._next_frame_time > t[0]                            # 밀린 49박자를 몰아서 돌리지 않음
