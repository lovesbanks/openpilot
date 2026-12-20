import json
from openpilot.selfdrive.carrot.k9_curve_learn import CurveLearner
from openpilot.selfdrive.carrot.k9_exit_memory import approach_speed_kph


def _pass(learner, v_in, v_min, radius, limit, driver=True):
  k = 1.0 / radius
  for i in range(60):                        # 3초 커브
    v = v_in + (v_min - v_in) * min(1.0, i / 30)
    learner.update(0.05, v, k, driver, False, limit)
  return learner.update(0.05, v_min, 0.0, driver, False, limit)


def test_legacy_data_never_lowers():
  # 기존 자료(제한속도에 걸린 통과일 수 있음)는 기존 설정보다 낮으면 쓰지 않는다
  data = json.dumps({"150-250": [0.6, 0.7, 0.8, 0.9, 1.0, 1.1], "100-150": [1.6, 1.7, 1.9, 2.0, 2.1]})
  l = CurveLearner(data); l.base = 1.58
  assert l.budget(1 / 200) is None
  assert l.budget(1 / 120) == 1.9            # 중앙값이 기존 설정보다 높으면 높이기
  l.base = 0.0
  assert l.budget(1 / 120) is None           # 기준을 모르면 높이지도 않음


def test_curve_bound_samples_apply_both_ways():
  l = CurveLearner(""); l.base = 1.58
  for _ in range(5):
    assert _pass(l, 20.0, 16.0, 200, 80)     # 제한 80 도로에서 72 → 58km/h로 줄임: 커브가 속도를 정함
  assert len(l.bound[3]) == 5
  got = l.budget(1 / 200)
  assert got is not None and abs(got - 20.0 * 20.0 / 200) < 0.05   # 그 커브에서 겪은 가장 큰 옆 방향 가속(높이기)
  # 제한속도에 걸린 통과(제한 60, 시속 58 유지)는 낮추는 자료로 쓰지 않음
  m = CurveLearner(""); m.base = 1.58
  for _ in range(6):
    assert _pass(m, 16.1, 16.1, 300, 60)
  assert len(m.samples[4]) == 6 and len(m.bound[4]) == 0 and m.budget(1 / 300) is None
  # 정체·신호 대기처럼 제한속도의 60% 아래에서 줄인 것은 커브 자료가 아님
  q = CurveLearner(""); q.base = 1.58
  for _ in range(6):
    assert _pass(q, 10.0, 8.5, 300, 80)
  assert len(q.bound[4]) == 0
  # 낮추는 폭은 기존 설정의 15%까지만
  r = CurveLearner(""); r.base = 1.58
  for _ in range(5):
    assert _pass(r, 15.0, 13.0, 300, 80)     # 옆 방향 가속 0.75
  assert abs(r.budget(1 / 300) - 0.85 * 1.58) < 1e-6
  # 저장·읽기에 커브 통과 자료가 남는다
  n = CurveLearner(l.dump()); assert len(n.bound[3]) == 5


def test_exit_memory_approach_speed():
  entries = [{"lat": 34.98753, "lon": 127.512558, "hdg": 101.0, "side": "R", "dist": 100.0, "n": 1}]
  # 저장 지점 약 500m 앞(서쪽), 남은 거리 600m → 같은 나들목
  got = approach_speed_kph(entries, 34.98753, 127.512558 - 0.0055, 100.0, "R", 600.0)
  assert got is not None and abs(got[0] - 60.0) < 1e-6 and got[1] == 100.0
  assert approach_speed_kph(entries, 34.98753, 127.512558 - 0.0055, 100.0, "L", 600.0) is None      # 반대쪽
  assert approach_speed_kph(entries, 34.98753, 127.512558 - 0.0055, 280.0, "R", 600.0) is None      # 반대 방향
  assert approach_speed_kph(entries, 34.90, 127.512558, 100.0, "R", 600.0) is None                  # 다른 곳(약 10km)
  assert approach_speed_kph(entries, 0.0, 0.0, 100.0, "R", 600.0) is None                           # GPS 없음
  far = [{"lat": 35.0, "lon": 127.0, "hdg": 0.0, "side": "R", "dist": 30.0, "n": 1}]
  assert approach_speed_kph(far, 35.0, 127.0, 0.0, "R", 50.0)[0] == 55.0                            # 최저 55
