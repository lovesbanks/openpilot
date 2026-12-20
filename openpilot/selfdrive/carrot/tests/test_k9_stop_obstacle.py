from openpilot.selfdrive.carrot.k9_stop_obstacle import StopJudge, fused_objects, speed_cap_kph

L = ([0.0, 150.0], [-1.75, -1.75]); R = ([0.0, 150.0], [1.75, 1.75]); P = (0.9, 0.9)


def test_fusion_needs_both_sensors_and_a_stopped_camera_lead():
  radar = [(60.0, 0.2, 0.0)]
  assert fused_objects([(0.9, 61.0, 0.1, 0.3)], radar, L, R, P) == [(60.0, 0.2, 0.0)]
  assert fused_objects([], radar, L, R, P) == []                              # 카메라가 못 봄
  assert fused_objects([(0.9, 61.0, 0.1, 23.0)], radar, L, R, P) == []        # 카메라가 본 차는 달리는 중(육교 등 착각 방지)
  assert fused_objects([(0.3, 61.0, 0.1, 0.0)], radar, L, R, P) == []         # 카메라 확신 낮음
  assert fused_objects([(0.9, 61.0, 0.1, 0.0)], radar, L, R, (0.2, 0.9)) == []  # 차로 선이 안 보임


def test_judge_brakes_only_for_in_lane_stopped_objects():
  j = StopJudge(); v = 50 / 3.6; a = None
  for _ in range(15):
    a = j.update(0.05, v, [(40.0, 0.0, 0.0)])
  assert a is not None and -3.5 <= a <= -1.2 and j.state == 'brake' and 0 < speed_cap_kph(j, a) < 50
  j = StopJudge()
  for _ in range(15):
    a = j.update(0.05, v, [(40.0, 2.9, 0.0)])          # 갓길: 대상 아님
  assert a is None and j.state == 'idle'
  j = StopJudge()
  for _ in range(15):
    a = j.update(0.05, v, [(40.0, 0.0, 15.0)])         # 달리는 차: 대상 아님
  assert a is None
  j = StopJudge()
  for _ in range(15):
    a = j.update(0.05, 20 / 3.6, [(20.0, 0.0, 0.0)])   # 시속 30 아래에서는 새로 시작하지 않음
  assert a is None and j.state == 'watch'
  j = StopJudge()
  for _ in range(15):
    a = j.update(0.05, 100 / 3.6, [(50.0, 0.0, 0.0)])  # 너무 늦게 보임
  assert j.state == 'late' and a == -3.5
