"""K9 오르막·내리막 가감속 자동 보정(12-24)."""
import math
from pathlib import Path

from openpilot.selfdrive.controls.lib.k9_grade_comp import DOWN_MAX, UP_MAX, GradeComp


def run(deg, accel=0.1, v=25.0, lead=None, on=True, n=600, g=None):
  g = g or GradeComp()
  out = [g.update(0.01, on, accel, v, [0.0, math.radians(deg + 0.5), 0.0], lead) for _ in range(n)]
  return out, g


def test_direction_and_limits():
  assert -0.27 < run(-3.0)[0][-1] < -0.24 and 0.24 < run(3.0)[0][-1] <= 0.25 and abs(run(0.0)[0][-1]) < 1e-9
  assert run(-9.0)[0][-1] == -DOWN_MAX and run(9.0)[0][-1] == UP_MAX
  assert run(-3.0, v=3.0)[0][-1] == 0.0                              # 저속에서는 끔
  assert max(abs(a - b) for a, b in zip(run(-9.0)[0], run(-9.0)[0][1:])) <= 0.005 + 1e-9


def test_never_weakens_braking():
  for lead in (None, 30.0):
    assert run(5.0, accel=-0.3, lead=lead)[0][-1] == 0.0
    assert run(-5.0, accel=-0.3, lead=lead)[0][-1] < 0.0             # 내리막에서는 더 줄임
  assert run(5.0, lead=60.0)[0][-1] == 0.0                           # 앞차가 가까우면 가속 보탬 없음
  assert run(5.0, lead=140.0)[0][-1] > 0.0
  _, g = run(5.0)
  assert g.update(0.01, True, -0.2, 25.0, [0.0, math.radians(5.5), 0.0], None) == 0.0   # 감속 명령이 나오면 바로 뺌


def test_release_is_gradual_while_cruising():
  _, g = run(-6.0)
  a = g.out
  pitch = [0.0, math.radians(-5.5), 0.0]
  out = [g.update(0.01, False, -0.3, 20.0, pitch, None, True) for _ in range(200)]
  assert a <= out[0] <= a + 0.0051 and out[-1] == 0.0                # 정지 명령·당근크루즈로 넘어갈 때 브레이크가 뚝 풀리지 않음
  _, g = run(-6.0)
  assert g.update(0.01, True, -0.3, 20.0, [], None) <= a + 0.0051     # 자세 값이 잠깐 빠져도
  _, g = run(-6.0)
  assert g.update(0.01, False, -0.3, 20.0, pitch, None, False) == 0.0   # 크루즈 해제·페달은 바로 0


def test_off_and_bad_values():
  assert set(run(-5.0, on=False)[0]) == {0.0}
  g = GradeComp()
  assert g.update(0.01, True, 0.1, 25.0, [], None) == 0.0
  assert g.update(0.01, True, 0.1, 25.0, [0.0, float("nan"), 0.0], None) == 0.0
  assert g.update(0.01, True, 0.1, 25.0, [0.0, 0.6, 0.0], None) == 0.0                 # 말이 안 되는 기울기
  assert g.update(0.01, True, float("nan"), 25.0, [0.0, 0.0, 0.0], None) == 0.0


def test_controlsd_names():
  s = (Path(__file__).parents[1] / "controlsd.py").read_text(encoding="utf-8")
  assert "import LongControl, LongCtrlState" in s and s.index("self.k9_grade.update(") < s.index("actuators.accel = float(accel)")
