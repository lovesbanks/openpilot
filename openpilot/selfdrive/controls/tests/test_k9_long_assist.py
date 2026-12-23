"""K9 가감속 보조(12-23): 끼어들기·정체 꼬리·출발 반응·내리막."""
from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.k9_long_assist import CutInWatch, JamWatch, LongAssist, StartBoost, downhill_accel_max, line_gap

L, R = ([0.0, 100.0], [-1.8, -1.8], 0.9), ([0.0, 100.0], [1.8, 1.8], 0.9)


def cut(ys, d=20.0, vo=20.0, v=21.0, left=L):
  w, out = CutInWatch(), []
  for y in ys:
    out.append(w.update(0.05, v, [(7, d, y, vo)], left, R))
  return out


def test_line_gap():
  assert abs(line_gap(3.6, 20.0, L[0], L[1]) - 1.8) < 1e-6
  assert abs(line_gap(-3.0, 20.0, R[0], R[1]) - 1.2) < 1e-6
  assert line_gap(3.0, 200.0, L[0], L[1]) is None


def test_cutin():
  assert all(o is None for o in cut([3.6] * 100))                                     # 나란히 감
  assert all(o is None for o in cut([3.6 + 0.15 * (-1) ** i for i in range(100)]))    # 흔들림
  move = cut([3.6 - 0.03 * i for i in range(60)])                                     # 초당 0.6m로 들어옴
  i = next(i for i, o in enumerate(move) if o is not None)
  assert 3.6 - 0.03 * i > 2.4 and min(o for o in move if o is not None) >= -0.6       # 차선을 넘기 전에
  assert all(o is None for o in cut([3.6 - 0.03 * i for i in range(60)], vo=30.0))    # 우리보다 빠른 차
  assert all(o is None for o in cut([3.6 - 0.03 * i for i in range(60)], left=(L[0], L[1], 0.2)))   # 차선이 안 보임
  w = CutInWatch()
  for y in [3.6 - 0.03 * i for i in range(60)]:
    w.update(0.05, 21.0, [(7, 20.0, y, 20.0)], L, R)
  assert w.limit is not None
  for _ in range(30):
    w.update(0.05, 21.0, [], L, R)
  assert w.limit is None and not w.t


def test_jam():
  run = lambda center, lead=(50.0, 27.0), v=28.0: _jam(center, lead, v)
  assert run([(5, 90.0, 12.0)]) is not None
  assert run([(5, 90.0, 26.0)]) is None        # 비슷하게 감
  assert run([(5, 90.0, 0.0)]) is None         # 멈춰 있는 물체(표지판·고가일 수 있음)
  assert run([(5, 54.0, 12.0)]) is None        # 앞차와 같은 차
  assert run([(5, 90.0, 12.0)], lead=None) is None


def _jam(center, lead, v):
  w = JamWatch()
  for _ in range(20):
    out = w.update(0.05, v, lead, center)
  return out


def test_start():
  b = StartBoost()
  for _ in range(20):
    assert b.update(0.05, 0.0, (4.0, 0.0), False) is None
  assert b.update(0.05, 0.0, (4.4, 1.0), True) is None                                # 아직 1m 안
  assert abs(b.update(0.05, 0.0, (5.2, 1.5), True) - 0.45) < 1e-6
  assert b.update(0.05, 0.0, (5.3, 1.5), False) is None                               # 정지 명령·브레이크면 안 함
  assert b.update(0.05, 0.0, (6.5, 4.0), True) == 0.8
  assert b.update(0.05, 1.0, (7.0, 4.0), True) is None                                # 움직이기 시작하면 원래대로
  b = StartBoost()
  b.update(0.05, 0.0, (4.0, 0.0), True)
  assert sum(b.update(0.05, 0.0, (6.0, 2.0), True) is not None for _ in range(200)) <= 36
  b = StartBoost()
  b.update(0.05, 0.0, (4.0, 0.0), True)
  assert b.update(0.05, 0.0, (5.5, 0.4), True) is None                                # 조금 굴렀다 섬
  assert b.update(0.05, 0.0, None, True) is None


def test_downhill():
  assert downhill_accel_max(1.0, 2.0) == 1.0 and downhill_accel_max(1.0, -0.5) == 1.0
  assert 0.6 < downhill_accel_max(1.0, -3.0) < 0.7
  assert downhill_accel_max(1.0, -9.0) == 0.3 and downhill_accel_max(0.2, -9.0) == 0.2


def sm(**kw):
  line = lambda y: NS(x=[0.0, 100.0], y=[y, y])
  d = dict(carState=NS(vEgo=21.0), carControl=NS(orientationNED=[0.0, -0.06, 0.0]),
           radarState=NS(leadOne=NS(status=True, radar=True, dRel=50.0, vLead=21.0), leadsLeft=[], leadsRight=[], leadsCenter=[]),
           modelV2=NS(laneLines=[line(-5.4), line(-1.8), line(1.8), line(5.4)], laneLineProbs=[0.5, 0.9, 0.9, 0.5]))
  d.update(kw)
  return d


def test_modes():
  a = LongAssist()
  assert a.limits(0.05, sm()) is None and a.accel_max(1.0) == 1.0                     # 설정을 읽기 전에는 아무것도 안 함
  for mode, on in ((1, False), (2, True)):
    a = LongAssist()
    a.modes = {k: mode for k in ("K9CutInMode", "K9JamMode", "K9FastStart", "K9DownhillMode")}
    got = [a.limits(0.05, sm(radarState=NS(leadOne=NS(status=False, radar=False, dRel=0.0, vLead=0.0), leadsRight=[], leadsCenter=[],
                                          leadsLeft=[NS(radarTrackId=3, dRel=20.0, yRel=3.6 - 0.03 * i, vLead=20.0)]))) for i in range(55)]
    assert any(g is not None for g in got) == on and "CUT" in a.state
    assert (a.accel_max(1.0) < 1.0) == on
