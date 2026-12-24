"""K9 가감속 보조(12-23): 끼어들기·정체 꼬리·출발 반응·내리막."""
from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.k9_long_assist import CutInWatch, FarLeadWatch, JamWatch, LongAssist, StartBoost, downhill_accel_max, line_gap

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


XS, YS = [0.0, 100.0, 280.0], [0.0, 0.0, 0.0]


def far(points, v=28.5, lead=None, n=60, xs=XS, ys=YS):
  """points(i) → 그 순간의 레이더 점 목록."""
  w, out = FarLeadWatch(), []
  for i in range(n):
    out.append(w.update(0.05, v, lead, points(i), xs, ys))
  return out


def test_far_lead():
  truck = lambda i, y=0.3, vr=-7.2, d=145.0: [(43, d + vr * 0.05 * i, y, vr)]
  out = far(truck)
  first = next(i for i, o in enumerate(out) if o is not None)
  assert 14 <= first <= 18 and all(-0.5 <= o <= -0.15 for o in out[first:])           # 0.8초 확인 뒤 살살
  none = lambda o: all(x is None for x in o)
  assert none(far(lambda i: truck(i, y=3.5)))                                         # 옆 차로
  assert none(far(lambda i: truck(i, vr=-28.5)))                                      # 멈춘 물체(표지판·고가)
  assert none(far(lambda i: truck(i, vr=-2.0)))                                       # 비슷한 속도
  assert none(far(truck, v=18.0))                                                     # 시속 70 아래
  assert none(far(truck, lead=(110.0, 21.0)))                                         # 이미 인정된 앞차가 있음
  assert none(far(lambda i: truck(i, d=80.0)))                                        # 가까운 것은 원래 기능이 맡음
  assert none(far(lambda i: truck(i) if i % 20 < 8 else []))                          # 잠깐씩만 보임
  assert none(far(truck, xs=[0.0, 90.0], ys=[0.0, 0.0]))                              # 모델 길이 거기까지 없음


def test_far_lead_dropout_and_curve():
  truck = lambda i, y=0.3: [(43, 145.0 - 0.36 * i, y, -7.2)]
  out = far(lambda i: truck(i) if i < 25 or i > 50 else [], n=70)
  assert all(o is not None for o in out[20:])                                         # 1~2초 안 보여도 이어 감
  assert far(lambda i: truck(i) if i < 25 else [], n=120)[-1] is None                 # 3초 넘게 안 보이면 그만
  assert far(lambda i: truck(i, 0.3 if i < 25 else 4.0), n=60)[-1] is None            # 옆 차로로 비켜남
  bend = far(lambda i: [(43, 140.0 - 0.36 * i, 7.0, -7.2)], xs=[0.0, 280.0], ys=[0.0, -14.0])
  assert bend[-1] is not None                                                         # 굽은 길에서는 갈 길 기준


def test_far_apply():
  a = LongAssist()
  assert a.far_apply(0.05, 0.2, True) == 0.2
  a.far_limit, t = -0.5, []
  for _ in range(40):
    t.append(a.far_apply(0.05, 0.2, True))
  assert abs(t[-1] + 0.5) < 1e-6 and max(x - y for x, y in zip(t, t[1:])) <= 0.0301   # 천천히
  assert a.far_apply(0.05, -1.2, True) == -1.2                                        # 더 센 감속은 그대로
  a.far_limit = None
  back = [a.far_apply(0.05, 0.2, True) for _ in range(30)]
  assert back[-1] == 0.2 and max(y - x for x, y in zip(back, back[1:])) <= 0.0501 and a.far_now is None
  a.far_limit = -0.3                                                                  # 세게 줄이던 중에 켜져도 그 감속을 붙잡지 않음
  assert a.far_apply(0.05, -2.0, True) == -2.0 and a.far_apply(0.05, 0.2, True) >= -0.3 - 1e-9
  a.far_limit = -0.5
  a.far_apply(0.05, 0.2, True)
  assert a.far_apply(0.05, 0.2, False) == 0.2 and a.far_now is None                   # 가속 페달·정지 명령이면 바로 물러남


def test_far_mode_wiring():
  pt = lambda i: NS(trackId=43, dRel=145.0 - 0.36 * i, yRel=0.3, vRel=-7.2)
  base = sm()
  model = NS(laneLines=[], laneLineProbs=[], position=NS(x=XS, y=YS), meta=NS(laneChangeState=NS(raw=0)))
  for mode, blink, on in ((1, False, False), (2, False, True), (2, True, False)):
    a = LongAssist()
    a.modes = {"K9FarLeadMode": mode}
    for i in range(30):
      class S(dict):
        alive = {"liveTracks": True}
      out = a.limits(0.05, S(base, carState=NS(vEgo=28.5, leftBlinker=blink, rightBlinker=False), modelV2=model, liveTracks=NS(points=[pt(i)]),
                             radarState=NS(leadOne=NS(status=False, radar=False, dRel=0.0, vLead=0.0), leadsLeft=[], leadsRight=[], leadsCenter=[])))
    assert (a.far_limit is not None) == on and (out == 0.0 if on else out is None)
    assert ("FAR" in a.state) == (not blink)
