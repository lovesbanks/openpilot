"""K9(12-21) 비 오는 날 모드, 시내 교차로 앞 가속 안 하기."""
from types import SimpleNamespace as N

from openpilot.selfdrive.carrot.k9_rain import RainState, ON_S, HOLD_S
from openpilot.selfdrive.carrot.carrot_serv import CarrotServ


def test_rain_on_after_3s_and_hold_60s():
  r = RainState()
  for _ in range(int((ON_S - 0.5) / 0.05)):
    assert not r.update(0.05, 1)
  for _ in range(int(1.0 / 0.05)):
    r.update(0.05, 1)
  assert r.rain
  for _ in range(int((HOLD_S - 1) / 0.05)):
    assert r.update(0.05, 0)                 # 간헐 와이퍼·잠깐 끄기
  for _ in range(int(2 / 0.05)):
    r.update(0.05, 0)
  assert not r.rain


def test_rain_ignores_short_blip():
  r = RainState()
  for _ in range(20):
    r.update(0.05, 2)                         # 1초 한 번 닦기(세척 등)
  for _ in range(20):
    r.update(0.05, 0)
  assert not r.rain


class _SM(dict):
  def __init__(self, lane):
    super().__init__(carrotNavi=N(laneCurrent=lane))
    self.alive = {'carrotNavi': lane is not None}


def _serv(lim=50, turn=8, dturn=5000, on=1):
  o = N(k9SignalPrep=on, nRoadLimitSpeed=lim, xTurnInfo=turn, xDistToTurn=dturn)
  return o


def _hold(o, sm, v, ctrl=False, now=0.0):
  return CarrotServ._k9_signal_hold(o, sm, v, ctrl, now)


def test_signal_hold_caps_acceleration_only():
  o = _serv()
  sm = _SM(N(visible=True, distanceM=140))
  assert _hold(o, sm, 46) == 48                      # 들어온 속도 +2
  assert _hold(o, sm, 50, now=1) == 48               # 그 뒤로 더 빨라지지 않음
  assert _hold(o, _SM(N(visible=True, distanceM=400)), 50, now=2) == 250   # 교차로 지남
  assert _hold(o, _SM(N(visible=True, distanceM=100)), 25, now=3) == 40    # 출발 직후: 최소 40


def test_signal_hold_conditions():
  sm = _SM(N(visible=True, distanceM=100))
  assert _hold(_serv(lim=80), sm, 50) == 250          # 시내 아님
  assert _hold(_serv(), sm, 50, ctrl=True) == 250     # 자동차전용도로
  assert _hold(_serv(on=0), sm, 50) == 250
  assert _hold(_serv(turn=1, dturn=120), _SM(None), 50) == 52   # 좌회전 안내만 있어도
  o = _serv(); _hold(o, sm, 50, now=0)
  assert _hold(o, sm, 50, now=25) == 250              # 같은 교차로 20초 넘게 붙잡지 않음
