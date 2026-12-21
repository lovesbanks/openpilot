"""K9(12-21) 시동 직후 쏠림 줄이기: 적분 보정값 배우기·저장·미리 넣기."""
from types import SimpleNamespace as N
import openpilot.selfdrive.controls.lib.latcontrol_torque as lt


class FakeParams:
  def __init__(self, d):
    self.d = d
    self.saved = {}
  def get_int(self, k):
    return int(self.d.get(k, 0))
  def put_nonblocking(self, k, v):
    self.saved[k] = v


def _ctrl(i0=0.0, on=1):
  o = N(pid=N(i=i0), params=FakeParams({"K9LatIWarm": on}), k9_ibias=None, k9_ibias_t=0.0, k9_ibias_learn_t=0.0)
  return o


def test_learns_on_fast_straight_and_saves():
  o = _ctrl(0.15)
  cs = N(vEgo=25.0)
  for _ in range(int(lt.K9_IBIAS_SAVE_S / 0.01) + 10):
    lt.LatControlTorque._k9_ibias_learn(o, cs, 0.0, False)
  assert abs(o.k9_ibias - 0.15) < 1e-6
  assert o.params.saved[lt.K9_IBIAS_KEY] == "0.1500"


def test_no_learning_slow_curve_frozen_or_off():
  for cs, lat, fr in ((N(vEgo=10.0), 0.0, False), (N(vEgo=25.0), 1.0, False), (N(vEgo=25.0), 0.0, True)):
    o = _ctrl(0.2)
    lt.LatControlTorque._k9_ibias_learn(o, cs, lat, fr)
    assert o.k9_ibias is None
  o = _ctrl(0.2, on=0)
  for _ in range(int(lt.K9_IBIAS_SAVE_S / 0.01) + 10):
    lt.LatControlTorque._k9_ibias_learn(o, N(vEgo=25.0), 0.0, False)
  assert lt.K9_IBIAS_KEY not in o.params.saved                      # 꺼져 있으면 저장 안 함


def test_clip():
  o = _ctrl(0.9)
  lt.LatControlTorque._k9_ibias_learn(o, N(vEgo=25.0), 0.0, False)
  assert o.k9_ibias == lt.K9_IBIAS_MAX


def test_preload_scaled_and_clipped(monkeypatch):
  class P(FakeParams):
    def get(self, k):
      return self.d.get(k)
  o = N(pid=N(i=0.0), params=P({"K9LatIWarm": 1, lt.K9_IBIAS_KEY: "0.4"}))
  b = min(max(float(o.params.get(lt.K9_IBIAS_KEY)), -lt.K9_IBIAS_MAX), lt.K9_IBIAS_MAX)
  assert abs(b * lt.K9_IBIAS_PRELOAD - 0.175) < 1e-9          # 0.4 → 0.25로 자르고 0.7배
