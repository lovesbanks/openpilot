from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.desire_lib.k9_gap import fixed_beside, target_gap_clear, without_fixed

V = 82 / 3.6
ERR = NS(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False)


def obj(d, kph, y=4.5):
  return NS(status=True, dRel=d, yRel=y, vRel=kph / 3.6 - V, vLead=kph / 3.6)


def clear(*objs, v=V, one=None):
  r = NS(radarErrors=ERR, leadsLeft=list(objs), leadsRight=[], leadLeft=one or NS(status=False), leadRight=NS(status=False))
  return target_gap_clear(without_fixed(r, v), None, v, True)


def test_guardrail_beside_does_not_block():
  """12-25 로그 00000204 1466초: 시속 82, 옆 -1m에 시속 14 물체(중앙분리대)."""
  assert clear(obj(-1.0, 14)) and clear(obj(2.0, 12), one=obj(3.0, 11))


def test_real_cars_still_block():
  assert not clear(obj(-1.0, 80))        # 나란히 가는 차
  assert not clear(obj(-1.0, 27))        # 느린 화물차
  assert not clear(obj(-20.0, 100))      # 뒤에서 오는 차
  assert not clear(obj(11.0, 97))        # 바로 앞 빠른 차
  assert not clear(obj(12.0, 0))         # 앞에 멈춘 차
  assert not clear(obj(-1.0, 14), obj(-1.0, 80))


def test_slow_road_keeps_old_rule_and_bad_values_block():
  assert not fixed_beside(-1.0, 3.0, 40 / 3.6)
  assert not clear(NS(status=True, dRel=float('nan'), yRel=4.0, vRel=0.0, vLead=V))
