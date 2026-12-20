from types import SimpleNamespace as NS
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper


def _dh(mode=1):
  dh = DesireHelper.__new__(DesireHelper)
  dh.k9AtcLeftAuto = mode
  dh._k9_left_dash = 0
  dh.k9_live_tracks = NS(points=[])
  return dh


def _run(dh, line, n, tracks=None):
  if tracks is not None:
    dh.k9_live_tracks = tracks
  ok = False
  for _ in range(n):
    ok = dh._k9_left_auto_ok(NS(leftLaneLine=line))
  return ok


def test_needs_dashed_left_line_for_one_second():
  dh = _dh()
  assert not _run(dh, 0, int(1.0 / DT_MDL) - 1)
  assert _run(dh, 0, 1)
  assert not _run(dh, 1, 1)                       # 실선(중앙선 등)이 보이면 즉시 불가
  assert not _run(dh, 0, 5)                       # 다시 1초 기다림


def test_blocks_on_oncoming_radar_or_no_radar_or_off():
  dh = _dh()
  assert _run(dh, 0, 25)
  onc = NS(points=[NS(dRel=90.0, yRel=3.5, vLead=-15.0)])
  assert not _run(dh, 0, 1, onc)                  # 왼쪽에서 마주 오는 차
  same = NS(points=[NS(dRel=40.0, yRel=3.5, vLead=12.0), NS(dRel=60.0, yRel=-3.5, vLead=-15.0)])
  assert _run(dh, 0, 1, same)                     # 같은 방향 차, 오른쪽 물체는 상관없음
  dh.k9_live_tracks = None
  assert not _run(dh, 0, 1)                       # 레이더 자료가 없으면 자동 안 함
  off = _dh(0)
  assert not _run(off, 0, 40)
