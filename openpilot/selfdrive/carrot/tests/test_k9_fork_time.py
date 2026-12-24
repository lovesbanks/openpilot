"""묶음 45: 기억한 나들목에서 깜빡이 2초를 기다린 뒤에도 '늦은 진입 막기'에 걸리지 않을 만큼 천천히 다가가는지."""
from openpilot.selfdrive.carrot import k9_exit_memory as em
from openpilot.selfdrive.carrot.k9_presets import PRESETS


def test_remembered_exit_leaves_room_after_blinker_wait():
  late = [v["K9ForkLateCut"] for _, v in PRESETS if "K9ForkLateCut" in v][-1] * 0.1
  for open_m in (99.0, 120.0, 187.0, 227.0):                     # 로그에서 진출 차로가 열린 거리들
    kph = max(em.APPROACH_MIN_KPH, open_m / em.APPROACH_SEC * 3.6)
    v = kph / 3.6
    left = open_m - 2.0 * v                                      # 깜빡이 2초 뒤 남은 거리
    assert left - max(25.0, v * late) > 5.0, (open_m, kph)
