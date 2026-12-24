"""K9 옆 카메라(2026-12-24 진욱님): 계기판에 후측방 카메라 화면만 부름. 깜빡이·화살표·소리 신호(0x541)는 쓰지 않는다.

로그 00000201에서 0x4BA 첫 바이트가 1 = 꺼짐, 2 = 왼쪽, 3 = 오른쪽. 이 신호만으로 화면이 뜨는지는 실차에서 확인해야 한다.
판다가 순정 0x4BA 바로 뒤에 붙여 보내므로(safety_hyundai.h k9_sidecam_*) 여기서는 원하는 상태를 이어서 알려 주기만 한다.
"""
SIDECAM = 0x4BA
PERIOD_NS = 80_000_000       # 판다는 0.15초 안의 요청만 씀
HOLD_NS = 1_500_000_000      # 요청이 잠깐 끊겨도 화면이 깜빡이지 않게
OFF, AUTO, ALWAYS_LEFT, ALWAYS_RIGHT = 0, 1, 2, 3
LEFT, RIGHT = 1, 2


def frame(side):
  return SIDECAM, bytes([2 if side == LEFT else 3]) + bytes(7), 0


class K9SideCam:
  def __init__(self):
    self.last = 0
    self.side, self.side_ts = 0, 0

  def update(self, mode, request, now, drive, parked, driver_lamp, blind_l=False, blind_r=False):
    """mode: 설정값. request: 차가 옮기거나 도는 쪽(0 없음). blind_l/r: 그쪽 후측방 경고등(옮기는 쪽이 먼저). 운전자 깜빡이·비상등이 켜지면 순정 화면에 맡긴다."""
    if mode not in (AUTO, ALWAYS_LEFT, ALWAYS_RIGHT) or driver_lamp or not (drive or parked):
      self.side = 0
      return []
    if request not in (LEFT, RIGHT):
      if blind_l and blind_r:        # 양쪽이면 보던 쪽을 그대로(왔다 갔다 하지 않게)
        request = self.side or (RIGHT if mode == ALWAYS_RIGHT else LEFT)
      else:
        request = LEFT if blind_l else RIGHT if blind_r else 0
    if drive and request:
      self.side, self.side_ts = request, now
    elif self.side and now - self.side_ts > HOLD_NS:
      self.side = 0
    side = self.side or {ALWAYS_LEFT: LEFT, ALWAYS_RIGHT: RIGHT}.get(mode, 0)
    if not side or (self.last and 0 <= now - self.last < PERIOD_NS):
      return []
    self.last = now
    return [frame(side)]
