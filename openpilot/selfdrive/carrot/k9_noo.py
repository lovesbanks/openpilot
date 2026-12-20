"""K9 NOO: 경로 쪽으로 미리 차로 옮기기 판단(외부 의존성 없음). 모드 1은 기록만, 모드 2는 판단 결과로 차선변경을 요청.

고속도로에서 분기·진출 2km 전부터 '경로 쪽으로 한 차로씩 미리 옮긴다면 지금 시작할 수 있는가'를 판단해 기록만 한다.
이 파일은 판단만 한다. 실제 차선변경은 desire_helper의 기존 원격 차선변경 요청 경로(안전 확인 포함)가 한다. 당근 원본이 2026-12-07~12-11에 갖고 있던 'ATC pre-lane move'(AtcPreLaneChange)와 같은 조건 순서다.
K9(구형 CAN)는 원본이 요구하는 뒤쪽 거리 신호(tbtRearInputsAvailable)와 차선 종류 시각(laneLineInfoMonoTime)이 없어
원본 조건으로는 절대 시작되지 않는다. 그래서 K9에서 쓸 수 있는 신호(후측방 경고, 앞 레이더, 카메라 차선)만으로 판단해 본다."""

MAX_DIST_M = 2000.0
CONFIRM_S = 1.0       # 조건이 이만큼 이어지면 예고(GO)
NOTICE_S = 2.0        # 화면 예고 후 이만큼 더 이어지면 시작(START)
COOLDOWN_S = 10.0     # 한 번 시작한 뒤 다음 판단까지
COOLDOWN_NEAR_S = 6.0  # K9(12-19): 분기 1km 안이면 다음 차로로 더 빨리(여러 차로를 옮겨야 할 때 시간 부족 방지)
NEAR_DIST_M = 1000.0
MIN_DIST_M = 150.0    # 분기가 이보다 가까우면 새로 시작하지 않음
TYPES = ("fork left", "fork right", "atc left", "atc right")


class NooObserver:
  def __init__(self):
    self.ok_t = 0.0
    self.cool_t = 0.0
    self.log = ""
    self.side = ""
    self.start = False     # 이번 주기에 시작 요청(모드 2에서만 사용)
    self.notice = False    # 화면 예고 중

  def update(self, dt, atc_type, dist, highway, lateral_active, lane_change_running, earlier_exit,
             is_last_lane, line_raw, lane_seen_frames, side_available, bsd, bsd_hold, side_object, front_clear, hand):
    """돌려주는 값: 기록 문자열("" = 해당 없음). 형식 K9NOO:<L|R>:<남은거리>:<GO|OK|사유>"""
    self.log = ""
    self.start = False
    self.notice = False
    self.cool_t = max(0.0, self.cool_t - dt)
    base = atc_type[:-len(" prepare")] if atc_type.endswith(" prepare") else atc_type
    if base not in TYPES or atc_type.endswith(" canceled") or not highway or not lateral_active or not (0 < dist <= MAX_DIST_M):
      self.ok_t = 0.0
      return ""
    side = 'L' if base in ("fork left", "atc left") else 'R'
    self.side = side
    if is_last_lane:
      reason = "LAST"       # 이미 그쪽 끝 차로: 옮길 필요 없음
    elif self.cool_t > 0:
      reason = "COOL"       # 방금 시작함
    elif dist < MIN_DIST_M:
      reason = "NEAR"       # 분기 직전: 기존 ATC에 맡김
    elif lane_change_running:
      reason = "LC"
    elif earlier_exit:
      reason = "EXIT"       # 더 앞에 다른 출구가 있음
    elif hand:
      reason = "HAND"       # 운전자가 핸들을 잡고 힘을 줌
    elif line_raw != 0:
      reason = "SOLID"      # 차량 카메라가 실선으로 읽음
    elif lane_seen_frames < 20:
      reason = "NOLINE"     # 콤마 카메라가 옆 차로 줄을 1초 이상 보지 못함
    elif not side_available:
      reason = "NOLANE"
    elif bsd or bsd_hold > 0:
      reason = "BSD"        # 후측방 경고(최근 2초 포함)
    elif side_object:
      reason = "SIDE"       # 옆 차로 레이더 물체
    elif not front_clear:
      reason = "FRONT"      # 옆 차로 앞쪽 간격 부족
    else:
      reason = "OK"
    self.ok_t = self.ok_t + dt if reason == "OK" else 0.0
    if reason == "OK" and self.ok_t >= CONFIRM_S + NOTICE_S:
      reason = "START"      # 예고 2초 뒤에도 조건 유지: 시작
      self.start = True
      self.ok_t = 0.0
      self.cool_t = COOLDOWN_NEAR_S if dist < NEAR_DIST_M else COOLDOWN_S
    elif reason == "OK" and self.ok_t >= CONFIRM_S:
      reason = "GO"         # 조건이 1초 이상 이어짐: 화면 예고
      self.notice = True
    if reason == "LAST":
      return ""
    self.log = f"K9NOO:{side}:{int(dist)}:{reason}"
    return self.log
