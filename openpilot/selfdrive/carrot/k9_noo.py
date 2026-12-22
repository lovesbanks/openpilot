"""K9 NOO: 경로 쪽으로 미리 차로 옮기기 판단(외부 의존성 없음). 모드 1은 기록만, 모드 2는 판단 결과로 차선변경을 요청.

고속도로에서 분기·진출 5km 전부터 '경로 쪽으로 한 차로씩 미리 옮긴다면 지금 시작할 수 있는가'를 판단해 기록만 한다.
이 파일은 판단만 한다. 실제 차선변경은 desire_helper의 기존 원격 차선변경 요청 경로(안전 확인 포함)가 한다. 당근 원본이 2026-12-07~12-11에 갖고 있던 'ATC pre-lane move'(AtcPreLaneChange)와 같은 조건 순서다.
K9(구형 CAN)는 원본이 요구하는 뒤쪽 거리 신호(tbtRearInputsAvailable)와 차선 종류 시각(laneLineInfoMonoTime)이 없어
원본 조건으로는 절대 시작되지 않는다. 그래서 K9에서 쓸 수 있는 신호(후측방 경고, 앞 레이더, 카메라 차선)만으로 판단해 본다."""

MAX_DIST_M = 5000.0   # K9(12-21 진욱님): 2km→5km. 진욱님은 분기 4.4~5.6km 전에 옮김(로그). 한 번에 한 차로, 맨 끝 차로면 멈춤
HAND_TOWARD_S = 1.0   # 분기 쪽으로 미는 손 힘이 이만큼 이어지면 1초 확인도 줄여(0.3초) 바로 시작(안전 확인은 그대로). 교차검증: 0.5초는 커브 보조 힘과 헷갈림
HAND_TOWARD_MAX_ANGLE = 5.0  # 핸들 각도가 이보다 크면(커브) 미는 힘을 '옮기라는 뜻'으로 보지 않음
FAR_DIST_M = 2000.0   # 이보다 멀면 제한속도 80 이상 도로에서만(시내 분기에서 5km 동안 맨 끝 차로에 붙지 않게)
CONFIRM_S = 1.0       # 조건이 이만큼 이어지면 시작(신호가 한순간 튀는 것 거르기)
NOTICE_S = 0.0        # K9(12-22 진욱님 "2초도 길어 바로 차선변경해"): 예고하고 기다리는 시간 없앰(전에는 2초)
ALERT_S = 2.0         # 시작과 동시에 화면·소리 알림을 띄워 두는 시간(기다리지 않음)
COOLDOWN_S = 10.0     # 한 번 시작한 뒤 다음 판단까지
COOLDOWN_NEAR_S = 6.0  # K9(12-19): 분기 1km 안이면 다음 차로로 더 빨리(여러 차로를 옮겨야 할 때 시간 부족 방지)
NEAR_DIST_M = 1000.0
MIN_DIST_M = 150.0    # 분기가 이보다 가까우면 새로 시작하지 않음
TYPES = ("fork left", "fork right", "atc left", "atc right")
# K9(12-20): 옆 차로에 '달리는 차'가 있었다면 차로가 있다는 증거로 쓴다(새 모델은 옆 차로 바깥 줄을 깜빡이듯 잡아 NOLINE이 잦음).
# 갓길·가드레일 물체는 멈춰 있으므로 시속 30 넘게 달리는 물체만 인정. 실선·후측방·옆 차·앞 간격 확인은 그대로.
TRAFFIC_HOLD_S = 6.0         # 마지막으로 본 뒤 이만큼은 '차로 있음'으로 기억
TRAFFIC_MIN_V = 30 / 3.6     # m/s
TRAFFIC_Y = (2.0, 5.5)       # 옆 차로 중심 범위(m, 내 차 기준 좌우 거리)
TRAFFIC_D = (-20.0, 120.0)   # 앞뒤 거리 범위(m)
# K9(12-21 진욱님 "2km 밖은 끝 바로 앞 차로까지만"): 2km 밖에서는 옮겨 갈 차로 너머에 차로가 하나 더 있다는 증거가 있어야 옮김.
# K9는 중간 나들목을 알 수 없어, 5km 전부터 맨 끝 차로로 가면 그 차로가 중간 출구로 빠질 수 있음(교차검증).
# 증거: 카메라로 본 도로 끝까지 폭이 8m 넘게 1초 이상(가까운 쪽·먼 쪽 모두). 레이더 옆 차는 바로 옆 차로만 잡혀 쓸 수 없음(로그 확인)
BEYOND_EDGE_M = 8.0          # 도로 끝까지(가까운 쪽·먼 쪽 중 작은 값). 한 차로+갓길+방호벽 여유가 7.4m까지 나옴
BEYOND_EDGE_S = 1.0          # 도로 끝 증거는 1초 넘게 이어져야(한 순간 튐 무시)
BEYOND_HOLD_S = 8.0
HAND_OK_HOLD_S = 0.3         # 손 힘 시작 때도 안전 조건(옆 차·앞 간격·후측방)은 이만큼 이어져야
HAND_REARM_S = 0.4           # 손 힘으로 시작한 뒤 손을 이만큼 떼야 다음 손 힘 인정


def side_traffic(objects, left, y_range=TRAFFIC_Y):
  """레이더 옆 목록(leadsLeft/leadsRight)에 같은 방향으로 달리는 옆 차로 차가 있는지. 자료가 이상하면 False."""
  try:
    for o in objects:
      y = float(o.yRel) if left else -float(o.yRel)
      if y_range[0] <= y <= y_range[1] and TRAFFIC_D[0] <= float(o.dRel) <= TRAFFIC_D[1] and float(o.vLead) > TRAFFIC_MIN_V:
        return True
  except Exception:
    return False
  return False


NAVI_BUS = 0x40        # 티맵 차로 표시 중 버스전용차로로 추정하는 값(desire_helper.K9_NAVI_BUS와 같음)
NAVI_IN_HOLD_S = 2.0   # 티맵이 '지금 경로 차로'라고 2초 넘게 말해야 멈춤(차로 번호가 가끔 틀림)


def navi_exit_state(lane, left, dist):
  """K9(12-21) 티맵 차로 그림(carrotNavi.laneCurrent)으로 분기 쪽 이동 판단.
  'IN'   지금 차로가 경로(출구) 차로 → 더 옮기지 않음
  'GO'   경로 차로가 분기 쪽에 있음 → 차로가 있다는 증거(옆 차선 줄을 못 봐도 됨)
  'AWAY' 경로 차로가 반대쪽에만 있음(더 앞 출구로 빠지지 말라는 안내 등) → 옮기지 않음
  'EDGE' 티맵상 분기 쪽에 차로가 없음 → 옮기지 않음
  ''     안내 없음·안내 지점이 분기보다 100m 넘게 뒤 → 원래 규칙"""
  try:
    if lane is None or not bool(lane.visible):
      return ""
    n, cur = int(lane.count), int(lane.currentLane)
    avail = [int(v) for v in lane.available]
    if not 1 <= n <= 16 or not 1 <= cur <= n or len(avail) < n:
      return ""
    if not 0 <= float(lane.distanceM) <= dist + 100:
      return ""
    turn = [int(v) for v in lane.turnInfo]
    etc = [int(v) for v in lane.etcInfo]
    def ok(i):
      a = avail[i - 1]
      t = turn[i - 1] if i - 1 < len(turn) else 0
      e = etc[i - 1] if i - 1 < len(etc) else 0
      return 0 < a <= 0x3f and not a & ~t and not e & NAVI_BUS
    oks = [i for i in range(1, n + 1) if ok(i)]
    if not oks:
      return ""
    if cur in oks:
      return "IN"
    if (left and cur == 1) or (not left and cur == n):
      return "EDGE"
    toward = any(i < cur for i in oks) if left else any(i > cur for i in oks)
    return "GO" if toward else "AWAY"
  except Exception:
    return ""


class NooObserver:
  def __init__(self):
    self.ok_t = 0.0
    self.cool_t = 0.0
    self.log = ""
    self.side = ""
    self.start = False     # 이번 주기에 시작 요청(모드 2에서만 사용)
    self.notice_s = NOTICE_S   # 시작 전에 더 기다리는 시간. 깜빡이 자동이면 1초(확인 1초 + 1초 = 깜빡이 2초 켠 뒤 옮김)
    self.notice = False    # 화면 예고 중
    self.traffic_t = 0.0   # 옆 차로 달리는 차를 본 기억(초)
    self.navi_in_t = 0.0   # 티맵 '지금 경로 차로' 이어진 시간
    self.navi_go_seen = False  # 이번 분기에서 티맵이 '분기 쪽으로 가야 함'(GO)을 말한 적 있음
    self.hand_notice_t = 0.0   # 손 힘으로 바로 시작한 뒤 화면 알림을 띄울 남은 시간
    self.beyond_t = 0.0        # 옮겨 갈 차로 너머에 차로가 더 있다는 증거를 본 기억(초)

  def update(self, dt, atc_type, dist, highway, lateral_active, lane_change_running, earlier_exit,
             is_last_lane, line_raw, lane_seen_frames, side_available, bsd, bsd_hold, side_object, front_clear, hand,
             traffic=False, learned_here=0.0, navi="", hand_toward=False, beyond=False):
    """돌려주는 값: 기록 문자열("" = 해당 없음). 형식 K9NOO:<L|R>:<남은거리>:<GO|OK|사유>"""
    self.log = ""
    self.start = False
    self.notice = False
    self.cool_t = max(0.0, self.cool_t - dt)
    self.hand_notice_t = max(0.0, self.hand_notice_t - dt)   # 교차검증 2차: 맨 위에서 줄여야 다음 분기로 새지 않음
    self.traffic_t = TRAFFIC_HOLD_S if traffic else max(0.0, self.traffic_t - dt)
    self.navi_in_t = self.navi_in_t + dt if navi == "IN" else 0.0
    self.beyond_t = BEYOND_HOLD_S if beyond and not lane_change_running else max(0.0, self.beyond_t - dt)
    if lane_change_running:
      self.beyond_t = 0.0   # 교차검증 2차: 차로를 옮기는 중에 본 증거는 옛 차로 기준이라 버림
    base = atc_type[:-len(" prepare")] if atc_type.endswith(" prepare") else atc_type
    if base not in TYPES or atc_type.endswith(" canceled") or not highway or not lateral_active or not (0 < dist <= MAX_DIST_M):
      self.ok_t = 0.0
      self.navi_go_seen = False
      return ""
    # 티맵 차로 번호는 가끔 틀림(로그 13번 중 3번 반대): '이미 경로 차로'는 GO를 본 뒤 차로를 옮겨 IN이 됐을 때만 믿음
    if navi == "GO":
      self.navi_go_seen = True
    if navi == "IN" and not self.navi_go_seen:
      navi = ""
      self.navi_in_t = 0.0
    side = 'L' if base in ("fork left", "atc left") else 'R'
    if side != self.side:
      self.traffic_t = TRAFFIC_HOLD_S if traffic else 0.0
      self.beyond_t = BEYOND_HOLD_S if beyond else 0.0
      self.navi_go_seen = navi == "GO"
    self.side = side
    if is_last_lane:
      reason = "LAST"       # 이미 그쪽 끝 차로: 옮길 필요 없음
    elif self.navi_in_t >= NAVI_IN_HOLD_S:
      reason = "TIN"        # 티맵: 지금 차로가 이미 출구(경로) 차로
    elif navi in ("AWAY", "EDGE"):
      reason = "T" + navi   # 티맵: 그쪽은 경로 차로가 아님 / 그쪽에 차로 없음
    elif self.cool_t > 0:
      reason = "COOL"       # 방금 시작함
    elif dist < MIN_DIST_M:
      reason = "NEAR"       # 분기 직전: 기존 ATC에 맡김
    elif lane_change_running:
      reason = "LC"
    elif earlier_exit:
      reason = "EXIT"       # 더 앞에 다른 출구가 있음
    elif hand:
      reason = "HAND"       # 운전자가 반대쪽으로 힘을 줌·깜빡이·크게 꺾음(분기 쪽으로 미는 힘은 hand_toward로 따로 받음)
    elif line_raw != 0:
      reason = "SOLID"      # 차량 카메라가 실선으로 읽음
    elif lane_seen_frames < 20 and self.traffic_t <= 0 and learned_here <= 0 and navi != "GO":
      reason = "NOLINE"     # 옆 차로 줄을 1초 이상 보지 못했고, 옆 차로 달리는 차·지난번 옮긴 곳·티맵 경로 차로 안내 모두 없음
    elif not side_available:
      reason = "NOLANE"
    elif bsd or bsd_hold > 0:
      reason = "BSD"        # 후측방 경고(최근 2초 포함)
    elif side_object:
      reason = "SIDE"       # 옆 차로 레이더 물체
    elif not front_clear:
      reason = "FRONT"      # 옆 차로 앞쪽 간격 부족
    elif dist > FAR_DIST_M and self.beyond_t <= 0:
      reason = "FAR"        # 2km 밖: 옮겨 갈 차로가 맨 끝 차로일 수 있음(그 너머 차로 증거 없음) → 2km 안에서 옮김
    else:
      reason = "OK"
    self.ok_t = self.ok_t + dt if reason == "OK" else 0.0
    # K9(12-21 진욱님): 진욱님이 분기 쪽으로 핸들을 밀고 있으면(1초 이상, 호출 쪽에서 확인) 1초 확인도 줄여 바로 시작
    if reason == "OK" and hand_toward and self.ok_t >= HAND_OK_HOLD_S:   # 교차검증 3차: 안전 조건도 0.3초는 이어져야
      self.ok_t = CONFIRM_S + self.notice_s
    if reason == "OK" and self.ok_t >= CONFIRM_S + self.notice_s:
      reason = "START"      # 조건이 1초 이어짐: 바로 시작
      self.start = True
      self.hand_notice_t = ALERT_S   # 시작과 동시에 화면 알림(K9NOOP) 2초
      self.ok_t = 0.0
      self.beyond_t = 0.0
      self.cool_t = COOLDOWN_NEAR_S if dist < NEAR_DIST_M else COOLDOWN_S
    elif reason == "OK" and self.ok_t >= CONFIRM_S:
      reason = "GO"         # 조건이 1초 이상 이어짐: 화면 예고
      self.notice = True
    if self.hand_notice_t > 0:
      self.notice = True
    if reason == "LAST":
      return ""
    self.log = f"K9NOO:{side}:{int(dist)}:{reason}" + (":H" if hand_toward else "") + (":T" if self.traffic_t > 0 else "") + (f":M{int(learned_here)}" if learned_here > 0 else "") + (f":N{navi}" if navi else "")
    return self.log


def exit_keep_block(atc_type, dist, fork_side_is_last, move_left):
  """K9(12-21 진욱님) 출구 쪽 끝 차로에 들어간 뒤에는 분기까지 반대쪽으로 '느린 앞차 추월'을 하지 않는다.
  atc_type: 'fork right prepare' 등, dist: 분기까지 남은 거리(m), fork_side_is_last: 분기 쪽이 맨 끝 차로인지(카메라),
  move_left: 추월하려는 방향이 왼쪽인지. 정지 차량 회피는 이 함수로 막지 않는다(호출 쪽에서 slow: 에만 씀)."""
  try:
    base = atc_type[:-len(" prepare")] if atc_type.endswith(" prepare") else atc_type
    if base not in TYPES or atc_type.endswith(" canceled") or not (0 < float(dist) <= MAX_DIST_M):
      return False
    fork_left = base in ("fork left", "atc left")
    return bool(fork_side_is_last) and move_left != fork_left
  except Exception:
    return False
