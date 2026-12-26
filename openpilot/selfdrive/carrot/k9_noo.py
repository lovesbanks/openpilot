"""K9 NOO: 경로 쪽으로 미리 차로 옮기기 판단(외부 의존성 없음). 모드 1은 기록만, 모드 2는 판단 결과로 차선변경을 요청.

고속도로에서 분기·진출 5km 전부터 '경로 쪽으로 한 차로씩 미리 옮긴다면 지금 시작할 수 있는가'를 판단해 기록만 한다.
이 파일은 판단만 한다. 실제 차선변경은 desire_helper의 기존 원격 차선변경 요청 경로(안전 확인 포함)가 한다. 당근 원본이 2026-12-07~12-11에 갖고 있던 'ATC pre-lane move'(AtcPreLaneChange)와 같은 조건 순서다.
K9(구형 CAN)는 원본이 요구하는 뒤쪽 거리 신호(tbtRearInputsAvailable)와 차선 종류 시각(laneLineInfoMonoTime)이 없어
원본 조건으로는 절대 시작되지 않는다. 그래서 K9에서 쓸 수 있는 신호(후측방 경고, 앞 레이더, 카메라 차선)만으로 판단해 본다."""
import math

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
NAVI_REC = 0x80        # 티맵 추천 차로(desire_helper.K9_NAVI_REC와 같음)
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


# K9(12-25 진욱님): 지금 몇 차로인지는 카메라가 본 왼쪽 도로 끝까지 거리로 셈. 티맵 '지금 차로'는 로그에서 자주 틀리거나 8초쯤 늦음.
# 로그 00000206: 1차로 2.0~3.7m, 2차로 5.1~6.9m, 3차로 7.4~8.6m. 표준편차가 크면(왼쪽이 열리는 곳 등) 모름으로 봄
CAM_LANE_BANDS = ((1.6, 4.2), (4.8, 6.9), (7.2, 10.0))
CAM_LANE_STD = (0.8, 0.8, 1.0)   # 차로마다 허용하는 흔들림
CAM_LANE_KEEP_S = 3.0        # 잠깐 못 세어도 차로를 옮기지 않았으면 이만큼은 그대로 봄
CAM_LANE_HOLD_S = 1.0
FORK_POINT_M = 180.0         # 티맵 차로 그림의 지점이 분기와 이만큼 안이면 분기 자체의 그림(그림 거리는 3~4초마다만 바뀌어 로그에서 140m까지 어긋남. 12-25: 150 → 180)
CAM_LANE_MEM_S = 30.0        # K9(12-25): 차로를 옮기지 않았으면 마지막으로 센 차로를 이만큼 기억(분기 차로 판단에만 씀)
UNKNOWN_HOLD_M = 1500.0      # 지금 차로를 전혀 모르면 분기가 이보다 멀 때만 기다림(로그 00000206 1118초: 합류해 맨 오른쪽 차로면 여러 번 옮겨야 함)
CAM_SURE_S = 15.0
CAM_MEM_OUT_M, CAM_MEM_OUT_S = 0.9, 3.0   # 도로 끝이 기억한 차로 범위를 이만큼 벗어난 채 이어지면(길이 넓어짐·손으로 옮김) 기억을 버림
STAY_SURE_M = 700.0          # 분기가 이보다 가까우면 차로 번호가 확실할 때만 '그대로 가기'(4차로를 3차로로 잘못 세어 출구를 놓치지 않게)
OTHER_PIC_M = 1500.0         # 분기 그림이 아직 없으면 이보다 멀 때만 그대로 기다림(가까우면 미리 옮김. 출구를 놓치지 않게)


class CamLane:
  """왼쪽부터 센 지금 차로(1~3). 모르면 0. 1초 이어져야 인정하고, 못 세면 3초까지 유지. 차로를 옮기는 중이면 지움."""

  def __init__(self):
    self.lane = self._cand = 0
    self._t = self._keep = 0.0
    self._mem, self._mem_t, self._out_t = 0, 0.0, 0.0

  def known(self):
    """지금 차로. 잠깐 못 세면 옮기지 않은 동안 마지막으로 센 값(30초까지). 로그 00000207 1676초: 2차로인데 왼쪽 도로 끝이 흔들려
    1.6초 놓친 사이 '1·2차로 다 됨' 판단이 풀려 1차로로 옮겨 감."""
    return self.lane or (self._mem if self._mem_t > 0.0 else 0)

  def sure(self):
    """분기 700m 안에서도 믿을 차로. 지금 세고 있거나, 1·2차로로 센 지 15초 안이고 도로 끝이 그 근처에 있으면 그 값(교차검증 12-25,
    로그 00000207 1687초: 도로 끝이 6.6~7.6m로 2·3차로 사이라 16초 못 셈)."""
    return self.lane or (self._mem if self._mem in (1, 2) and self._mem_t > CAM_LANE_MEM_S - CAM_SURE_S and self._out_t <= 0.0 else 0)

  def update(self, dt, left_edge_m, std, moving=False):
    if moving:
      self.__init__()
      return 0
    cand = next((i for i, (a, b) in enumerate(CAM_LANE_BANDS, 1) if a <= left_edge_m <= b and 0.0 <= std <= CAM_LANE_STD[i - 1]), 0)
    self._t = self._t + dt if cand and cand == self._cand else 0.0
    self._cand = cand
    if cand and self._t >= CAM_LANE_HOLD_S:
      self.lane, self._keep = cand, CAM_LANE_KEEP_S
    else:
      self._keep = max(0.0, self._keep - dt)
      if self._keep <= 0.0:
        self.lane = 0
    if self.lane:
      self._mem, self._mem_t, self._out_t = self.lane, CAM_LANE_MEM_S, 0.0
    elif self._mem_t > 0.0:
      a, b = CAM_LANE_BANDS[self._mem - 1]
      # 교차검증(12-25, 로그 00000206 1118초): 1차로로 기억한 채 길이 넓어짐 → 도로 끝이 멀어지면 기억을 버림
      self._out_t = 0.0 if a - CAM_MEM_OUT_M <= left_edge_m <= b + CAM_MEM_OUT_M else self._out_t + dt
      self._mem_t = 0.0 if self._out_t >= CAM_MEM_OUT_S else max(0.0, self._mem_t - dt)
    return self.lane


def route_lanes(lane, dist, behind=100.0):
  """티맵 차로 그림에서 경로로 갈 수 있는 차로 번호(왼쪽부터 1). 추천 표시(0x80)가 있으면 추천 차로만.
  반환 (차로 목록, 전체 차로 수, 분기를 알려 주는 그림인지). 쓸 수 없으면 ([], 0, False)"""
  try:
    if lane is None or not bool(lane.visible):
      return [], 0, False
    n, at = int(lane.count), float(lane.distanceM)
    avail, turn, etc = ([int(v) for v in q] for q in (lane.available, lane.turnInfo, lane.etcInfo))
    if not 1 <= n <= 16 or len(avail) < n or not 0 <= at <= dist + behind:
      return [], 0, False
    turn += [0] * n
    etc += [0] * n
    oks = [i for i in range(1, n + 1) if 0 < avail[i - 1] <= 0x3f and not avail[i - 1] & ~turn[i - 1] and not etc[i - 1] & NAVI_BUS]
    rec = [i for i in oks if etc[i - 1] & NAVI_REC]
    return rec or oks, n, bool(rec) or abs(at - dist) <= FORK_POINT_M
  except Exception:
    return [], 0, False


def lane_sure(lane, live, oks):
  """지금 차로가 갈 수 있는 차로라고 믿어도 되는가. 카메라가 지금 1·2차로로 세고 있거나, 티맵 '지금 차로'도 갈 수 있는 차로일 때.
  3차로는 4차로와 헷갈릴 수 있고(도로 끝이 멀면 9~10m로만 나옴), 기억한 번호는 틀릴 수 있어 티맵도 맞아야 함."""
  try:
    return live in (1, 2) or int(lane.currentLane) in oks
  except Exception:
    return False


def lane_hold(lane, cur, left, dist, live=None):
  """분기 쪽으로 미리 옮기는 것을 멈출 이유. cur: 카메라로 센 지금 차로(0 = 모름).
  'KEEP' 옆 차로는 경로로 갈 수 없는 차로(먼저 빠지는 출구 등)인데 지금 차로는 갈 수 있음, 또는 갈 수 있는 차로가 반대쪽에만 있음
  'STAY' 지금 차로와 옆 차로가 모두 경로로 갈 수 있음 → 지금 차로 그대로. live: 카메라가 지금 세고 있는 차로(기억이면 0)
  ''     막지 않음(그림이나 차로 번호를 모를 때 포함)"""
  oks, n, fork = route_lanes(lane, dist, FORK_POINT_M)      # 그림 거리는 늦게 바뀌어 분기보다 뒤로 보일 수 있음(교차검증 12-25)
  if not oks or cur > n:
    return ""
  if cur < 1:
    # K9(12-25): 갈 수 있는 차로가 여럿인데 지금 차로를 모르면 옮기지 않고 기다림(이미 갈 수 있는 차로에 있을 수 있음)
    return "UNK" if len(oks) >= 2 and dist > UNKNOWN_HOLD_M else ""
  tgt = cur - 1 if left else cur + 1
  if cur not in oks:
    return "" if any(i < cur if left else i > cur for i in oks) else "KEEP"
  if tgt not in oks:
    return "KEEP"
  # K9(12-25 진욱님 "가는 차선으로 바꾸지 말고"): 가운데로 모는 규칙(MID)을 없앰. 지금 차로와 옆 차로가 모두 경로로 갈 수 있으면 그대로 감
  own = abs(float(lane.distanceM) - dist) <= FORK_POINT_M     # 분기 자체의 그림
  if not own and not fork:                                    # 분기 앞 다른 갈림길 그림: 분기에서 어느 차로인지는 아직 모름
    edge = cur - 1 if left else n - cur                       # 분기 쪽 끝까지 남은 차로 수
    return "STAY" if dist > OTHER_PIC_M and edge <= 2 else ""
  if dist > STAY_SURE_M or (own and lane_sure(lane, cur if live is None else live, oks)):
    return "STAY"
  return ""


NEW_LANE_WAIT_S = 40.0       # 막 열린 옆 차로는 이만큼 지켜봄(교차검증: 12초면 합류 차로가 끝나는 곳에서 옮길 수 있음)
NEW_LANE_FREE_M, NEW_LANE_FREE_S = 350.0, 25.0   # 분기가 350m 또는 25초 거리보다 가까우면 기다리지 않음
NEW_LANE_V_MAX = 70.0 / 3.6  # 빠른 길에서는 예전 그대로(교차검증: 두 차로 옮겨야 하는 출구를 놓칠 수 있음)
PUSH_CAR_Y_M, PUSH_CAR_D, PUSH_CAR_S = 3.0, (-3.0, 15.0), 4.0   # 반대쪽 차가 이렇게 붙어 있었으면 핸들 힘은 '피하기'
NO_LANE_M = 1.7              # 내 차선 바깥으로 도로 끝까지 이보다 좁으면 차로 없음


class TwoExit:
  """K9(12-26 진욱님 "맨 오른쪽 차선하고 그다음 차선이 다 가면 굳이 옮기지 말고 그 차선으로", 로그 0000020d 3850초):
  분기로 가는 오른쪽 차로가 둘인데, 맨 끝 차로로 가던 중 오른쪽에 차로가 하나 더 열린 경우 = 지금 차로가 끝에서 두 번째라 그대로 가도 됨.
  카메라가 '지금 몇 차로'를 몰라도 이 순서로 안다. 두 차로 사이는 점선(raw 0). 본선과 출구 사이는 안쪽 점선 + 바깥 실선이라 실선(1)으로 들어와
  구별된다(로그 0000020d 2494·2897·3045초). 나중에라도 오른쪽 선이 실선이 되면 풀려서 원래대로 출구로 들어감."""
  NONE_M, ONE_M = 2.4, 5.2                       # 오른쪽 차선~도로 끝: 이보다 좁으면 차로 없음 / 이 안이면 차로 하나
  NONE_S, OPEN_S, SOLID_S, GONE_S = 1.5, 2.5, 0.3, 1.0
  WAIT_S, LOCK_S, HURRY_S = 2.0, 1.0, 5.5        # 선 종류는 1초쯤 늦게 옴: 열린 뒤 기다리는 시간 / 점선이 이만큼 이어지면 굳힘 / 분기까지 이보다 가까우면 안 기다림

  def __init__(self):
    self.none_t = self.open_t = self.solid_t = self.gone_t = self.dash_t = self.wide_t = 0.0
    self.on = self.wait = False

  @property
  def ready(self):
    return self.on or self.none_t > 0.0

  def update(self, dt, oks, n, own, room, raw, moving, left_s=99.0):
    if moving or not own or n < 3 or not {n - 1, n} <= set(oks) or not math.isfinite(room):
      self.__init__()
      return False
    self.solid_t = 0.0 if raw == 0 else self.solid_t + dt
    self.wide_t = self.wide_t + dt if room > self.ONE_M else 0.0     # 오른쪽에 차로가 둘 이상 = 끝에서 두 번째가 아님
    if room < self.NONE_M:
      if self.gone_t > 0.3:
        self.open_t = 0.0
      self.none_t += dt
      self.gone_t += dt
    else:
      self.gone_t = 0.0
      self.open_t += dt
      if not self.on and room <= self.ONE_M and raw == 0 and self.none_t >= self.NONE_S and self.open_t <= self.OPEN_S:
        self.on = True
      elif not self.on and self.open_t > self.OPEN_S:
        self.none_t = 0.0
    self.dash_t = self.dash_t + dt if self.on and raw == 0 else (self.dash_t if self.dash_t >= self.LOCK_S else 0.0)
    if self.wide_t >= 0.3 or self.gone_t >= self.GONE_S or (self.solid_t >= self.SOLID_S and self.dash_t < self.LOCK_S):
      self.on, self.dash_t = False, 0.0
    self.wait = bool(not self.on and self.none_t >= self.NONE_S and 0.0 < self.open_t < self.WAIT_S and left_s > self.HURRY_S)
    return self.on


class NewLane:
  """K9(12-25) 옆 차로가 막 열렸는지. 로그 00000208(서부간선로): 939초 열린 지 3초 만에 옮기기 시작해 진욱님이 반대로 밈,
  1499초에는 곧 없어지는 합류 차로로 들어가려 해 반대로 밈."""

  def __init__(self):
    self.none_t = 0.0      # '차로 없음'이 이어진 시간
    self.open_t = 1e3      # 열린 뒤 지난 시간(없던 것을 본 적 없으면 큰 값)

  def update(self, dt, line_y, edge_y, line_prob, edge_std, moving=False):
    if moving:
      self.__init__()
      return self.open_t
    self.open_t = min(1e3, self.open_t + dt)
    w = abs(edge_y) - abs(line_y)
    if not (line_prob > 0.5 and edge_std < 1.0 and w == w):
      return self.open_t
    self.none_t = self.none_t + dt if w < NO_LANE_M else 0.0
    if self.none_t >= 1.0:
      self.open_t = 0.0      # 아직 없음 = 열린 지 0초
    return self.open_t

  def wait(self, dist, v):
    return v < NEW_LANE_V_MAX and dist > max(NEW_LANE_FREE_M, v * NEW_LANE_FREE_S) and self.open_t < NEW_LANE_WAIT_S


def car_beside(objs):
  """옆 차가 바짝 붙어 있는가. 로그 00000208 1493~1499초: 왼쪽 2.5m로 지나는 차를 피해 오른쪽으로 민 힘을 '분기로 옮기라'로 알아들음."""
  return any(PUSH_CAR_D[0] < float(o.dRel) < PUSH_CAR_D[1] and abs(float(o.yRel)) < PUSH_CAR_Y_M for o in objs)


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
             traffic=False, learned_here=0.0, navi="", hand_toward=False, beyond=False, hold=""):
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
    elif hold:
      reason = "T" + hold   # K9(12-25) 카메라로 센 차로 + 티맵 그림: 지금 차로를 지킴(TKEEP) / 가운데 차로라 멈춤(TMID)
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
