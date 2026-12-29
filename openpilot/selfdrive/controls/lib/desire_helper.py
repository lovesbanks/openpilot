import math
from collections import deque  # K9
import time
from dataclasses import replace

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.common.params import Params
from openpilot.common.tbt_signal import lane_request, bluetooth_lane_direction
from openpilot.selfdrive.carrot.bluetooth.model import CommandReader, RUNTIME, read_json
from openpilot.selfdrive.carrot.bluetooth.physical import HOLD_PATH
from openpilot.selfdrive.controls.lib.desire_lib.boundary_indicator import BoundaryIndicator
from openpilot.selfdrive.controls.lib.desire_lib.boundary_lane import MANUAL_INDICATOR_MIN_SPEED
from openpilot.selfdrive.controls.lib.desire_lib.indicator_observer import ModelIndicator
from openpilot.selfdrive.controls.lib.desire_lib.assistant_lane import AssistantLane
from openpilot.selfdrive.controls.lib.desire_lib.tesla_turn import TeslaTurnJourney

from openpilot.selfdrive.controls.lib.desire_lib.constants import (
  LaneChangeState, LaneChangeDirection, TurnDirection,
  LANE_CHANGE_SPEED_MIN, LANE_CHANGE_TIME_MAX, LANE_WIDTH_KR,
  BLINKER_NONE, BLINKER_LEFT, BLINKER_RIGHT,
  DESIRES, TURN_DESIRES
)
from openpilot.selfdrive.controls.lib.desire_lib.side_state import SideState
from openpilot.selfdrive.controls.lib.desire_lib.atc_gap import target_front_clear
from openpilot.selfdrive.controls.lib.desire_lib.maneuver_classifier import classify_maneuver_type
from openpilot.selfdrive.controls.lib.desire_lib.lever import LEVER_REQUEST_WAIT_S, LaneCrossing, LeverForcedTurn, LeverRequestWait, lever_maneuver
from openpilot.selfdrive.controls.lib.desire_lib.k9_passed_car import HandCross, PassedCar
from openpilot.selfdrive.controls.lib.desire_lib.k9_return_rule import SlowRight, ReturnFront, front_car, set_speed_ms
from openpilot.selfdrive.controls.lib.desire_lib.lead_avoid import LeadAvoidJudge, AvoidConfig, AvoidInput  # K9
from openpilot.selfdrive.controls.lib.desire_lib.edge_avoid import EdgeAvoider, EdgeConfig, EdgeInput  # K9
from openpilot.selfdrive.controls.lib.desire_lib.exit_hug import ExitHug  # K9
from openpilot.selfdrive.controls.lib.desire_lib.k9_lane_keep import RampCenter, beside, TruckShift, ROAD_LAT, ROAD_PRIOR, ROAD_WIDE_M, ONC_HOLD_S, oncoming, road_curve_ok  # K9(12-23)
from openpilot.selfdrive.controls.lib.desire_lib.k9_left_mark import LeftMark
from openpilot.selfdrive.carrot.lane_type import marking as k9_marking
from openpilot.selfdrive.controls.lib.desire_lib.k9_color_road import ColorRoad  # K9
from openpilot.selfdrive.controls.lib.desire_lib.k9_merge import MergeAssist  # K9
from openpilot.selfdrive.controls.lib.desire_lib.k9_merge_yield import CamPoor, MergeYield  # K9(12-24)
from openpilot.selfdrive.carrot.k9_exit_memory import ExitMemory  # K9
from openpilot.selfdrive.carrot.k9_turn_memory import TurnMemory, over_curvature  # K9
from openpilot.selfdrive.controls.lib.desire_lib.k9_gap import fixed_beside, target_gap_clear, without_fixed  # K9
from openpilot.selfdrive.carrot.k9_noo import NooObserver, side_traffic, navi_exit_state, exit_keep_block  # K9
from openpilot.selfdrive.carrot.k9_noo import HAND_TOWARD_S as K9_NOO_HAND_TOWARD_S, HAND_TOWARD_MAX_ANGLE as K9_NOO_HAND_MAX_ANGLE, FAR_DIST_M as K9_NOO_FAR_DIST_M  # K9(12-21)
from openpilot.selfdrive.carrot.k9_noo import BEYOND_EDGE_M as K9_NOO_BEYOND_EDGE_M, BEYOND_EDGE_S as K9_NOO_BEYOND_EDGE_S, HAND_REARM_S as K9_NOO_HAND_REARM_S  # K9(12-21)
from openpilot.selfdrive.controls.lib.desire_lib.lead_avoid import PassLaneTimer
from openpilot.selfdrive.carrot.k9_noo import CamLane, FORK_POINT_M, TwoExit, NEW_LANE_FREE_M, NEW_LANE_FREE_S, NEW_LANE_V_MAX, NewLane, PUSH_CAR_S as K9_PUSH_CAR_S, car_beside, lane_hold, route_lanes  # K9(12-25) 카메라로 센 차로 + 티맵 차로 그림
from openpilot.selfdrive.carrot.k9_lane_spots import LaneSpots   # K9(12-25) 오른쪽 차로가 새로 생기는 자리 기억
from openpilot.selfdrive.carrot.k9_noo_moves import NooMoves  # K9(12-20) 분기 쪽 차로 옮긴 곳 기억

# Without a model-detected crossing, a lever press this early in laneChangeFinishing is still the driver
# re-lighting the lamp of the change that just crossed, not a request for the next one.
STALK_QUEUE_GUARD_S = 0.3
# An accepted App action may wait for interlocks, but must not start unexpectedly much later.
AUTO_APP_WAIT_S = 10.0
ATC_DASHED_CONFIRM_S = 0.2
K9_EXIT_SOLID_MAX_M = 250.0      # K9ExitEarly 3: 실선으로 읽혀도 들어가는 것은 분기점 이 거리 안에서만
K9_EXIT_SOLID_EDGE_M = 3.1       # 도로 끝까지 이만큼 열려야 나가는 차로로 봄
K9_EXIT_TRACK_M = 800.0          # 맨 오른쪽 차로로 가고 있는지 보기 시작하는 거리
K9_EXIT_START_MAX_M = 450.0      # 스스로 나가는 차로로 들어가기 시작하는 가장 먼 거리
K9_EXIT_SOLID_EDGE_MAX_M = 5.5   # 이보다 넓으면 차로가 둘 이상(가운데 차로에서 실선을 넘지 않게)


EARLIER_EXIT_ROUTE_WINDOW_M = 250.0  # route exit stub may sit this far from the TBT point (logs: -109..+14 m)
EARLIER_EXIT_MIN_GAP_M = 100.0
EARLIER_EXIT_MARGIN_M = 30.0
EARLIER_EXIT_TAPER_SEARCH_M = 450.0

# K9(ryujmin97 포크 fe1f69b, 339차): 회전 완료 판정 — 회전 쪽 핸들각이 ENTER를 넘었다가 EXIT 아래로 돌아오면 그 회전은 끝
TURN_DONE_ENTER_ANGLE = 45.0  # deg
TURN_DONE_EXIT_ANGLE = 20.0   # deg
TURN_DONE_MIN_SPEED = 2.0     # m/s



K9_NAVI_BUS = 0x40     # 로그상 고속도로 1차로(버스전용차로 자리)에만 나온 표시. 버스차로로 보고 들어가지 않음(확인 전 추정)
K9_NAVI_REC = 0x80     # 티맵 추천 차로(당근 화면이 초록으로 칠하는 표시)


def k9_navi_lane_verdict(lane, left):
  """티맵 차로 안내(carrotNavi.laneCurrent)로 실선 넘어 옮겨도 되는지 판단.
  차로 번호는 왼쪽부터 1(깜빡이 방향과 번호 변화를 로그로 확인함).
  반환: None = 안내 없음(원래 규칙대로), True = 옮길 쪽이 경로 차로라 넘어감, False = 넘지 않음."""
  try:
    if lane is None or not bool(lane.visible):
      return None
    n, cur = int(lane.count), int(lane.currentLane)
    if not 1 <= n <= 16 or not 1 <= cur <= n:
      return None
    turn = [int(v) for v in lane.turnInfo]
    avail = [int(v) for v in lane.available]
    etc = [int(v) for v in lane.etcInfo]
    if len(avail) < n:
      return None
    tgt = cur - 1 if left else cur + 1
    if not 1 <= tgt <= n:
      return False  # 그쪽에 차로가 없다고 안내 중
    def ok(i):
      a = avail[i - 1]
      t = turn[i - 1] if i - 1 < len(turn) else 0
      e = etc[i - 1] if i - 1 < len(etc) else 0
      return 0 < a <= 0x3f and not a & ~t and not e & K9_NAVI_BUS
    def rec(i):
      return i - 1 < len(etc) and bool(etc[i - 1] & K9_NAVI_REC)
    if not ok(tgt):
      return False  # 옮길 차로가 경로에 안 맞거나 버스차로
    if not ok(cur) or (rec(tgt) and not rec(cur)):
      return True   # 지금 차로로는 경로를 못 가거나, 추천 차로가 그쪽
    # 지금 차로도 경로에 맞으면, 경로 차로가 그쪽으로 더 이어질 때만
    side = range(1, cur) if left else range(cur + 1, n + 1)
    other = range(cur + 1, n + 1) if left else range(1, cur)
    return sum(ok(i) for i in side) > sum(ok(i) for i in other)
  except Exception:
    return None


def k9_navi_side_bus(lane, left):
  """K9(12-21) 옮길 옆 차로에 티맵 버스전용차로 추정 표시(0x40)가 있으면 True. 안내 없으면 False."""
  try:
    if lane is None or not bool(lane.visible):
      return False
    n, cur = int(lane.count), int(lane.currentLane)
    if not 1 <= n <= 16 or not 1 <= cur <= n:
      return False
    tgt = cur - 1 if left else cur + 1
    etc = [int(v) for v in lane.etcInfo]
    return 1 <= tgt <= n and tgt - 1 < len(etc) and bool(etc[tgt - 1] & K9_NAVI_BUS)
  except Exception:
    return False


K9_PREP_STABLE_S = 3.0   # 티맵 안내가 3초 넘게 같아야 시작(로그에 2~4초 깜빡 바뀌는 안내가 많음)
K9_PREP_MAX_DIST = 700   # 안내 지점까지 이 거리 안(K9AtcTurnStartDist가 있으면 그 값)
K9_PREP_MIN_DIST = 50    # 교차로 바로 앞(50m 안)에서는 새로 시작하지 않음(로그에 9·20m 앞 요청이 있었음)


def k9_navi_lane_prep(lane):
  """직진 경로인데 지금 차로가 경로에 안 맞을 때(예: 우회전 전용 차로에 갇힘) 옮길 쪽.
  반환 'L'/'R'/None. 지금 차로가 경로에 맞으면 None(추천 차로로 옮기기만을 위해 움직이지 않음)."""
  try:
    if lane is None or not bool(lane.visible):
      return None
    n, cur = int(lane.count), int(lane.currentLane)
    avail = [int(v) for v in lane.available]
    if not 1 <= n <= 16 or not 1 <= cur <= n or len(avail) < n:
      return None
    turn = [int(v) for v in lane.turnInfo]
    etc = [int(v) for v in lane.etcInfo]
    def ok(i):
      a = avail[i - 1]
      t = turn[i - 1] if i - 1 < len(turn) else 0
      e = etc[i - 1] if i - 1 < len(etc) else 0
      return 0 < a <= 0x3f and not a & ~t and not e & K9_NAVI_BUS
    if ok(cur):
      return None
    left = [cur - i for i in range(1, cur) if ok(i)]
    right = [i - cur for i in range(cur + 1, n + 1) if ok(i)]
    if not left and not right:
      return None
    if left and (not right or min(left) <= min(right)):
      return 'L'
    return 'R'
  except Exception:
    return None

K9_ASK_HIDE_S = 3.0      # 추월할 이유가 이만큼 이어서 없으면 안내를 감춤(값이 흔들려도 깜박이지 않게)
K9_ASK_FORGET_S = 20.0   # 이만큼 없으면 잊음(그 전에 다시 생기면 이어서 보여 줌)
K9_RET_AUTO_S = 5.0          # 복귀 안내가 뜬 뒤 깜빡이가 없으면 이만큼 뒤 스스로(12-27 진욱님)
K9_RET_ASK_MAX_S = 12.0      # 그때 오른쪽이 안 비면 여기까지 기다렸다가 거두고, 10초 뒤 다시 살핌
K9_RET_AUTO_MIN_V = 50 / 3.6 # 이보다 느리면(정체·신호) 스스로 복귀하지 않음
K9_FAST_KPH = 12.0           # 앞차가 이만큼 느리면 따라붙기 전에 미리 추월을 권함(전 20)


class DesireHelper:
  _k9_lamp_t = 0.0                   # 왼쪽 깜빡이가 이어서 켜져 있던 시간(초)
  k9_passed_block = (False, False)   # K9(12-25): 막 앞지른 옆 차 기억(왼, 오른). update()가 매번 새로 씀
  def __init__(self, tesla_auto_signals=False, boundary_indicator_supported=False, *, fingerprint='', native_voice_signal=False,
               kick_supported=False):
    self.params = Params()
    self.external_indicator_supported = boundary_indicator_supported
    self.boundary_indicator_supported = boundary_indicator_supported or kick_supported
    self.boundary_indicator_enabled = False
    self.manual_turn_indicator_enabled = False
    journal = read_json(RUNTIME/'boundary-indicator.json', {}) if fingerprint or self.boundary_indicator_supported else {}
    journal = journal if isinstance(journal, dict) else {}
    self.boundary_indicator = BoundaryIndicator(
      journal if self.boundary_indicator_supported or journal.get('voice_fingerprint') == fingerprint else None,
      minimum_speed=MANUAL_INDICATOR_MIN_SPEED)
    self.model_indicator = ModelIndicator()
    self.model_desire_indicator_enabled = False
    self.model_path_indicator_enabled = False
    self.indicator_journal_time = 0.
    self.bluetooth_commands = CommandReader('lane')
    self.assistant_lane = AssistantLane(fingerprint=fingerprint, native_signal=native_voice_signal)
    # Only a car whose carcontroller may kick the lamp (CanfdBlinkerKick: HyundaiSafetyFlags.CANFD_BLINKER_KICK, set by
    # modeld from CarParams) takes lamp ownership for it; every other car keeps the previous lamp interpretation.
    self.kick_supported = kick_supported
    self.tbt_lane_signal = False
    self.tbt_lane_input = False
    self.bluetooth_lane_signal = BLINKER_NONE
    self.manual_indicator_minimum = 0.
    self.frame = 0

    # FSM core
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.lane_change_ll_prob = 1.0
    self.lane_change_delay = 0.0
    self.maneuver_type = "none"  # "none" / "turn" / "lane_change"

    self.desire = log.Desire.none
    self.turn_direction = TurnDirection.none
    self.enable_turn_desires = True
    self.turn_desire_state = False
    self.desire_disable_count = 0
    self.turn_disable_count = 0
    self.turn_blinker = BLINKER_NONE  # K9: turn desire를 낸 깜빡이 방향
    self.turn_angle_reached = False
    self.turn_done = False
    self.turn_done_dist = 0.0

    # per-side states
    self.left = SideState("left")
    self.right = SideState("right")

    # blinker/ATC state (원본 변수들 유지)
    self.blinker_ignore = False
    self.driver_blinker_state = BLINKER_NONE
    self.carrot_blinker_state = BLINKER_NONE
    self.carrot_lane_change_count = 0
    self.carrot_cmd_index_last = 0
    self.atc_type = ""
    self.atc_active = 0  # 0: 없음, 1: ATC 동작, 2: 충돌
    self.atc_done_type = ""  # K9(kan-sky 7c08df2): 맨 끝 차로까지 옮긴 ATC 지시 — 지시가 바뀔 때까지 재시도 안 함
    self.atc_lane_change = False
    self.atc_unverified_lamp = BLINKER_NONE

    # auto lane change
    self.auto_lane_change_enable = False
    self.next_lane_change = False
    self.atc_dashed_count = 0
    self.atc_dashed_time = 0.0
    self.atc_repeat_crossed = False

    # turn-signal lever presses (carState.*BlinkerStalkCount): an explicit request for the next lane change
    self.stalk_counts = None
    self.queued_lane_change = BLINKER_NONE
    self.finishing_timer = 0.0
    self.queued_wait = 0.0
    self.lever_wait = LeverRequestWait()
    self.lever_forced_turn = LeverForcedTurn()
    self.crossing = LaneCrossing()
    self.auto_turn_signal = LaneChangeDirection.none
    self.auto_turn_signal_lane_change = False
    self.blinker_hold_direction = LaneChangeDirection.none  # modelV2.meta.laneChangeBlinkerHold
    self.lever_turn = False  # modelV2.meta.leverTurn: the turn desire comes from a latched lever
    self.tesla_auto_signals = tesla_auto_signals
    self.auto_signal_direction = LaneChangeDirection.none
    self.auto_signal_request_id = 0
    self._auto_signal_counter = time.monotonic_ns()
    self._auto_lane_completed = False
    self._auto_lane_direction = LaneChangeDirection.none
    self._auto_app_direction = BLINKER_NONE
    self._auto_app_wait = 0.0
    self._auto_app_deadline = 0.0
    self._auto_atc_type = ""
    self._driver_signal_counts = None
    self._manual_signal_direction = BLINKER_NONE
    self._manual_signal_grace = 0.0
    self.auto_turn_journey = TeslaTurnJourney()

    # keep pulse
    self.keep_pulse_timer = 0.0

    # params
    self.laneChangeNeedTorque = 0
    self.laneChangeBsd = 0
    self.laneLineCheck = 0
    self.laneChangeDelay = 0.0
    self.blinkerLatchedTurn = 0.0  # m/s, 0 = off
    self.laneChangeLeverWait = False
    self.k9LeadAvoidMode = 0  # K9 앞차 회피: 0 끔, 1 판단만 기록, 2 추월·회피 알림(레버로 확인)

    # K9 앞차 회피 판단부
    self.k9_lead_avoid = LeadAvoidJudge(AvoidConfig(mode=0))
    self._k9_prev_lc = LaneChangeState.off
    self._k9_avoid_dir = ''     # 지금(또는 방금 끝난) 차선변경 방향
    self._k9_avoid_crossed = False   # 지금 차선변경에서 차선을 이미 넘었는지
    self._k9_avoid_cancelled = False
    self._k9_avoid_off_n = 0         # 핸들 보조가 꺼져 있던 주기 수
    self._k9_ret_front, self.k9_ret_stay, self.k9_ret_rear = ReturnFront(), False, False   # K9(12-25) 추월 뒤 복귀 규칙(판단기가 돌 때마다 새로 씀)
    self._k9_exit_right = False
    self._k9_fork_lamp_used = False
    self._k9_fork_lamp = False   # 왼쪽 분기 2km 안에서 진욱님이 켠 왼쪽 깜빡이
    self._k9_passed = (PassedCar(), PassedCar())
    self._k9_cross = HandCross()
    self._k9_avoid_done = False      # 끝났는데 아직 판단부에 알리지 못함(핸들 보조가 잠깐 끊긴 때)
    self.k9AvoidLog = ""
    self._k9_log_frames = 0
    self._k9_ask, self._k9_ask_bad, self._k9_ask_t = False, 0.0, 0.0   # K9(12-25): 깜빡이를 켤 때까지 추월 안내를 화면에 유지(표시만)
    self.k9Prompt = ""          # 예: "slow:laneLeft" (selfdrived가 알림으로 표시)
    self._k9_prompt_frames = 0
    # K9 길가·갓길 정차 차량 비켜가기 (차선 안에서만)
    self.k9EdgeAvoidMode = 0    # 0 끔, 1 판단만 기록, 2 비켜가기 조향
    self.k9_edge = EdgeAvoider(EdgeConfig(mode=0))
    self.k9_hug = ExitHug()
    self.k9AtcLeftAuto = 0
    self._k9_left_dash = 0
    self.k9ExitHugMode = 1
    self.k9ForkLateCut = 20
    self.k9_edge_dk = 0.0       # modeld가 action.desiredCurvature에 더함
    self.k9CenterPassMode = 0   # 중앙선 넘어 비켜가기: 0 끔, 1 판단만, 2 적용(K9EdgeAvoidMode 2와 함께)
    self.k9_live_tracks = None  # modeld가 넣어 줌
    self.k9_navi_lane = None  # modeld가 넣어 줌(티맵 차로 안내, 3초 안 것만)
    # K9(12-23) 교차로 기억: 거들어 준 교차로에서 더 천천히·더 일찍 감기(0 끔, 1 기록만, 2 적용). 고속도로 합류(0 끔, 1 기록만, 2 밀면 옮김, 3 자동)
    self.k9TurnMemMode = 0
    self.k9_turn_mem = None      # 처음 필요할 때 한 번만 읽음
    self._k9_turn_log = 0
    self.k9_turn_early = 0.0     # modeld가 저속 회전 조향 계산에 씀(초). 왼쪽 회전 -, 오른쪽 회전 +
    self.k9_turn_gain = 1.0      # K9(12-25): modeld가 회전 중 조향 목표에 곱함(0.8~1.0, 줄이기만)
    self.k9TruckShift = self.k9RampMemMode = 0   # 화물차 옆 비켜 가기, 램프 가운데 잡기 기억(0 끔, 1 기록만, 2 적용)
    self.k9_truck = TruckShift()
    self._k9_keep_dk = 0.0
    self.k9CurveCenter = 0       # 일반 도로 커브 가운데 잡기(0 끔, 1 기록만, 2 적용)
    self.k9_road_curve = RampCenter("", seed=[], prior=ROAD_PRIOR, lat_max=ROAD_LAT, learn=False, tag="K9CC", wide=ROAD_WIDE_M)
    self._k9_curve_onc = 0.0     # 마주 오는 차를 본 뒤 남은 쉬는 시간(초)
    self.k9_ramp = None          # 처음 필요할 때 한 번만 읽음
    self.k9MergeMode = 0
    self.k9_merge = MergeAssist()
    self._k9_merge_own = False   # 지금 차선변경이 합류가 시작한 것인지
    self._k9_merge_clear = False # 이번 주기에 왼쪽이 비었는지(합류 기준)
    # K9(12-24 진욱님) 합류 차 비켜 주기(0 끔, 1 기록만, 2 적용), 카메라가 차선을 놓치면 알림(0 끔, 1 알림만, 2 알림 + 속도는 carrot_serv)
    self.k9MergeYieldMode = self.k9CamPoorMode = 0
    self.k9_yield = None         # 처음 필요할 때 한 번만 읽음
    self._k9_yield_lamp = False
    self._k9_yield_own = ""      # 지금 차선변경이 비켜 주기가 시작한 것이면 그쪽('L'/'R')
    self._k9_yield_bad = 0
    self._k9_avoid_own = self._k9_ret_again = False   # 추월·복귀가 시작한 이동인지, 옆 차 때문에 멈춘 복귀를 다시 물을지
    self._k9_lamp_tr = 0.0
    self._k9_tunnel = False
    self._k9_ret_latch = False
    self.k9_cam = CamPoor()
    self._k9_cam_hand = 0.0
    self._k9_atc_dist = 0.0
    self._k9_merge_bad = 0
    # K9(12-23) 분리대 있는 80 국도 추월: 차선 색으로 판단해 기록만(차는 움직이지 않음). 색 자료는 modeld가 넣어 줌
    self.k9OvertakeColor = 0
    self.k9_color = ColorRoad()
    self.k9_left_mark = LeftMark()
    self._k9_left_solid_ok = False     # 왼쪽 깜빡이만으로 실선을 넘어도 되는 곳인지(12-27 진욱님)
    self._k9_over_road = False         # 추월하는 도로인지(고속도로 + 왼쪽 선이 흰색인 80 이상 도로)
    self._k9_ret_ask_t = 0.0           # 복귀 안내가 뜬 시간
    self._k9_ret_push_t = 0.0
    self._k9_slow_right = SlowRight()
    self._k9_ret_auto_ok = False       # 깜빡이 없이 스스로 돌아가도 되는 상황인지
    self._k9_color_judge = LeadAvoidJudge(AvoidConfig(mode=1))
    self._k9_color_radar = None
    self._k9_color_go = 0        # '여기서 추월했을 것' 기록을 남길 남은 주기
    self.k9NooNavi = 0
    self.k9OvertakeBusBlock = 0
    self._k9_navi_ok_t = 0.0      # K9(12-21 교차검증): 티맵 차로 번호가 카메라와 맞은 시간
    self.k9_cam_lane = CamLane()
    self.k9_new_right = NewLane()   # 오른쪽 차로가 막 열렸는지(12-25)
    self.k9_spots, self._k9_spots_save_t, self._k9_spot_log = None, 0.0, ""
    self._k9_why_t, self._k9_why, self._k9_why_push = 0.0, "", False   # 깜빡이를 켰는데 안 옮기는 이유(화면용)
    self.k9_pass_lane, self.k9PassLaneMin, self._k9_kr_frames = PassLaneTimer(), 0, 0   # K9(12-25): 1차로에 오래 머물지 않기
    self.k9_navi_trusted = None   # 카메라와 1초 넘게 맞을 때만 티맵 차로 안내를 씀
    # K9 진출 차로 일찍 들어가기: 고속도로 분기에서 진출 차로가 열리기 시작하면(도로 끝이 넓어지면) 바로 차선변경 시작
    self.k9ExitEarly = 1        # 0 끔, 1 켬
    self._k9_exit_edge = deque(maxlen=int(3.0 / DT_MDL))
    self._k9_exit_count = 0
    self._k9_exit_far_count = 0
    self._k9_exit_latch = 0
    self.k9_exit_open = False
    self.k9_exit_wait = False
    # K9 나들목 기억: 진출 차로가 열린 지점을 저장해 두고 다음에 그 지점에서 미리 진입 (0 끔, 1 기록만, 2 적용)
    self.k9ExitMemMode = 0
    self.k9_exit_mem = None       # 처음 필요할 때 한 번만 읽는다
    self._k9_mem_edge = deque(maxlen=int(5.0 / DT_MDL))   # 최근 5초 도로 끝 거리
    self._k9_mem_log_frames = 0
    self._k9_mem_prev_lc = LaneChangeState.off
    # K9 NOO: 분기 5km 전부터 경로 쪽으로 미리 차로 옮기기 (0 끔, 1 기록만, 2 1초 확인 뒤 바로 차선변경 요청, 알림은 움직이는 동안)
    self._k9_noo_frames = 0
    self._k9_noo_move = False   # 지금 차선변경이 NOO가 시작한 것인지
    self._k9_onc_n = 0          # 바로 왼쪽에 마주 오는 차가 이어서 보인 주기 수
    self._k9_onc_ids = {}       # 레이더 물체 번호별로 8~60m에서 마주 오던 주기 수(가까이서 갑자기 생긴 헛것 거르기)
    self._k9_onc_same_n = 0     # 왼쪽에 같은 방향 차가 이어서 보인 주기 수
    self._k9_bl_fsm_t = 0.0     # 경로 차로 변경(분기·시내) 전에 깜빡이를 켜고 본 시간
    self._k9_bl_fsm_key = None  # 그 시간을 세기 시작한 쪽·안내 종류(바뀌면 처음부터)
    self._k9_bl_pre_t = 0.0
    self._k9_bl_pre_block = 0.0
    self._k9_bl_pre = BLINKER_NONE   # 추월·복귀 전에 미리 켜는 깜빡이 쪽
    self._k9_bl_pre_hold = 0
    self._k9_onc_latch = False  # 이번 왼쪽 요청(깜빡이·경로)은 끝날 때까지 막음
    self._k9_onc_prev_lc = LaneChangeState.off
    self._k9_onc_block = False  # 이번 주기에 위 이유로 막았는지(기록용)
    self._k9_onc_t = 0.0        # 바로 왼쪽이 마주 오는 차로라는 기억(초)
    self._k9_noo_against = 0    # NOO 이동 중 반대쪽으로 미는 힘이 이어진 주기 수
    self._k9_avoid_wait = 0       # 정지 차량 회피 알림이 이어진 주기 수
    self.k9OvertakeFast = 0
    self._k9_model = None
    self.k9AutoBlinker = 0          # 1: 차가 스스로 옮기거나 돌 때 깜빡이 요청(K9BL 표시)
    self.k9BlinkerChange = 0        # 1: 운전자가 깜빡이만 켜도 그쪽으로 차로를 바꿈(12-24 되살림, 기본 끔). 2: 추월을 하지 않는 도로에서만(12-25)
    self._k9_road_ok = False        # 지금 도로가 자동 추월을 하는 도로인지(고속도로 등)
    self._k9_lever_wait = False     # 왼쪽 깜빡이가 '추월'로 쓰이는 중(느린 앞차가 있음)
    self._k9_merge_lamp = False     # 합류하려고 켠 깜빡이(꺼질 때까지)
    self.k9BlinkerNoChange = 0      # 1: 운전자 깜빡이만으로는 차로를 바꾸지 않음
    self.k9SideCam = 0              # 1~3: 계기판 옆 카메라(K9SC 표시). 깜빡이와 별개
    self.k9OvertakeLever = 0        # 1: 추월은 진욱님이 왼쪽 깜빡이를 켰을 때만, 복귀는 오른쪽 깜빡이를 켰을 때만(12-25)
    self._k9_bl_turn = BLINKER_NONE
    self._k9_bl_turned = False
    self._k9_bl_hold = 0.0
    self.k9NooMode = 0
    self.k9_noo = NooObserver()
    self._k9_mv = None   # K9(12-20) 차로 옮긴 곳 기억(처음 쓸 때 불러옴)
    self._k9_mv_prev_lc = None
    self._k9_city_left_traffic_t = 0.0   # K9(12-20) 왼쪽 차로 같은 방향 차를 본 기억(초)
    self._k9_city_solid = False
    self._k9_exit_solid = False       # K9(12-26): 오른쪽 분기 나가는 차로가 확실히 열려, 차 카메라가 실선이라 해도 들어감
    self._k9_exit_solid_n = 0
    self._k9_exit_far_n = 0           # 앞쪽 50~75m도 한 차로만큼 확실히 보인 뒤 남은 기억(3초)
    self.k9ExitOnly = True            # 스스로 하는 차로 변경은 오른쪽 분기로 빠져나가기뿐(12-26). False는 원래 동작 시험용
    self._k9_exit_last, self._k9_exit_last_n = False, 0   # 분기 안내 중 맨 오른쪽 차로로 가고 있음(_k9_exit_track)
    self._k9_exit_dist, self._k9_exit_jump_n = 1e9, 0
    self._k9_exit_seen = False        # 맨 오른쪽 차로에서 나가는 차로가 열린 것을 봄
    self._k9_exit_moving = False      # 지금 차선변경이 나가는 차로로 들어가는 것
    self._k9_exit_used = False        # 이 분기에서 이미 오른쪽으로 옮기기 시작했으면 실선은 다시 안 넘음(두 번째 차로·비상주차대 방지)
    self._k9_exit_own = False         # 지금 차선변경이 이 규칙으로 시작한 것
    self._k9_two_blank = 0
    self._k9_two_pic = ([], 0, False)
    self.k9_two_exit = TwoExit()      # 분기로 가는 오른쪽 차로가 둘이고 지금이 끝에서 두 번째인지
    self._k9_prep_side = None     # K9(12-20) 시내 미리 줄 서기: 옮길 쪽('L'/'R')
    self._k9_prep_t = 0.0         # 같은 안내가 이어진 시간
    self._k9_prep_type = ""       # ATC 지시 대신 쓰는 값('atc left'/'atc right')
    self._k9_prep_done_lane = None

    # misc
    self.prev_desire_enabled = False
    self.desireLog = ""

    # externally readable flags
    self.lane_change_available_left = False
    self.lane_change_available_right = False

  # ─────────────────────────────────────────────
  # params/model
  # ─────────────────────────────────────────────
  def _update_params_periodic(self):
    if self.kick_supported or self.boundary_indicator_supported and (self.frame == 1 or self.frame % 20 == 0):
      mode = self.params.get_int("AutoBlinkerControl")
      kick = self.params.get_bool("CanfdBlinkerKick")
      self.manual_indicator_minimum = 2. if self.kick_supported and kick else 0.
      supported = self.kick_supported if kick else self.external_indicator_supported
      lamp_mode = supported and mode in (1, 2) and not self.params.get_bool("CanfdBlinkerControl")
      self.boundary_indicator_enabled = lamp_mode and self.params.get_bool("ManualLaneChangeIndicator")
      self.manual_turn_indicator_enabled = lamp_mode and self.params.get_bool("ManualTurnIndicator")
      self.model_desire_indicator_enabled = lamp_mode and self.params.get_bool("ModelDesireIndicator")
      self.model_path_indicator_enabled = lamp_mode and self.params.get_bool("ModelPathIndicator")
      # Low-speed TBT source waits for this ownership acknowledgement BEFORE
      # sending a lamp-only command. Also restores masks after process restart.
      journal = read_json(RUNTIME/'boundary-indicator.json', {})
      stamp, direction = journal.get('time'), journal.get('mask', journal.get('direction'))
      now = time.monotonic()
      self.tbt_lane_signal = bool(self.kick_supported and kick and mode == 2 and lane_request(journal, now))
      self.bluetooth_lane_signal = bluetooth_lane_direction(journal, now) if self.kick_supported and kick else BLINKER_NONE
      if (type(stamp) in (int, float) and math.isfinite(stamp) and self.indicator_journal_time < stamp <= now and
          now-stamp < 20 and type(direction) is int and direction in (1, 2, 3)):
        self.boundary_indicator.own(now, direction)
        self.indicator_journal_time = stamp
    if self.frame % 100 == 0:
      self.laneChangeNeedTorque = self.params.get_int("LaneChangeNeedTorque")
      self.laneChangeBsd = self.params.get_int("LaneChangeBsd")
      self.laneLineCheck = self.params.get_int("LaneLineCheck")
      self.laneChangeDelay = self.params.get_float("LaneChangeDelay") * 0.1
      self.blinkerLatchedTurn = self.params.get_int("BlinkerLatchedTurn") * CV.KPH_TO_MS
      self.laneChangeLeverWait = self.params.get_bool("LaneChangeLeverWait")
      try:
        self.k9LeadAvoidMode = self.params.get_int("K9LeadAvoidMode")
        self.k9OvertakeAccel = self.params.get_int("K9OvertakeAccel")
      except Exception:
        self.k9LeadAvoidMode = 0
        self.k9OvertakeAccel = 0
      try:
        self.k9EdgeAvoidMode = self.params.get_int("K9EdgeAvoidMode")
      except Exception:
        self.k9EdgeAvoidMode = 0
      try:
        self.k9AtcLeftAuto = self.params.get_int("K9AtcLeftAuto")
      except Exception:
        self.k9AtcLeftAuto = 0
      try:
        self.k9OvertakeFast = self.params.get_int("K9OvertakeFast")
      except Exception:
        self.k9OvertakeFast = 0
      try:
        self.k9OvertakeColor = self.params.get_int("K9OvertakeColor")
      except Exception:
        self.k9OvertakeColor = 0
      try:
        self.k9TurnMemMode = self.params.get_int("K9TurnMemMode")
        self.k9MergeMode = self.params.get_int("K9MergeMode")
        self.k9TruckShift = self.params.get_int("K9TruckShift")
        self.k9RampMemMode = self.params.get_int("K9RampMemMode")
        self.k9CurveCenter = self.params.get_int("K9CurveCenter")
      except Exception:
        self.k9TurnMemMode = self.k9MergeMode = self.k9TruckShift = self.k9RampMemMode = self.k9CurveCenter = 0
      try:
        self.k9MergeYieldMode = self.params.get_int("K9MergeYieldMode")
        self.k9CamPoorMode = self.params.get_int("K9CamPoorMode")
      except Exception:
        self.k9MergeYieldMode = self.k9CamPoorMode = 0
      try:
        self.k9SideCam = self.params.get_int("K9SideCam")
        self.k9AutoBlinker = self.params.get_int("K9AutoBlinker")
        self.k9BlinkerNoChange = self.params.get_int("K9BlinkerNoLaneChange")
      except Exception:
        self.k9AutoBlinker = self.k9BlinkerNoChange = self.k9SideCam = 0
      # 교차검증(12-22): 깜빡이가 실제로 나가는 조건(차 쪽 carcontroller와 같음)일 때만 '깜빡이 먼저 2초'를 씀.
      # 주차 시험 전이거나 시험에서 차가 등을 켰다고 표시하지 않았으면 깜빡이 자동은 꺼진 것으로 보고 원래 시점(알림 5초 등)대로 함
      try:
        k9_park_ok = self.params.get_int("K9BlinkerParkOk")
      except Exception:
        k9_park_ok = 0
      if not ((self.k9AutoBlinker == 1 and k9_park_ok == 1) or (self.k9AutoBlinker >= 2 and k9_park_ok >= 1)):
        self.k9AutoBlinker = 0
      if self.k9AutoBlinker > 0:
        self.k9BlinkerNoChange = 1   # 교차검증(12-22): 차가 깜빡이를 켜는 동안에는 깜빡이만으로 옮기는 기능을 반드시 끔(연달아 옮김 방지)
      # K9(12-23 진욱님): 바깥 등이 안 켜질 때 쓰는 방식. 깜빡이를 켜면 상황을 보고 추월, 복귀·시내 경로 이동은 깜빡이 없이.
      # 깜빡이 = '추월해라'는 답으로만 받으므로(안전 확인은 그대로) 깜빡이만으로 그냥 옮기는 기능은 끈 채로 둠
      try:
        self.k9OvertakeLever = self.params.get_int("K9OvertakeLever")
      except Exception:
        self.k9OvertakeLever = 0
      if self.k9OvertakeLever > 0:
        self.k9AutoBlinker, self.k9BlinkerNoChange = 0, 1
      try:
        # K9(12-25 진욱님 "정속 주행 시간 되면 2차로로 빠지는 로직은 삭제해"): 설정 값과 상관없이 항상 끔.
        # 추월 뒤 복귀는 '진짜 추월한 뒤(50m 앞섬) + 옆 차와 충분히 벌어진 뒤 + 돌아갈 차로 앞에 느린 차가 없을 때'만(판단기)
        self.k9PassLaneMin = 0
      except Exception:
        self.k9PassLaneMin = 0
      # K9(12-24 진욱님): 깜빡이만으로 차로 바꾸기를 되살림(기본 0). 차가 깜빡이를 켜는 동안에는 연달아 옮길 수 있어 쓰지 않음
      try:
        self.k9BlinkerChange = self.params.get_int("K9BlinkerLaneChange") if self.k9AutoBlinker <= 0 else 0
      except Exception:
        self.k9BlinkerChange = 0
      try:
        self.k9CitySolidCross = self.params.get_int("K9CitySolidCross")
      except Exception:
        self.k9CitySolidCross = 0
      try:
        self.k9CityLanePrep = self.params.get_int("K9CityLanePrep")
      except Exception:
        self.k9CityLanePrep = 0
      try:
        self.k9NooNavi = self.params.get_int("K9NooNavi")
      except Exception:
        self.k9NooNavi = 0
      try:
        self.k9OvertakeBusBlock = self.params.get_int("K9OvertakeBusBlock")
      except Exception:
        self.k9OvertakeBusBlock = 0
      try:
        self.k9AtcTurnStartDist = self.params.get_int("K9AtcTurnStartDist")
      except Exception:
        self.k9AtcTurnStartDist = 0
      try:
        self.k9ExitHugMode = self.params.get_int("K9ExitHugMode")
        self.k9ForkLateCut = self.params.get_int("K9ForkLateCut")
      except Exception:
        self.k9ExitHugMode = 0
        self.k9ForkLateCut = 20
      try:
        self.k9CenterPassMode = self.params.get_int("K9CenterPassMode")
      except Exception:
        self.k9CenterPassMode = 0
      try:
        self.k9ExitEarly = self.params.get_int("K9ExitEarly")
      except Exception:
        self.k9ExitEarly = 0
      try:
        self.k9ExitMemMode = self.params.get_int("K9ExitMemMode")
      except Exception:
        self.k9ExitMemMode = 0
      try:
        self.k9NooMode = self.params.get_int("K9NooMode")
      except Exception:
        self.k9NooMode = 0
      if self.k9ExitOnly:
        self._k9_exit_only()

  def _k9_exit_only(self):
    """K9(12-26 진욱님 "분기 빠져나가는 것만 자동으로, 다른 건 모두 항목 지워버려, 내가 알아서 차선변경할게",
    "분기 맨 오른쪽 차선으로 자동 유도하는 기능도 지워"): 차에 저장된 설정값과 상관없이 스스로 옮기는 기능을 모두 끈다.
    남는 것: 맨 오른쪽 차로에서 나가는 차로가 열리면 들어가기, 깜빡이를 켜면 바로 차로 바꾸기, 차로 안에서 비켜 가기.
    12-26 밤 진욱님 "자동추월기능은 남겨놔 자동복귀하고": 추월·복귀(K9LeadAvoidMode 4 등)는 설정값 그대로 둠. 멈춘 차 앞에서 스스로 옮기는 것은 계속 끔."""
    self.k9NooMode = 0                 # 나들목으로 미리 한 차로씩
    self.k9OvertakeColor = 0           # 80 국도 추월 판단 기록
    if self.k9LeadAvoidMode >= 3:
      self.k9OvertakeLever = 1         # 깜빡이 없이는 추월·복귀를 시작하지 않음(저장된 값과 상관없이)
    self.k9PassLaneMin = 0
    self.k9MergeMode = 0               # 고속도로 합류 때 옮기기
    self.k9MergeYieldMode = 0          # 합류 차 비켜 주기
    self.k9CityLanePrep = 0            # 시내 회전 전용 차로 빠져나오기
    self.k9AtcLeftAuto = 0             # 좌회전·왼쪽 분기 차로
    self.k9AtcTurnStartDist = 0        # 좌·우회전 전 차로
    self.k9ExitHugMode = 0             # 분기 앞에서 미리 오른쪽으로 붙기
    self.k9CenterPassMode = 0          # 중앙선 밟고 비켜 가기
    self.k9AutoBlinker = 0             # 차가 깜빡이를 켜는 방식(바깥 등이 안 켜져 쓰지 않음)
    # 진욱님 깜빡이는 어느 길에서나 바로 차로 변경(옆 차·사각지대·차선 확인은 그대로). 느린 앞차가 있거나 추월 뒤 돌아갈 때만 추월·복귀 쪽 확인을 따름
    self.k9BlinkerNoChange = 1 if self.k9LeadAvoidMode >= 4 else 0
    self.k9BlinkerChange = 1
    self.k9NooNavi = 1                 # 분기로 가는 차로가 둘일 때 지금 차로 그대로 가는 데 씀

  def _check_desire_state(self, modeldata, carstate, maneuver_type):
    desire_state = modeldata.meta.desireState
    orientation_rate = abs(modeldata.orientationRate.z[5])
    orientation_rate_future = abs(modeldata.orientationRate.z[15])

    self.turn_desire_state = (desire_state[1] + desire_state[2]) > 0.1

    if maneuver_type == "turn" and abs(carstate.steeringAngleDeg) > 80 and orientation_rate_future < orientation_rate:
      self.turn_disable_count = int(10.0 / DT_MDL)
    else:
      self.turn_disable_count = max(0, self.turn_disable_count - 1)

  # ─────────────────────────────────────────────
  # blinkers/ATC (원본 로직 유지, side 계산은 별개)
  # ─────────────────────────────────────────────
  def _update_driver_blinker(self, carstate, *, valid=True):
    self.tbt_lane_input = False
    lamps = carstate.leftBlinker * 1 + carstate.rightBlinker * 2
    st = self.boundary_indicator.filter_lamp(lamps)
    if self.tesla_auto_signals or self.kick_supported and self.boundary_indicator.blocked:
      driver_lamps = lamps if self.kick_supported else st
      driver = int(getattr(carstate, "turnSignalDriverDirection", 0))
      driver_valid = valid and bool(getattr(carstate, "turnSignalDriverValid", False))
      counts = (getattr(carstate, "leftBlinkerStalkCount", 0), getattr(carstate, "rightBlinkerStalkCount", 0))
      last, self._driver_signal_counts = self._driver_signal_counts, counts
      left_press, right_press = (counts[0] != last[0], counts[1] != last[1]) if last else (False, False)
      press = (BLINKER_LEFT if left_press else BLINKER_RIGHT) if left_press != right_press else BLINKER_NONE
      if driver_lamps == 3:
        self._manual_signal_direction = BLINKER_NONE
        self._manual_signal_grace = 0.0
      elif not driver_valid:
        self._manual_signal_direction = BLINKER_NONE
        self._manual_signal_grace = 0.0
        st = BLINKER_NONE
      elif driver in (1, 2) or press:
        self._manual_signal_direction = driver or press
        self._manual_signal_grace = 1.0
        st = self._manual_signal_direction
      elif driver_lamps == self._manual_signal_direction and driver_lamps:
        st = self._manual_signal_direction
        self._manual_signal_grace = 0.5
      elif st != 3 and self._manual_signal_grace > DT_MDL:
        self._manual_signal_grace -= DT_MDL
        st = BLINKER_NONE
      else:
        self._manual_signal_direction = BLINKER_NONE
        self._manual_signal_grace = 0.0
        st = BLINKER_NONE
    elif self.kick_supported:
      self._manual_signal_direction = BLINKER_NONE
      self._manual_signal_grace = 0.0
      self._driver_signal_counts = (getattr(carstate, 'leftBlinkerStalkCount', 0),
                                    getattr(carstate, 'rightBlinkerStalkCount', 0))
    # An admitted native TBT signal or explicit remote tap is intentional input, unlike
    # manual/model/low-speed indication. Require the real lamp and a neutral,
    # valid driver lever; ordinary lane/BSD/torque/FSM admission still follows.
    requested = self.bluetooth_lane_signal or (BLINKER_RIGHT if self.tbt_lane_signal else BLINKER_NONE)
    if (requested and valid and lamps == requested and st == BLINKER_NONE and
        self._manual_signal_direction == BLINKER_NONE and carstate.vEgo >= LANE_CHANGE_SPEED_MIN and
        (self.bluetooth_lane_signal or not carstate.steeringPressed) and not getattr(carstate, 'blinkerLever', 0) and
        getattr(carstate, 'turnSignalDriverValid', False) and getattr(carstate, 'turnSignalDriverDirection', 0) == 0):
      st = requested
      self.tbt_lane_input = bool(self.tbt_lane_signal and not self.bluetooth_lane_signal)
    changed = st != self.driver_blinker_state
    self.driver_blinker_state = st

    enabled = st in (BLINKER_LEFT, BLINKER_RIGHT)
    if self.laneChangeNeedTorque < 0:
      enabled = False
    return st, changed, enabled

  def _update_stalk(self, carstate, *, valid=True) -> int:
    """Side of a turn-signal lever press since the last update (BLINKER_LEFT/RIGHT), else BLINKER_NONE.

    The lamp-based blinker cannot show a press while the lamp is already flashing (one press flashes
    for ~4 s); the lever counters can, and a counter never misses a press between 20 Hz updates.
    """
    counts = (getattr(carstate, "leftBlinkerStalkCount", None), getattr(carstate, "rightBlinkerStalkCount", None))
    if counts[0] is None or counts[1] is None:
      return BLINKER_NONE
    last, self.stalk_counts = self.stalk_counts, counts
    if last is None:
      return BLINKER_NONE
    if self.tesla_auto_signals or self.kick_supported and self.boundary_indicator.blocked:
      left_press, right_press = counts[0] != last[0], counts[1] != last[1]
      if (carstate.leftBlinker and carstate.rightBlinker) or \
         not valid or not getattr(carstate, "turnSignalDriverValid", False) or left_press == right_press:
        return BLINKER_NONE
      direction = BLINKER_LEFT if left_press else BLINKER_RIGHT
      driver = getattr(carstate, "turnSignalDriverDirection", 0)
      return direction if driver in (0, direction) else BLINKER_NONE
    if counts[0] != last[0]:
      return BLINKER_LEFT
    if counts[1] != last[1]:
      return BLINKER_RIGHT
    return BLINKER_NONE

  @staticmethod
  def _controlled_access_road(carstate):
    return bool(getattr(carstate, "vehicleNaviControlledAccessRoad", False) or getattr(carstate, "naviMotorway", False) or
                getattr(carstate, "vehicleNaviCurveRoadAllowed", False))

  @staticmethod
  def _earlier_exit_zones(points, xd, side):
    """Car-relative [start, end] zones of same-side exits that leave before the route exit, or None without stock data.

    Stubs carry the real branch point and side: the route exit is the stub nearest the TBT point and any same-side
    stub more than EARLIER_EXIT_MIN_GAP_M before it is an earlier exit, blocked from its taper start until just past
    its branch. Without stubs fall back to taper order (the taper ending nearest TBT is the route lane)."""
    stubs = [p for p in points if p.source == 1 and p.side in (0, side) and -60.0 < p.distance <= xd + EARLIER_EXIT_ROUTE_WINDOW_M]
    tapers = [p for p in points if p.source == 2 and p.distance + p.length > -60.0]

    def zone(branch):
      near = [t.distance for t in tapers if branch - EARLIER_EXIT_TAPER_SEARCH_M <= t.distance <= branch + 20.0]
      start = max(near) if near else branch - EARLIER_EXIT_TAPER_SEARCH_M
      return start - EARLIER_EXIT_MARGIN_M, branch + EARLIER_EXIT_MARGIN_M

    if stubs:
      route = min(stubs, key=lambda p: abs(p.distance - xd))
      earlier = [p.distance for p in stubs if p is not route and p.distance < route.distance - EARLIER_EXIT_MIN_GAP_M]
      # Route stub not received yet: an exit taper starting past this stub and ending near TBT is the route lane.
      if route.distance < xd - EARLIER_EXIT_ROUTE_WINDOW_M and any(
          t.distance > route.distance + EARLIER_EXIT_MARGIN_M and abs(t.distance + t.length - xd) < 300.0 for t in tapers):
        earlier.append(route.distance)
      return [zone(d) for d in earlier]
    if tapers:
      route = min(tapers, key=lambda t: abs(t.distance + t.length - xd))
      if abs(route.distance + route.length - xd) > 400.0:
        return None
      return [(t.distance - EARLIER_EXIT_MARGIN_M, min(t.distance + t.length + 150.0, route.distance - 10.0)) for t in tapers
              if t is not route and t.distance + t.length < route.distance + route.length - EARLIER_EXIT_MIN_GAP_M]
    return None

  @staticmethod
  def _into_exit_lane(cs, side):
    """Whether the move toward `side` targets the outermost (exit) lane; unknown lane data counts as yes."""
    line = int(getattr(cs, "rightLaneLine" if side == 2 else "leftLaneLine", 0))
    if line in (15, 25):
      return True
    lane, count = int(getattr(cs, "vehicleNaviCurrentLane", 0) or 0), int(getattr(cs, "vehicleNaviLaneCount", 0) or 0)
    if not 1 <= lane <= count < 15:
      return True
    return lane + 1 >= count if side == 2 else lane - 1 <= 1

  def _earlier_exit(self, cs, nav):
    if not getattr(cs, "vehicleNaviExitPoints", None) or nav.atcType not in ("fork right prepare", "fork left prepare", "fork right", "fork left"):
      return False
    if not self._controlled_access_road(cs):
      return False
    side = 2 if "right" in nav.atcType else 1
    zones = self._earlier_exit_zones(list(getattr(cs, "vehicleNaviExitPoints", None) or []), float(nav.xDistToTurn), side)
    if zones is None:
      # No stock stub/taper positions: legacy pointer heuristic.
      blocked = (cs.vehicleNaviJunctionType == 1 and cs.vehicleNaviJunctionSide in (0, side) and
                 0 <= cs.vehicleNaviJunctionDistance <= 250 and nav.xDistToTurn - cs.vehicleNaviJunctionDistance > 100)
    else:
      blocked = any(start <= 0.0 <= end for start, end in zones)
    return blocked and self._into_exit_lane(cs, side)

  def _update_atc_blinker(self, carrotMan, driver_blinker_state, remote=None):
    atc_type = self._k9_prep_type or carrotMan.atcType   # K9: 시내 미리 줄 서기가 있으면 그 지시를 씀
    atc_blinker_state = BLINKER_NONE
    k9_dist = float(getattr(carrotMan, "xDistToTurn", 0) or 0)

    # K9: 끝난 ATC 지시는 다른 지시로 바뀌면 해제("fork right" ↔ "fork right prepare"는 같은 지시)
    if self.atc_done_type and atc_type.replace(" prepare", "") != self.atc_done_type:
      self.atc_done_type = ""

    # 유지 카운트는 DesireHelper에서 관리
    if self.tesla_auto_signals and self._auto_app_direction:
      atc_blinker_state = self._auto_app_direction
    elif self.carrot_lane_change_count > 0:
      atc_blinker_state = self.carrot_blinker_state
    elif not self.tesla_auto_signals and remote in ('laneLeft', 'laneRight'):
      self.carrot_lane_change_count = int(0.2 / DT_MDL)
      self.carrot_blinker_state = BLINKER_LEFT if remote == 'laneLeft' else BLINKER_RIGHT
      atc_blinker_state = self.carrot_blinker_state
    elif not self.tesla_auto_signals and carrotMan.carrotCmdIndex != self.carrot_cmd_index_last and carrotMan.carrotCmd == "LANECHANGE":
      self.carrot_cmd_index_last = carrotMan.carrotCmdIndex
      self.carrot_lane_change_count = int(0.2 / DT_MDL)
      self.carrot_blinker_state = BLINKER_LEFT if carrotMan.carrotArg == "LEFT" else BLINKER_RIGHT
      atc_blinker_state = self.carrot_blinker_state
    elif atc_type in ("turn left", "turn right"):
      if self.atc_active != 2:
        atc_blinker_state = BLINKER_LEFT if atc_type == "turn left" else BLINKER_RIGHT
        self.atc_active = 1
        self.blinker_ignore = False
    elif atc_type in ("fork left", "fork right", "atc left", "atc right") and self.k9ExitOnly and \
         not self._k9_route_change_ok(atc_type, driver_blinker_state):
      if driver_blinker_state in (BLINKER_LEFT, BLINKER_RIGHT):
        self.atc_active = 2              # 반대쪽 깜빡이: 이번 분기로는 안 가시는 것 → 안내가 끝날 때까지 스스로 안 함
      elif self.atc_active != 2:         # 진욱님이 물린 것(2)은 이번 안내가 끝날 때까지 기억
        self.atc_active = 0
    elif atc_type in ("fork left", "fork right", "atc left", "atc right"):
      if self.k9ExitOnly and atc_type == "fork right" and driver_blinker_state == BLINKER_RIGHT and self.atc_active == 2 and not self._k9_exit_used:
        self.atc_active = 0              # 왼쪽 깜빡이로 뺐다가 오른쪽 깜빡이로 돌아옴: 다시 나가시려는 것
      if atc_type == self.atc_done_type:
        self.atc_active = 0
      elif self.atc_active != 2:
        atc_blinker_state = BLINKER_LEFT if atc_type in ("fork left", "atc left") else BLINKER_RIGHT
        self.atc_active = 1
    elif (self.atc_active == 2 and atc_type in ("turn left prepare", "turn right prepare") and
          self.atc_type.startswith(("atc ", "turn ")) and ("left" in atc_type) == ("left" in self.atc_type) and k9_dist <= self._k9_atc_dist + 50.0):
      pass                               # K9(12-24): 같은 회전의 '기다림'으로 바뀐 것뿐이면 진욱님이 취소한 것을 기억함
    else:
      self.atc_active = 0
    self._k9_atc_dist = k9_dist

    # 충돌 시 ATC 무효
    self.atc_lamp_conflict = BLINKER_NONE
    if driver_blinker_state != BLINKER_NONE and atc_blinker_state != BLINKER_NONE and driver_blinker_state != atc_blinker_state:
      atc_blinker_state = BLINKER_NONE
      self.atc_active = 2
      if self.carrot_lane_change_count == 0 and not self._auto_app_direction:
        self.atc_lamp_conflict = driver_blinker_state

    atc_desire_enabled = atc_blinker_state in (BLINKER_LEFT, BLINKER_RIGHT)
    if self.tesla_auto_signals and self._auto_app_direction and self.lane_change_state not in (
      LaneChangeState.off, LaneChangeState.preLaneChange
    ):
      # The FSM now owns execution. Keep the side for torque cancellation, not a second request.
      atc_desire_enabled = False

    # blinker_ignore
    if driver_blinker_state == BLINKER_NONE:
      self.blinker_ignore = False
    if self.blinker_ignore:
      atc_blinker_state = BLINKER_NONE
      atc_desire_enabled = False

    # 타입 변경 1프레임 무시
    if self.atc_type != atc_type and not (self.tesla_auto_signals and self._auto_app_direction):
      atc_desire_enabled = False
    self.atc_type = atc_type

    return atc_blinker_state, atc_desire_enabled

  def _k9_route_change_ok(self, atc_type, lamp):
    """K9(12-26): 티맵 경로를 보고 차로를 옮기게 할지. 같은 쪽 깜빡이를 켰으면 진욱님 뜻이라 그대로(실선 확인 등도 전과 같음).
    깜빡이가 없으면 오른쪽 분기에서, 맨 오른쪽 차로로 가고 있을 때만(나가는 차로가 열리면 들어가려고). 반대쪽 깜빡이면 경로는 빠짐."""
    if lamp in (BLINKER_LEFT, BLINKER_RIGHT):
      return lamp == (BLINKER_LEFT if atc_type.endswith("left") else BLINKER_RIGHT)
    return atc_type == "fork right" and self._k9_exit_last

  def _k9_exit_track(self, carrotMan, modeldata):
    """맨 오른쪽 차로로 가고 있는지(1초 이어지면 인정). 나가는 차로가 열린 뒤에도 기억하고, 차로를 옮기거나 분기 안내가 끝나면 지움."""
    self._k9_tunnel = bool(getattr(carrotMan, "k9Tunnel", False))
    if not str(carrotMan.atcType).startswith("fork right"):
      self._k9_exit_last, self._k9_exit_last_n, self._k9_exit_seen, self._k9_exit_used = False, 0, False, False
      self._k9_exit_dist = 1e9
      return
    if self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing):
      if self._k9_exit_moving:
        return                             # 나가는 중에는 지시를 끝까지 유지
      self._k9_exit_last, self._k9_exit_last_n, self._k9_exit_seen = False, 0, False
      return
    if self._k9_exit_moving:
      self._k9_exit_moving = False
      self._k9_exit_last, self._k9_exit_last_n, self._k9_exit_seen = False, 0, False
    dist = float(getattr(carrotMan, "xDistToTurn", 0) or 0)
    # 남은 거리가 갑자기 늘어 0.3초 이어짐 = 이어지는 다음 오른쪽 분기 → 새로 판단(값이 한두 번 튀는 것은 무시)
    self._k9_exit_jump_n = self._k9_exit_jump_n + 1 if dist > self._k9_exit_dist + 100.0 else 0
    if self._k9_exit_jump_n >= int(0.3 / DT_MDL):
      self._k9_exit_last, self._k9_exit_last_n, self._k9_exit_seen, self._k9_exit_used = False, 0, False, False
      self._k9_exit_jump_n = 0
      self._k9_exit_dist = dist
    elif self._k9_exit_jump_n == 0 and dist > 0.0:
      self._k9_exit_dist = dist
    # 멀리서 본 것은 쓰지 않음(그 사이 차로가 늘 수 있음). 바깥 선이 안 보일 뿐인 가운데 차로는 도로 끝까지 거리로 거름
    last = 0.0 < dist < K9_EXIT_TRACK_M and self._is_last_lane(self.right) and float(self.right.dist_to_edge) < 4.5
    self._k9_exit_last_n = min(int(1.0 / DT_MDL), self._k9_exit_last_n + 1) if last else max(0, self._k9_exit_last_n - 1)
    if self._k9_exit_last_n >= int(1.0 / DT_MDL):
      self._k9_exit_last = True

  def _update_auto_app_request(self, carstate, lateral_active, carrot_man, remote, driver_st, stalk_press):
    new_command = carrot_man.carrotCmdIndex != self.carrot_cmd_index_last and carrot_man.carrotCmd == "LANECHANGE"
    if new_command:
      # Consume even rejected commands: recovery must never execute an old App action.
      self.carrot_cmd_index_last = carrot_man.carrotCmdIndex
    requested = (BLINKER_LEFT if remote == "laneLeft" else BLINKER_RIGHT if remote == "laneRight" else
                 BLINKER_LEFT if new_command and carrot_man.carrotArg == "LEFT" else
                 BLINKER_RIGHT if new_command and carrot_man.carrotArg == "RIGHT" else BLINKER_NONE)
    waiting = self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange)
    now = time.clock_gettime(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC))
    permitted = (lateral_active and carstate.canValid and not carstate.trailerConnected and
                 not getattr(carstate, "vehicleSensorsInvalid", False) and
                 str(getattr(carstate, "gearShifter", "drive")) == "drive" and
                 carstate.turnSignalDriverValid and not driver_st and not stalk_press and
                 not self._manual_signal_direction and not (carstate.leftBlinker and carstate.rightBlinker) and
                 (not waiting or carstate.vEgo >= LANE_CHANGE_SPEED_MIN) and self.desire_disable_count == 0)
    self._auto_app_wait += DT_MDL if self._auto_app_direction and waiting else 0.0
    expired = waiting and self._auto_app_direction and (
      self._auto_app_wait >= AUTO_APP_WAIT_S or now >= self._auto_app_deadline)
    if not permitted or expired:
      if self._auto_app_direction and not driver_st:
        self.lane_change_state = LaneChangeState.off
        self.lane_change_direction = LaneChangeDirection.none
      self._auto_app_direction = BLINKER_NONE
    if (requested and permitted and not self._auto_app_direction and
        self.lane_change_state == LaneChangeState.off and not self.auto_signal_request_id):
      self._auto_app_direction, self._auto_app_wait = requested, 0.0
      self._auto_app_deadline = now + AUTO_APP_WAIT_S

  # ─────────────────────────────────────────────
  # per-side processing (핵심: 좌/우 모두 매 프레임 계산)
  # ─────────────────────────────────────────────
  def _process_sides(self, carstate, modeldata, radarState):
    # geometry (좌/우)
    # left: outer laneLines[0], current laneLines[1], edge[0], cur_prob laneLineProbs[1]
    self.left.update_lane_geometry(
      modeldata.laneLines[0], modeldata.laneLineProbs[0],
      modeldata.laneLines[1],
      modeldata.roadEdges[0],
      cur_prob=modeldata.laneLineProbs[1],
    )
    # right: outer laneLines[3], current laneLines[2], edge[1], cur_prob laneLineProbs[2]
    self.right.update_lane_geometry(
      modeldata.laneLines[3], modeldata.laneLineProbs[3],
      modeldata.laneLines[2],
      modeldata.roadEdges[1],
      cur_prob=modeldata.laneLineProbs[2],
    )

    # lane line info (HUD용 raw는 기존대로 leftLaneLine/rightLaneLine)
    self.left.update_lane_line_info(carstate.leftLaneLine)
    self.right.update_lane_line_info(carstate.rightLaneLine)

    # BSD 설정
    ignore_bsd = (self.laneChangeBsd < 0)

    # obstacles
    v_ego = carstate.vEgo
    # K9(12-25, 로그 00000204 1110초): 막 앞질러 앞 레이더에서 사라진 옆 차는 뒤로 충분히 멀어질 때까지 사각지대 차로 넘겨 줌
    k9_pl = k9_pr = lamp_l = lamp_r = False
    try:
      k9_x = self._k9_cross.update(DT_MDL, float(modeldata.laneLines[1].y[0]), float(modeldata.laneLines[2].y[0]),
                                   float(modeldata.laneLineProbs[1]), float(modeldata.laneLineProbs[2]))
      if k9_x:
        self._k9_passed[0 if k9_x < 0 else 1].crossed_into()
        self._k9_passed[1 if k9_x < 0 else 0].crossed_away()
      k9_pl = self._k9_passed[0].update(DT_MDL, v_ego, [(o.dRel, o.yRel, o.vRel) for o in radarState.leadsLeft])
      k9_pr = self._k9_passed[1].update(DT_MDL, v_ego, [(o.dRel, o.yRel, o.vRel) for o in radarState.leadsRight])
      # 진욱님이 직접 그쪽 깜빡이를 켰으면 바로 옆·뒤에 있을 때만 막음(전에는 1초 거리까지 기다려 5초 넘게 막힘)
      own = self._k9_bl_pre == BLINKER_NONE      # 차가 미리 켠 깜빡이는 빼고
      lamp_l = own and carstate.leftBlinker and not carstate.rightBlinker
      lamp_r = own and carstate.rightBlinker and not carstate.leftBlinker
      if k9_pl and lamp_l:
        k9_pl = self._k9_passed[0].near(v_ego)
      if k9_pr and lamp_r:
        k9_pr = self._k9_passed[1].near(v_ego)
    except Exception:
      k9_pl = k9_pr = True      # 교차검증(12-25): 셈이 고장 나면 '차 있음'으로 봄(안전한 쪽)
    self.k9_passed_block = (k9_pl, k9_pr)
    # 진욱님이 그쪽 깜빡이를 켰을 때만, 기억으로 막은 것은 0.3초만 더 유지(차가 스스로 옮길 때는 2초 그대로). 진짜 사각지대 신호의 2초 유지는 줄이지 않음
    self._k9_lamp_t = self._k9_lamp_t + DT_MDL if carstate.leftBlinker else 0.0
    self._k9_lamp_tr = self._k9_lamp_tr + DT_MDL if carstate.rightBlinker else 0.0
    k9_hold = [2.0, 2.0]
    for k9_i, (k9_side, k9_real, k9_mem, k9_lamp) in enumerate(((self.left, carstate.leftBlindspot, k9_pl, lamp_l),
                                                                (self.right, carstate.rightBlindspot, k9_pr, lamp_r))):
      if k9_mem and not k9_real and k9_lamp:
        k9_hold[k9_i] = max(0.3, (k9_side.bsd_hold_counter - 1) * DT_MDL)
    self.left.update_obstacles(v_ego, radarState.leadLeft, carstate.leftBlindspot or k9_pl, ignore_bsd,
                               bsd_hold_sec=k9_hold[0], radar_objects=radarState.leadsLeft)
    self.right.update_obstacles(v_ego, radarState.leadRight, carstate.rightBlindspot or k9_pr, ignore_bsd,
                                bsd_hold_sec=k9_hold[1], radar_objects=radarState.leadsRight)

    # compute available (include BSD+object)
    if self.laneLineCheck >= 1:
      left_line_ok = self.left.lane_line_info_mod in (0, 5)
      right_line_ok = self.right.lane_line_info_mod in (0, 5)
    else:
      # Hyundai lane color: 0 none, 1 white, 2 yellow, 3 blue. Only yellow blocks a lane change.
      left_line_ok = self.left.lane_line_info_raw // 10 != 2
      right_line_ok = self.right.lane_line_info_raw // 10 != 2
    self.left.compute_lane_change_available(lane_line_info_lt_20=left_line_ok, ignore_bsd=ignore_bsd)
    self.right.compute_lane_change_available(lane_line_info_lt_20=right_line_ok, ignore_bsd=ignore_bsd)

    self.left.update_triggers()
    self.right.update_triggers()

    # externally readable
    self.lane_change_available_left = self.left.lane_change_available
    self.lane_change_available_right = self.right.lane_change_available

  def _update_turn_done(self, carstate, blinker_state, carrotMan=None):
    # K9: 조향 일시중단으로 상태가 초기화돼도 유지해야 하므로 FSM과 따로 본다
    # 같은 쪽으로 바로 이어지는 다음 회전(내비 남은 거리가 30m 넘게 다시 늘어남)이면 '끝남'을 풀어 다음 회전은 그대로 함
    dist = float(getattr(carrotMan, 'xDistToTurn', 0) or 0) if carrotMan is not None else 0.0
    if self.turn_done and dist > self.turn_done_dist + 30.0:
      self.turn_angle_reached = False
      self.turn_done = False
    self.turn_done_dist = dist
    if blinker_state != self.turn_blinker:
      self.turn_blinker = BLINKER_NONE
      self.turn_angle_reached = False
      self.turn_done = False
    if self.turn_blinker == BLINKER_NONE:
      return
    raw = float(getattr(carstate, 'steeringAngleDeg', 0.0))
    angle = raw if self.turn_blinker == BLINKER_LEFT else -raw
    if angle > TURN_DONE_ENTER_ANGLE:
      self.turn_angle_reached = True
    elif self.turn_angle_reached and angle < TURN_DONE_EXIT_ANGLE and float(getattr(carstate, 'vEgo', 0.0)) > TURN_DONE_MIN_SPEED:
      self.turn_done = True

  def _finish_atc_lane_change(self):
    # K9: ATC 차선변경 뒤 그쪽에 더 갈 차로가 없으면 같은 지시로 다시 시도하지 않고 끝냄
    # (내비는 분기점을 지날 때까지 같은 지시를 계속 보냄)
    self.atc_done_type = self.atc_type.replace(" prepare", "")
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.next_lane_change = False

  def _get_selected_side(self, blinker_state: int) -> SideState:
    return self.left if blinker_state == BLINKER_LEFT else self.right

  @staticmethod
  def _is_last_lane(side: SideState) -> bool:
    # K9(kan-sky d5e9b02): 옆 차선선이 없고 도로 끝까지가 한 차로 폭이 안 되면 갓길로 보고 맨 끝 차로로 친다
    # (폭 2.5m 정도 넓은 갓길이 '옮길 수 있음'으로 잡혀 분기 준비 내내 맨 끝 차로가 아닌 것으로 되는 것 방지)
    return side.lane_exist_count.counter <= 0 and \
           (not side.lane_change_available_geom or side.dist_to_edge < LANE_WIDTH_KR)

  # ─────────────────────────────────────────────
  # main update
  # ─────────────────────────────────────────────
  def update(self, carstate, modeldata, lateral_active, lane_change_prob, carrotMan, radarState, *,
             indicator_valid=False, indicator_curvature=None, assistant_valid=False, turn_hold_allowed=False, turn_pose=None,
             indicator_yaw_rate=None, atc_valid=False):
    self.frame += 1
    self._update_params_periodic()
    if self.boundary_indicator_supported:
      indicator_now = time.monotonic()
      # Reset parking maneuver evidence while CANCEL is latched. Keep updating
      # lamp isolation so an OEM one-touch tail cannot become a steering request.
      lamp_busy = getattr(carstate, 'cruiseCancelState', False) or self.lane_change_state in (
        LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
      self.boundary_indicator.update(indicator_now, carstate, modeldata,
        enabled=self.boundary_indicator_enabled, valid=indicator_valid,
        # Navigation preparation is not driver intent. Reserve only an executing
        # lane-change maneuver; model desire probabilities also predict manual moves.
        busy=lamp_busy)
      if self.model_indicator.active and self.model_indicator.active.source == 'manual' and not self.boundary_indicator_enabled:
        self.model_indicator.active = None
      self.model_indicator.update(indicator_now, carstate, modeldata,
        valid=indicator_valid, lateral_active=lateral_active,
        desire_enabled=self.model_desire_indicator_enabled, path_enabled=self.model_path_indicator_enabled,
        busy=lamp_busy,
        isolation=self.boundary_indicator, manual_edge=self.boundary_indicator.request_direction, command_curvature=indicator_curvature,
        feedback=read_json(HOLD_PATH, {}) if self.model_indicator.active else None,
        manual_turn_enabled=self.manual_turn_indicator_enabled, yaw_rate=indicator_yaw_rate,
        manual_minimum=self.manual_indicator_minimum)

    elif self.boundary_indicator.blocked or not self.boundary_indicator.initialized:
      # Expire a voice-owned lamp mask without enabling PE-only geometry observation.
      self.boundary_indicator.update(time.monotonic(), carstate, modeldata, enabled=False, valid=assistant_valid, busy=False)

    # counts
    self.carrot_lane_change_count = max(0, self.carrot_lane_change_count - 1)
    self.lane_change_delay = max(0.0, self.lane_change_delay - DT_MDL)

    v_ego = carstate.vEgo
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN
    trailer_maneuver_blocked = carstate.trailerConnected

    prev_lane_change_state = self.lane_change_state
    lever_decided_turn = False

    # per-side compute (좌/우 모두)
    self._process_sides(carstate, modeldata, radarState)
    if trailer_maneuver_blocked:
      self.left.lane_change_available = False
      self.right.lane_change_available = False
      self.lane_change_available_left = False
      self.lane_change_available_right = False
      self.auto_lane_change_enable = False
      self.next_lane_change = False
      self.desireLog = "TRAILER:MANEUVER_BLOCKED"

    # desire state from model
    self._check_desire_state(modeldata, carstate, self.maneuver_type)
    self._k9_model = modeldata   # 옮길 차로 앞차 확인(카메라)용
    if self.lane_change_state != LaneChangeState.preLaneChange:
      self._k9_bl_fsm_t = 0.0   # 교차검증(12-22): 대기 상태를 벗어나면 '깜빡이 켜고 본 시간'을 버림(나중에 이어서 세지 않음)

    # blinkers
    driver_input_valid = not self.kick_supported or indicator_valid and carstate.canValid
    driver_st, driver_changed, driver_enabled = self._update_driver_blinker(carstate, valid=driver_input_valid)
    physical_stalk_press = self._update_stalk(carstate, valid=driver_input_valid)
    stalk_press = (physical_stalk_press if self.kick_supported and getattr(carstate, 'turnSignalDriverValid', False)
                   else self.boundary_indicator.filter_lamp(physical_stalk_press))
    lever = getattr(carstate, "blinkerLever", 0)
    forced_turn = self.lever_forced_turn.update(lever, getattr(carstate, "blinkerLamp", 0))
    if self.lever_wait.update(self.laneChangeLeverWait, stalk_press, lever, driver_st, self.lane_change_state,
                              self.laneChangeDelay):
      driver_enabled = driver_changed = False  # one-touch request timed out: ignore the lamp until it goes dark
    remote = self.bluetooth_commands.read(allowed=(lateral_active and carstate.canValid and
      not below_lane_change_speed and not trailer_maneuver_blocked))
    # Separate authenticated voice intent; never synthesize physical remote events,
    # steering torque or turn-signal acknowledgement. All normal FSM gates remain.
    assistant_direction = None
    try:
      voice_side = self.assistant_lane.active.get('direction') if self.assistant_lane.active else None
      opposite_torque = carstate.steeringPressed and ((voice_side == 'left' and carstate.steeringTorque < 0) or
                                                     (voice_side == 'right' and carstate.steeringTorque > 0))
      owned_signal = self.assistant_lane.signal_id
      raw_lamps = int(carstate.leftBlinker) | (int(carstate.rightBlinker) << 1)
      expected_lamps = (BLINKER_LEFT if voice_side == 'left' else BLINKER_RIGHT) if owned_signal else BLINKER_NONE
      if owned_signal and raw_lamps and raw_lamps != expected_lamps and not (lever or physical_stalk_press):
        # Unexplained opposite/hazard feedback must not re-enter the FSM as a driver request.
        self.boundary_indicator.own(time.monotonic(), raw_lamps)
        driver_st = BLINKER_NONE
        driver_changed = driver_enabled = False
      signal_driver_busy = not self.tesla_auto_signals and (
        (raw_lamps and raw_lamps != expected_lamps) or
        ((lever or physical_stalk_press) and not self.assistant_lane.own_tap(carstate)))
      assistant_state = {
        'valid': assistant_valid and carstate.canValid and not getattr(carstate, 'vehicleSensorsInvalid', True),
        'lateral_active': lateral_active, 'drive': str(getattr(carstate, 'gearShifter', '')) == 'drive',
        'trailer': trailer_maneuver_blocked, 'speed': v_ego,
        'phase': {LaneChangeState.off: 'off', LaneChangeState.preLaneChange: 'preLaneChange',
                  LaneChangeState.laneChangeStarting: 'laneChangeStarting', LaneChangeState.laneChangeFinishing: 'laneChangeFinishing'
                  }.get(self.lane_change_state, 'unknown'),
        'driver_busy': bool(driver_enabled or stalk_press or opposite_torque),
        'indicator_driver_busy': signal_driver_busy,
        'driver_override': bool(stalk_press or opposite_torque or (owned_signal and signal_driver_busy)),
        'other_request': bool(remote or self.desire_disable_count or self.turn_desire_state or self.turn_direction != TurnDirection.none or
                              carrotMan.atcType not in ('', 'none', 'none prepare', 'straight', 'straight prepare') or bool(self._k9_prep_type) or
                              (carrotMan.carrotCmd == 'LANECHANGE' and carrotMan.carrotCmdIndex != self.carrot_cmd_index_last)),
      }
      for side_name, side_value in (('left', self.left), ('right', self.right)):
        assistant_state[side_name] = {'available': side_value.lane_change_available and side_value.lane_change_available_geom,
                                     'blindspot': bool(getattr(carstate, side_name + 'Blindspot', True) or side_value.bsd_hold_counter or
                                                      side_value.side_object_detected)}
      assistant_direction, cancel_voice = self.assistant_lane.before(assistant_state)
      if cancel_voice:
        self.carrot_lane_change_count = 0
        self._auto_app_direction = BLINKER_NONE
        if self.lane_change_state == LaneChangeState.preLaneChange:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
      if assistant_direction:
        remote = 'laneLeft' if assistant_direction == 'left' else 'laneRight'
    except (OSError, ValueError, TypeError, KeyError):
      # A failed intent/status channel cannot take down the model loop.
      assistant_direction = None
    # K9: 고속도로 느린 앞차 추월·서 있는 차 회피 판단. 차가 직접 차선을 바꾸지 않고 알림만 띄운다.
    # 운전자가 레버로 방향지시등을 켜면 기존 차선 변경 기능이 실행한다(K9는 방향지시등 자동 점등 불가).
    self.k9_navi_trusted = self._k9_navi_trust()
    self._k9_count_lane(modeldata)
    self._k9_two_exit_update(carrotMan, modeldata)
    self._k9_lane_spots(carstate, modeldata, carrotMan)
    self._k9_why_push = False
    self._k9_lever_wait = False
    self._k9_lead_avoid(carstate, carrotMan, radarState, lateral_active, stalk_press)
    self._k9_merge_lamp = bool((self._k9_merge_lamp or self.k9_merge.state) and (carstate.leftBlinker or carstate.rightBlinker))
    k9_avoid_remote = self._k9_avoid_auto(carstate, carrotMan, radarState, lateral_active)
    if self.tesla_auto_signals:
      self._update_auto_app_request(carstate, lateral_active, carrotMan, remote, driver_st, stalk_press)
    earlier_exit = self._earlier_exit(carstate, carrotMan)
    self._k9_update_oncoming_left(radarState)
    k9_noo_remote = self._k9_noo_observe(carstate, carrotMan, radarState, lateral_active, earlier_exit)
    self._k9_noo_frames = max(0, self._k9_noo_frames - 1)
    # K9(12-22): 깜빡이만으로는 옮기지 않는 설정이면, 같은 쪽 깜빡이는 차가 스스로 옮기는 것을 막지 않음
    k9_free = lambda r: not driver_enabled or (self.k9BlinkerNoChange > 0 and driver_st == (BLINKER_LEFT if r == 'laneLeft' else BLINKER_RIGHT))  # noqa: E731
    if k9_avoid_remote and remote is None and k9_free(k9_avoid_remote) and not self.tesla_auto_signals:
      remote = k9_avoid_remote          # K9: 정지 차량을 피해 옆 차로로(모드 3, 고속도로에서만). 기존 원격 차선변경 경로 사용
      # K9(12-25, 로그 0000020b 2501초): 추월 뒤 자동 복귀가 시작된 0.1초 뒤 오른쪽 사각지대에 빠른 차(시속 125)가 왔는데 멈추지 않고,
      # 진욱님이 3.5초 동안 반대로 밀어도 취소되지 않음(00000204 1113초도 같음). 비켜 주기와 같은 멈춤을 씀: 선을 넘기 전 옆 차, 반대로 밀기
      self._k9_noo_frames = max(self._k9_noo_frames, int(1.0 / DT_MDL))
      self._k9_noo_move = True
      self._k9_noo_against = 0
      self._k9_yield_own, self._k9_yield_bad = ('L' if k9_avoid_remote == 'laneLeft' else 'R'), 0
      self._k9_yield_lamp = False
      self._k9_avoid_own, self._k9_ret_again = True, False
    if k9_noo_remote and remote is None and k9_free(k9_noo_remote) and not self.tesla_auto_signals:
      self._k9_avoid_own = False
      # 기존 '원격 차선변경 요청'과 같은 경로로 넣는다. 옆 차·사각지대·차선 종류 확인은 그 경로가 다시 한다.
      remote = k9_noo_remote
      self._k9_noo_frames = int(1.0 / DT_MDL)
      self._k9_noo_move = True
      self._k9_noo_against = 0
    self._k9_turn_memory(carstate, carrotMan, lateral_active, modeldata)
    if self._k9_merge_update(carstate, carrotMan, radarState, modeldata, lateral_active) and remote is None and \
       k9_free('laneLeft') and not self.tesla_auto_signals:
      self._k9_avoid_own = False
      remote = 'laneLeft'               # K9 합류: 기존 원격 차선변경 경로. 옆 차·사각지대 확인은 그 경로가 다시 함
      self._k9_noo_frames = int(1.0 / DT_MDL)
      self._k9_noo_move = True          # 반대로 밀면 멈춤(NOO와 같은 처리)
      self._k9_merge_own, self._k9_merge_bad = True, 0
      self._k9_noo_against = 0
    k9_yield_remote = self._k9_yield_update(carstate, carrotMan, radarState, modeldata, lateral_active)
    if k9_yield_remote and remote is None and k9_free(k9_yield_remote) and not self.tesla_auto_signals:
      self._k9_avoid_own = False
      remote = k9_yield_remote          # K9 비켜 주기: 기존 원격 차선변경 경로. 옆 차·사각지대 확인은 그 경로가 다시 함
      self._k9_noo_frames = int(1.0 / DT_MDL)
      self._k9_noo_move = True          # 반대로 밀면 멈춤
      self._k9_noo_against = 0
      self._k9_yield_own, self._k9_yield_bad = ('L' if k9_yield_remote == 'laneLeft' else 'R'), 0
      self._k9_yield_lamp = False
      if self.k9OvertakeLever > 0 and self.k9_lead_avoid.ret is not None and self.k9_lead_avoid.ret.get('phase') == 'going':
        # 답하지 않은 추월 알림이 떠 있었음: 비켜 주기를 추월로 세지 않게 알림을 거둠
        self.k9_lead_avoid.ret = self.k9_lead_avoid.pending = None
        self.k9_lead_avoid.slow_cool = self.k9_lead_avoid.cfg.refuse_cooldown_s   # 옮기는 사이에 다시 묻지 않게(깜빡이 추월은 막지 않음)
        self._k9_prompt_frames = self._k9_avoid_wait = 0
    self._k9_cam_update(carstate, carrotMan, modeldata, lateral_active)
    self._k9_prep_type = self._k9_city_lane_prep(carrotMan, v_ego)
    try:      # K9(12-27): 왼쪽 선 색. 추월 판단이 쉬는 동안에도 노란 중앙선은 알아 둠
      if self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing):
        if self.crossing.since >= 0.0:
          self.k9_left_mark.reset()    # 선을 넘음: 왼쪽 선이 다른 선으로 바뀜(넘기 전에 멈춘 것은 기억을 지우지 않음)
      else:
        self.k9_left_mark.update(DT_MDL, k9_marking.current(self.k9_color.marks, 'left', int(time.monotonic() * 1e9))[1])
    except Exception:
      self.k9_left_mark.reset()
    self._k9_exit_track(carrotMan, modeldata)      # 분기 안내가 끝나면 다음 분기에서 다시 쓸 수 있게 여기서 지움(차선변경 판단이 꺼진 동안에도)
    atc_st, atc_enabled = self._update_atc_blinker(carrotMan, driver_st, remote)
    # K9(12-22 진욱님 "깜빡이 넣으면 차선 자동변경하는 거 삭제"): 같은 쪽 깜빡이가 켜져 있어도 차가 스스로 하는 차로 변경은
    # 깜빡이를 안 켠 때와 똑같은 확인으로 진행. 깜빡이가 확인을 건너뛰게 하지 않음
    # K9(12-25 진욱님 "왼쪽 분기는 내가 깜빡이 넣으면 차선 변경"): 왼쪽 분기에서 직접 켠 깜빡이는 자동으로 낮추지 않고 진욱님 요청으로 다룸
    self._k9_fork_lamp = self._k9_left_fork(carrotMan, 2000.0) and bool(carstate.leftBlinker and not carstate.rightBlinker) and driver_enabled and driver_st == BLINKER_LEFT
    if not carstate.leftBlinker:
      self._k9_fork_lamp_used = False
    if (self.k9BlinkerNoChange > 0 and driver_enabled and atc_enabled and not self._k9_fork_lamp and atc_st == driver_st and not below_lane_change_speed and
        (self.carrot_lane_change_count > 0 or (not self.k9ExitOnly and self.atc_type in ("fork left", "fork right", "atc left", "atc right")))):
      driver_enabled = driver_changed = False
    # An unconfirmed lamp opposite to ATC cancels ATC but still needs driver torque to change lanes.
    confirmed_driver = bool(lever or physical_stalk_press or
                            (getattr(carstate, "turnSignalDriverValid", False) and
                             getattr(carstate, "turnSignalDriverDirection", 0) == driver_st))
    if driver_st != self.atc_unverified_lamp:
      self.atc_unverified_lamp = BLINKER_NONE
    if confirmed_driver:
      self.atc_unverified_lamp = BLINKER_NONE
    elif self.atc_lamp_conflict != BLINKER_NONE:
      self.atc_unverified_lamp = self.atc_lamp_conflict

    desire_enabled = driver_enabled or atc_enabled
    blinker_state = driver_st if driver_enabled else atc_st
    self._update_turn_done(carstate, blinker_state, carrotMan)

    # K9(12-22 교차검증): 막기는 이번 왼쪽 요청이 끝날 때까지 유지(깜빡이를 켜 둔 채 10초가 지나 늦게 움직이는 것 방지)
    if not (desire_enabled and blinker_state == BLINKER_LEFT):
      self._k9_onc_latch = False
    elif self._k9_onc_t > 0:
      self._k9_onc_latch = True
    # 선택된 side (FSM은 이 side만 참고)
    side = self._get_selected_side(blinker_state) if blinker_state in (BLINKER_LEFT, BLINKER_RIGHT) else None
    atc_lane_change_requested = (
      atc_enabled and not self._auto_app_direction and
      self.atc_type in ("fork left", "fork right", "atc left", "atc right")
    )
    # K9(12-20) 시내 경로 차로 옮기기는 실선이어도 넘어감(K9CitySolidCross 1). 조건은 _k9_city_solid_ok 참고.
    self._k9_city_solid = atc_lane_change_requested and (not driver_enabled or self._k9_fork_lamp or self.k9ExitOnly) and side is not None and \
      self._k9_city_solid_ok(carstate, carrotMan, radarState, side, blinker_state == BLINKER_LEFT, v_ego)
    atc_lane_change_manual_only = (
      atc_lane_change_requested and
      not driver_enabled and
      self.atc_type in ("fork left", "atc left") and
      self._k9_noo_frames == 0 and   # K9 NOO(모드 2)가 요청한 이동은 운전자 확인 없이 허용
      not self._k9_left_auto_ok(carstate) and   # K9AtcLeftAuto: 왼쪽도 안전하면 깜빡이·핸들 없이 자동
      not self._k9_city_solid                   # K9CitySolidCross: 시내 실선 넘기 조건을 만족하면 자동
    )
    atc_lane_change_only = atc_lane_change_requested and not driver_enabled
    # Re-evaluate the complete admission, not just the one-frame dashed edge.
    # A yellow dashed -> white dashed transition otherwise loses that edge, as
    # does a dashed line reached while BSD/geometry still blocks the maneuver.
    # Manual blinkers retain torque confirmation.
    right_atc_lane_change = (atc_lane_change_only and blinker_state == BLINKER_RIGHT and
                             self.atc_type in ("fork right", "atc right"))
    target_left = blinker_state == BLINKER_LEFT
    target_bsd = (getattr(carstate, 'leftBlindspot', True) if target_left else
                  getattr(carstate, 'rightBlindspot', True) or getattr(carstate, 'tbtRightRearBlocked', True))
    line_stamp = getattr(carstate, 'laneLineInfoMonoTime', 0) * 1e-9
    atc_now = time.monotonic()
    atc_inputs_clear = (
      right_atc_lane_change and
      self.lane_change_state == LaneChangeState.preLaneChange and self.laneChangeNeedTorque == 0 and
      (not self.next_lane_change or self.atc_repeat_crossed) and
      atc_valid and lateral_active and carstate.canValid and not trailer_maneuver_blocked and
      math.isfinite(v_ego) and not below_lane_change_speed and not carstate.steeringPressed and not self.desire_disable_count and
      not getattr(carstate, 'cruiseCancelState', False) and str(getattr(carstate, 'gearShifter', '')) == 'drive' and
      not getattr(carstate, 'steerFaultTemporary', True) and not getattr(carstate, 'steerFaultPermanent', True) and
      line_stamp > 0 and 0 <= atc_now - line_stamp < .35 and
      side.lane_change_available and side.bsd_hold_counter == 0 and not side.side_object_detected and
      not target_bsd and getattr(carstate, 'tbtRearInputsAvailable', False) and target_front_clear(radarState, left=target_left)
    )
    # Only known white/blue dashed and inner-dashed lines qualify for continuous retry.
    atc_dashed_clear = atc_inputs_clear and side.lane_line_info_raw in (10, 15, 30, 35)
    if not 0 <= atc_now - self.atc_dashed_time <= .15:
      self.atc_dashed_count = 0
    self.atc_dashed_time = atc_now
    self.atc_dashed_count = self.atc_dashed_count + 1 if atc_dashed_clear else 0
    atc_dashed_ready = self.atc_dashed_count > round(ATC_DASHED_CONFIRM_S / DT_MDL)
    # Do not treat a blocked->available retry as permission to cross solid/unknown lines.
    # Geometry-based ATC at the last lane still works when the lane/road edge opens up.
    atc_lane_change_retry_line_blocked = (
      atc_lane_change_only and
      side is not None and
      side.lane_line_info_mod not in (0, 5) and
      not self._k9_city_solid
    )

    # auto lane change trigger (기존 로직 유지하되 side 기반)
    auto_lane_change_trigger = False
    if desire_enabled and side is not None and not trailer_maneuver_blocked:
      # carrot_lane_change_count>0이면 강제 허용
      if self.carrot_lane_change_count > 0 or (self.tesla_auto_signals and self._auto_app_direction):
        auto_lane_change_trigger = side.lane_change_available
      else:
        # 기존 조건: edge_available + (trigger or appeared) + not side_object_detected
        auto_lane_change_trigger = (
          self.auto_lane_change_enable and
          (not atc_lane_change_manual_only) and
          side.edge_available and
          (side.lane_available_trigger or side.lane_appeared) and
          (not side.side_object_detected) and
          (side.bsd_hold_counter == 0)
        )
      # K9: 분기 진출 차로가 열리기 시작하면(도로 끝이 3초 전보다 0.8m 이상 넓어지고 3m 이상) 바로 시작 조건으로 인정.
      # 옆 차·사각지대·차선 종류 등 나머지 확인은 원래대로 뒤에서 한다.
      self.k9_exit_open = False
      try:
        # 깜박이를 안 켠 경우(차가 스스로 하는 경로 차선변경)와 운전자가 같은 방향 깜박이를 켠 경우 모두 해당
        k9_fork = ((self.atc_type == "fork right" and blinker_state == BLINKER_RIGHT) or
                   (self.atc_type == "fork left" and blinker_state == BLINKER_LEFT))
        k9_dist = float(getattr(carrotMan, "xDistToTurn", 0))
        if self.k9ExitEarly > 0 and k9_fork and 60.0 < k9_dist < 450.0:
          edge_now = float(side.dist_to_edge)
          self._k9_exit_edge.append(edge_now)
          widened = edge_now >= 3.0 and edge_now - min(self._k9_exit_edge) >= 0.8 and len(self._k9_exit_edge) >= 10
          self._k9_exit_count = self._k9_exit_count + 1 if widened else 0
          self.k9_exit_open = self._k9_exit_count >= 3
          # K9ExitEarly 2: 진출 차로가 열리는 중(도로 끝이 3초 전보다 0.6m 이상 넓어지고 2.6m 이상)이고
          # 앞쪽 50~75m에서도 계속 넓게 보이면(2.8m 이상) 3.0m가 되기 전에 미리 인정. 로그 재생에서 약 10m(0.4초) 일찍 시작.
          # 실선·옆 차·사각지대 확인은 원래대로 뒤에서 한다.
          if self.k9ExitEarly >= 2 and not self.k9_exit_open:
            opening = (edge_now >= 2.6 and edge_now - min(self._k9_exit_edge) >= 0.6 and len(self._k9_exit_edge) >= 10 and
                       self._k9_exit_far_gap(modeldata, side.name == "right"))
            self._k9_exit_far_count = self._k9_exit_far_count + 1 if opening else 0
            if self._k9_exit_far_count >= 3:
              self._k9_exit_latch = int(2.0 / DT_MDL)     # 한 번 확인되면 2초 유지(값이 한두 번 흔들려도 다시 기다리지 않게)
            if self._k9_exit_latch > 0:
              self._k9_exit_latch = self._k9_exit_latch - 1 if edge_now >= 2.5 else 0
              self.k9_exit_open = self._k9_exit_latch > 0
        else:
          self._k9_exit_edge.clear()
          self._k9_exit_count = 0
          self._k9_exit_far_count = 0
          self._k9_exit_latch = 0
        # K9 나들목 기억: 기록만 한다. 차선변경 판단에는 쓰지 않는다(실선 넘기 금지, 도로교통법 제14조 제5항).
        self._k9_exit_memory(carrotMan, side, k9_dist)
        # 진출 차로가 아직 안 열렸는데(옆 차로 없음 + 도로 끝까지 3.2m 미만 = 갓길뿐) 갓길 쪽으로 차선변경을 시작하지 않게 대기.
        # 깜박이를 미리 켠 경우에도 진출 차로가 열릴 때까지 기다린다.
        # (원본은 폭 2.5m 넘는 갓길도 '차로 있음'으로 보므로, 옆 차선 줄이 실제로 보이는지로 판단)
        if (self.k9ExitEarly > 0 and k9_fork and 60.0 < k9_dist < 1500.0 and side.lane_exist_count.counter <= 0 and
            float(side.dist_to_edge) < 3.2 and not self.k9_exit_open and
            self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange)):
          side.lane_available = False      # 다음 주기에 다시 계산되는 값이라 이번 주기만 막는다
          side.edge_available = False
          side.lane_change_available_geom = False
          side.lane_change_available = False
          auto_lane_change_trigger = False
          self.k9_exit_wait = True
        else:
          self.k9_exit_wait = False
      except Exception:
        self.k9_exit_open = False
      self._k9_exit_seen = self._k9_exit_last and (self._k9_exit_seen or self.k9_exit_open)
      self._k9_exit_solid = self._k9_exit_solid_ok(carstate, carrotMan, radarState, modeldata, side, blinker_state, v_ego,
                                                   atc_lane_change_requested and (not driver_enabled or self.k9ExitOnly))
      if ((self.k9_exit_open or (self._k9_exit_seen and self.atc_type == "fork right" and blinker_state == BLINKER_RIGHT)) and
          not auto_lane_change_trigger and (self.auto_lane_change_enable or driver_enabled) and
          not (atc_lane_change_manual_only and not driver_enabled) and
          side.edge_available and not side.side_object_detected and side.bsd_hold_counter == 0):
        auto_lane_change_trigger = True
      self.desireLog = (
        f"{side.name}:ALC={self.auto_lane_change_enable}, "
        #f"L={side.lane_available},E={side.edge_available}, "
        #f"T={side.lane_available_trigger},A={side.lane_appeared}, "
        #f"OBJ={side.side_object_detected},BSD={side.bsd_hold_counter>0}"
      )
    else:
      self.auto_lane_change_enable = False
      self.next_lane_change = False
      self._k9_exit_solid, self._k9_exit_solid_n = False, 0

    # The fork cue may already say "canceled" when modeld samples the
    # driver's countersteer. The live blinker side is then gone. Use the
    # executing ATC maneuver's direction, never a new lamp, for this veto.
    cancel_atc_change = False
    if self.atc_lane_change and prev_lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing):
      left = self.lane_change_direction == LaneChangeDirection.left
      right = self.lane_change_direction == LaneChangeDirection.right
      cancel_atc_change = (
        (left and self.atc_type == "fork left canceled") or (right and self.atc_type == "fork right canceled") or
        (carstate.steeringPressed and ((left and carstate.steeringTorque < 0) or (right and carstate.steeringTorque > 0)))
      )
    if cancel_atc_change:
      self.atc_active = 2
      self.blinker_ignore = True
      self.atc_dashed_count = 0
      self.atc_repeat_crossed = self.next_lane_change = False
      self.lane_change_ll_prob = 1.0
      self.k9_noo.cool_t = max(self.k9_noo.cool_t, 10.0)   # K9: 반대로 밀어 멈춘 직후 NOO가 1초 만에 다시 옮기지 않게

    # K9(12-22 교차검증): NOO가 시작한 차선변경은 분기 '준비' 단계라 위의 반대쪽 힘 확인에 안 걸렸음 → 반대로 밀면 멈춤
    k9_noo_abort = False
    if self._k9_noo_move:
      if prev_lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing):
        to_left = self.lane_change_direction == LaneChangeDirection.left
        to_right = self.lane_change_direction == LaneChangeDirection.right
        against = carstate.steeringPressed and ((to_left and carstate.steeringTorque < 0) or (to_right and carstate.steeringTorque > 0))
        self._k9_noo_against = self._k9_noo_against + 1 if against else 0
        beside = bool((carstate.leftBlindspot or self.left.side_object_detected) if to_left else
                      (carstate.rightBlindspot or self.right.side_object_detected))      # 옆에 차가 있으면 넘은 뒤에도 바로 취소
        # 교차검증(12-26): 추월·복귀는 선을 넘은 뒤 핸들을 바로잡는 힘으로 끊지 않음(끊으면 복귀 안내까지 사라짐)
        k9_noo_abort = self._k9_noo_against >= int(0.2 / DT_MDL) and (
          not self._k9_avoid_own or self.crossing.since < 0.0 or beside)   # 손이 스치는 것과 구별(0.2초)
      elif self._k9_noo_frames == 0:
        self._k9_noo_move = False
    # K9(12-23 교차검증) 합류: 선을 넘기 전에 옆·사각지대에 차가 나타나면(0.1초 이어지면) 멈추고 원래 차로로. 뒤쪽 레이더가 없어 더 엄하게
    if self._k9_merge_own:
      if prev_lane_change_state == LaneChangeState.laneChangeStarting and self.crossing.since < 0.0:
        self._k9_merge_bad = self._k9_merge_bad + 1 if (carstate.leftBlindspot or self.left.side_object_detected) else 0
        k9_noo_abort = k9_noo_abort or self._k9_merge_bad >= int(0.1 / DT_MDL)
      elif (prev_lane_change_state == LaneChangeState.laneChangeFinishing or
            (prev_lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange) and
             self._k9_noo_frames == 0 and self.carrot_lane_change_count == 0)):
        self._k9_merge_own = False       # 끝났거나 요청이 사라짐: 다음 차로 변경(진욱님 깜빡이 등)에는 관여하지 않음
    if self._k9_yield_own:       # K9(12-24) 비켜 주기도 합류와 같이: 선을 넘기 전에 옆·사각지대에 차가 나타나면 멈춤
      yl = self._k9_yield_own == 'L'
      if prev_lane_change_state == LaneChangeState.laneChangeStarting and self.crossing.since < 0.0:
        bad = (carstate.leftBlindspot or self.left.side_object_detected) if yl else (carstate.rightBlindspot or self.right.side_object_detected)
        if self._k9_exit_own and not yl:
          bad = self._k9_exit_car(carstate, radarState)
        self._k9_yield_bad = self._k9_yield_bad + 1 if bad else 0
        k9_noo_abort = k9_noo_abort or self._k9_yield_bad >= int(0.1 / DT_MDL)
        self._k9_ret_again = self._k9_ret_again or bool(self._k9_avoid_own and not yl and self._k9_yield_bad >= int(0.1 / DT_MDL))   # 옆 차로 멈춘 복귀는 다시 물음
      elif (prev_lane_change_state == LaneChangeState.laneChangeFinishing or
            (prev_lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange) and
             self._k9_noo_frames == 0 and self.carrot_lane_change_count == 0)):
        self._k9_yield_own = ""
    if k9_noo_abort and self._k9_exit_own:
      self._k9_exit_own = False
      self.atc_active = 2            # 스스로 하는 것은 이번 분기에서 끝. 깜빡이나 핸들로는 다시 할 수 있게(1로 남으면 둘 다 안 먹음)
    if k9_noo_abort:
      self._k9_noo_move = self._k9_merge_own = False
      self._k9_yield_own = ""
      self.lane_change_ll_prob = 1.0
      self.k9_noo.cool_t = max(self.k9_noo.cool_t, 10.0)   # 바로 다시 옮기지 않게
      self.k9_noo.hand_notice_t = 0.0
      self.k9_noo.notice = False

    # ───────────────────────── FSM ─────────────────────────
    if cancel_atc_change or k9_noo_abort or not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or trailer_maneuver_blocked:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.turn_direction = TurnDirection.none
      self.maneuver_type = "none"

    elif self.desire_disable_count > 0:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.turn_direction = TurnDirection.none
      self.maneuver_type = "none"

    else:
      # classify maneuver type using selected side
      if desire_enabled and side is not None:
        new_type = classify_maneuver_type(
          blinker_state=blinker_state,
          carstate=carstate,
          side=side,
          turn_desire_state=self.turn_desire_state,
          atc_type=self.atc_type,
          old_type=self.maneuver_type,
          atc_dist=float(getattr(carrotMan, "xDistToTurn", 999.0)),
        )
      else:
        new_type = "none"
      if self.tesla_auto_signals and self._auto_app_direction:
        new_type = "lane_change"
      if self.assistant_lane.active and not self.assistant_lane.active['began'] and new_type != 'lane_change':
        try:
          self.assistant_lane.publish('rejected', 'not_a_lane_change')
        except OSError:
          pass
        self.carrot_lane_change_count = 0
        self._auto_app_direction = BLINKER_NONE
        desire_enabled = False
        new_type = 'none'

      # BlinkerLatchedTurn: the driver's lever replaces the speed/lane-line guess (see lever_maneuver).
      lever_type, lever_undecided = (None, False)
      if driver_enabled and side is not None:
        lever_type, lever_undecided = lever_maneuver(lever, v_ego, self.blinkerLatchedTurn, forced_turn)
      if lever_type is not None:
        new_type = lever_type
      lever_decided_turn = lever_type == "turn"

      if trailer_maneuver_blocked and new_type in ("lane_change", "turn"):
        new_type = "none"

      # switching rules
      if self.maneuver_type == "lane_change" and new_type == "turn" and self.lane_change_state not in (
        LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting
      ):
        self.maneuver_type = "turn"
        self.lane_change_state = LaneChangeState.off
      elif self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
        self.maneuver_type = new_type

      # ─ TURN mode ─
      if desire_enabled and self.maneuver_type == "turn" and self.enable_turn_desires:
        self.lane_change_state = LaneChangeState.off
        # K9: 회전 완료 막기는 운전자 깜빡이 회전에만(ATC 회전은 내비가 다음 회전을 정함 — 같은 쪽 연속 회전 보호)
        if self.turn_disable_count > 0 or (self.turn_done and driver_enabled):
          self.turn_direction = TurnDirection.none
          self.lane_change_direction = LaneChangeDirection.none
        else:
          self.turn_direction = TurnDirection.turnLeft if blinker_state == BLINKER_LEFT else TurnDirection.turnRight
          self.lane_change_direction = self.turn_direction
          self.turn_blinker = blinker_state

      # ─ Lane change FSM ─
      else:
        self.turn_direction = TurnDirection.none

        if self.lane_change_state == LaneChangeState.off:
          # A lever press while the lamp is still flashing has no lamp edge but is still a fresh request.
          driver_desire_started = driver_enabled and (driver_changed or stalk_press == blinker_state)
          if desire_enabled and (not self.prev_desire_enabled or driver_desire_started) and \
             not below_lane_change_speed and side is not None:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_ll_prob = 1.0
            self.lane_change_delay = self.laneChangeDelay

            # 맨 끝 차선이 아니면, ATC 자동 차선변경 비활성
            # (원본 유지: 차선 존재하거나 geom 가능하면 auto off, 아니면 on)
            self.auto_lane_change_enable = self._is_last_lane(side)
            self.next_lane_change = False

        elif self.lane_change_state == LaneChangeState.preLaneChange:
          if side is None:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none
          else:
            self.lane_change_direction = LaneChangeDirection.left if blinker_state == BLINKER_LEFT else LaneChangeDirection.right
            # An explicit lever press asks for this change: no steering-torque confirmation needed.
            if self.next_lane_change and driver_enabled and (stalk_press == blinker_state or (self._k9_fork_lamp and driver_changed)):   # K9는 레버 신호가 없어 새로 켠 깜빡이로 앎
              self.next_lane_change = False

            # torque direction cond
            torque_cond = (carstate.steeringTorque > 0) if blinker_state == BLINKER_LEFT else (carstate.steeringTorque < 0)
            torque_applied = carstate.steeringPressed and torque_cond

            # BSD config
            ignore_bsd = (self.laneChangeBsd < 0)
            block_lanechange_bsd = (self.laneChangeBsd == 1)
            bsd_active = (side.bsd_hold_counter > 0) and (not ignore_bsd)
            side_clear_without_line = (side.lane_available or side.edge_available) and \
                                      (not side.side_object_detected) and (not bsd_active)
            atc_driver_confirm = atc_lane_change_requested and driver_enabled and not self._k9_fork_lamp and not self.k9ExitOnly   # 깜빡이가 차선 확인을 건너뛰게 하지 않음
            # A new lane can trigger ATC, but must pass the current LaneLineCheck policy.
            atc_geometry_release = atc_lane_change_only and auto_lane_change_trigger and side.lane_change_available_geom
            atc_line_release = ((atc_driver_confirm or atc_geometry_release) and side_clear_without_line) or \
                               ((self._k9_city_solid or self._k9_exit_solid) and side_clear_without_line) or \
                               (self._k9_left_solid_ok and bool(carstate.leftBlinker and not carstate.rightBlinker) and blinker_state == BLINKER_LEFT and
                                (driver_enabled or self.carrot_lane_change_count > 0) and not self.next_lane_change and   # 깜빡이 한 번에 한 차로
                                side.lane_available and side_clear_without_line)
            # A fresh opening can also admit a repeat after a confirmed crossing. Keep
            # dashed confirmation separate and never count a remote command as an opening.
            atc_repeat_ready = atc_dashed_ready or (
              atc_geometry_release and atc_inputs_clear and self.carrot_lane_change_count == 0 and
              side.lane_line_info_mod not in (0, 5)
            )

            # Arm automatic ATC only after this side has actually become the last lane.
            # Keep it latched so a newly appearing lane can start the maneuver later.
            if atc_lane_change_only and self._is_last_lane(side):
              self.auto_lane_change_enable = True

            if not desire_enabled or below_lane_change_speed:
              self.lane_change_state = LaneChangeState.off
              self.lane_change_direction = LaneChangeDirection.none
            else:
              # 차선변경 시작 조건:
              # - side.lane_change_available는 BSD+object 포함(요구사항)
              # - 하지만 BSD 중에도 torque override 허용해야 하므로, BSD 분기를 별도로 둠(원본 동작 유지)
              # LaneLineCheck=2: 실선에서도 토크 override 허용
              solid_line_blocked = (self.laneLineCheck >= 2) and (not side.lane_change_available_geom) and \
                                   (side.lane_available or side.edge_available)
              block_released = side.lane_change_available_released
              # A BSD/radar release must not start pure ATC unless ATC was armed at a last lane.
              # Driver blinkers retain the existing retry behavior.
              block_released_auto = block_released and (driver_enabled or self.auto_lane_change_enable) and \
                                    not atc_lane_change_retry_line_blocked
              start_gate = (side.lane_change_available_geom and self.lane_change_delay == 0) or \
                           side.lane_line_info_edge_detect or solid_line_blocked or block_released_auto or atc_line_release
              # Only automatic Tesla requests wait for their own echoed, physically confirmed lamp session.
              signal_ready = (not self.tesla_auto_signals or driver_enabled or
                              (self.auto_signal_request_id != 0 and
                               getattr(carstate, "autoTurnSignalReadyRequestId", 0) == self.auto_signal_request_id))
              can_start = False
              if start_gate and not lever_undecided and signal_ready:
                if solid_line_blocked:
                  if atc_line_release or (torque_applied and not (bsd_active and block_lanechange_bsd)):
                    can_start = True
                elif bsd_active:
                  if torque_applied and (not block_lanechange_bsd):
                    can_start = True
                elif self.laneChangeNeedTorque > 0 or (self.next_lane_change and not atc_repeat_ready):
                  if torque_applied:
                    can_start = True
                elif driver_enabled and self.atc_unverified_lamp == blinker_state:
                  can_start = torque_applied and (side.lane_change_available or atc_line_release)
                elif driver_enabled:
                  # driver blinker면 바로 시작(원본 유지)
                  # 단, object/bzd 막힘은 side.lane_change_available에서 걸림
                  if side.lane_change_available or atc_line_release:
                    can_start = True
                else:
                  if torque_applied or ((not atc_lane_change_manual_only) and (
                    auto_lane_change_trigger or side.lane_line_info_edge_detect or block_released_auto or atc_dashed_ready
                  )):
                    # 여기서는 시작 직전 안전성 체크
                    if side.lane_change_available or atc_line_release:
                      can_start = True
              # 교차검증(12-25): 합류·비켜 주기·원격 요청, 분기 반대쪽, 진욱님이 깜빡이를 켠 것은 막지 않음
              k9_fork_own = (self.k9NooNavi > 0 and self.carrot_lane_change_count == 0 and
                             self.atc_type == ("fork left" if target_left else "fork right") and
                             not (carstate.leftBlinker if target_left else carstate.rightBlinker))
              # K9(12-25 진욱님): 왼쪽 분기는 스스로 옮기지 않음. 깜빡이를 켜야 옮김. 분기점 바로 앞(K9ForkLateCut)에서는 깜빡이만으로는 안 함
              if can_start and blinker_state == BLINKER_LEFT and self._k9_left_fork(carrotMan):
                if atc_lane_change_only and self.atc_type == "fork left" and self.carrot_lane_change_count == 0:
                  can_start = False
                elif self._k9_fork_lamp and not torque_applied and (self._k9_fork_lamp_used or (
                     self.k9ForkLateCut > 0 and float(carrotMan.xDistToTurn) < max(25.0, float(carstate.vEgo) * self.k9ForkLateCut * 0.1))):
                  can_start = False     # 깜빡이 한 번에 한 차로(더 가려면 껐다 다시 켜거나 핸들을 밂)
              # K9(12-26 로그 0000020d 3060초): 분기점을 이미 지났는데 '분기' 안내가 50m 더 남아, 굽은 길에서 핸들을 잡은 힘을
              # 오른쪽으로 옮기라는 뜻으로 보고 맨 오른쪽 차로로 또 옮기려 함 → 지난 뒤에는 깜빡이를 켰을 때만
              if can_start and atc_lane_change_only and self.atc_type in ("fork left", "fork right") and self.carrot_lane_change_count == 0 and \
                 not (carstate.leftBlinker if target_left else carstate.rightBlinker) and float(getattr(carrotMan, "xDistToTurn", 1.0)) <= 0.0:
                can_start = False
              # K9(12-26 진욱님): 스스로 하는 것은 맨 오른쪽 차로에서 나가는 차로로 한 번 들어가는 것뿐(450m 안). 핸들 힘만으로도 그 밖에는 안 옮김
              if can_start and self.k9ExitOnly and atc_lane_change_only and self.carrot_lane_change_count == 0 and not (
                 self.atc_type == "fork right" and self._k9_exit_last and not self._k9_exit_used and
                 0.0 < float(getattr(carrotMan, "xDistToTurn", 0.0)) < K9_EXIT_START_MAX_M):
                can_start = False
              if can_start and atc_lane_change_only and not torque_applied:
                oem_bsd = getattr(carstate, "leftBlindspotOem" if target_left else "rightBlindspotOem", False)
                can_start = not earlier_exit and not oem_bsd
                # K9(12-25 진욱님 "3차로로 가면 그대로 가야지", 로그 00000207 1989초: 2·3차로 다 분기로 가는데 138m 앞에서 2 → 3차로로 옮김):
                # 분기 그림에서 지금 차로와 그 옆 차로가 모두 분기로 가면 스스로 옮기지 않음(핸들로 밀거나 깜빡이를 켜면 됨)
                if can_start and k9_fork_own:
                  try:
                    k9_hold = self._k9_lane_hold(target_left, max(0.0, float(carrotMan.xDistToTurn)))
                    if k9_hold in ("STAY", "NEW"):
                      can_start = False
                      self.k9AvoidLog, self._k9_log_frames = "K9FORK:" + k9_hold, int(1.0 / DT_MDL)
                  except Exception:
                    pass
                # K9: 분기점까지 남은 시간이 너무 짧으면(기본 2초, 진욱님 차는 묶음 35로 4초) 차가 스스로 시작하지 않는다(무리한 진입 방지).
                # 운전자가 핸들에 힘을 주면 이 조건과 상관없이 시작한다. K9ForkLateCut 0.1초 단위, 0이면 끔.
                if can_start and self.k9ForkLateCut > 0 and self.atc_type in ("fork left", "fork right"):
                  k9_left = getattr(carrotMan, "xDistToTurn", None)
                  if k9_left is not None and float(k9_left) < max(25.0, float(carstate.vEgo) * self.k9ForkLateCut * 0.1):
                    can_start = False
                # Raw 0 also occurs on cars without OEM lane-type input. Retain their geometry path.
                if right_atc_lane_change and side.lane_line_info_raw != 0 and not self._k9_city_solid and not self._k9_exit_solid:
                  can_start = can_start and (atc_dashed_ready if side.lane_line_info_mod in (0, 5) else atc_inputs_clear)
              # K9(12-22): 바로 왼쪽에 방금 마주 오는 차가 지나갔으면 그쪽은 중앙선 너머 → 깜빡이(좌회전용)·자동으로는 안 옮김.
              # 왼쪽으로 핸들을 밀면 그대로 시작(운전자 뜻)
              # K9(12-22 진욱님 "깜빡이 켜고 2초 본 뒤"): 경로 차로 변경(분기·시내)을 차가 스스로 시작할 때. 시작 조건이 한 번 다 맞으면
              # 깜빡이를 켜고, 그 뒤 2초 동안 옆 차·사각지대·차선 조건이 계속 맞아야 옮김. 깨지면 처음부터(최대 6초, 미리 켜기 한도와 같음).
              # NOO·추월처럼 요청으로 들어온 것(carrot_lane_change_count)은 이미 2초를 켰으므로 제외
              if (self.k9AutoBlinker > 0 and atc_lane_change_only and not torque_applied and self.carrot_lane_change_count == 0 and
                  not assistant_direction and self._k9_bl_pre_block <= 0.0):
                # 교차검증(12-22): 기다리는 2초 동안, 한 번만 뜨는 시작 신호(차로가 열림 등) 말고는 원래 조건을 매 주기 다시 확인
                k9_dist = getattr(carrotMan, "xDistToTurn", None)
                k9_late = bool(self.k9ForkLateCut > 0 and self.atc_type in ("fork left", "fork right") and k9_dist is not None and
                               float(k9_dist) < max(25.0, float(carstate.vEgo) * self.k9ForkLateCut * 0.1))
                k9_dash = bool(not right_atc_lane_change or side.lane_line_info_raw == 0 or self._k9_city_solid or self._k9_exit_solid or
                               (atc_dashed_ready if side.lane_line_info_mod in (0, 5) else atc_inputs_clear))
                k9_safe = bool((side.lane_change_available or atc_line_release) and not bsd_active and not earlier_exit and
                               not self._k9_onc_latch and not atc_lane_change_manual_only and not k9_late and k9_dash and
                               not lever_undecided and self.laneChangeNeedTorque == 0 and
                               not getattr(carstate, "leftBlindspotOem" if target_left else "rightBlindspotOem", False))
                if k9_safe and k9_fork_own:
                  try:   # K9(12-25 교차검증): 깜빡이를 켜고 기다리는 2초 사이에 '그대로 가기'가 되어도 옮기지 않음
                    k9_safe = self._k9_lane_hold(target_left, max(0.0, float(k9_dist))) not in ("STAY", "NEW")
                  except Exception:
                    pass
                k9_key = (blinker_state, self.atc_type)
                if k9_key != self._k9_bl_fsm_key:
                  self._k9_bl_fsm_t, self._k9_bl_fsm_key = 0.0, k9_key
                if can_start and self._k9_bl_fsm_t <= 0.0:
                  self._k9_bl_fsm_t = DT_MDL
                elif self._k9_bl_fsm_t > 0.0:
                  self._k9_bl_fsm_t = self._k9_bl_fsm_t + DT_MDL if k9_safe else 0.0
                can_start = self._k9_bl_fsm_t >= 2.0 and k9_safe
                if self._k9_bl_fsm_t > 0.0:
                  self._k9_bl_pre, self._k9_bl_pre_hold = blinker_state, int(0.5 / DT_MDL)
                if can_start:
                  self._k9_bl_fsm_t = 0.0
              else:
                self._k9_bl_fsm_t = 0.0
              # K9(12-22): 운전자가 깜빡이만 켠 것으로는 옮기지 않음. 그쪽으로 핸들까지 밀면 옮김
              # K9BlinkerLaneChange 1이면 깜빡이만으로도 옮김. 추월을 기다리는 중이면 추월 쪽 확인(앞 간격 등)을, 합류 중이면 합류 쪽 확인을 따름
              # K9(12-25 진욱님 "80 이하에서는 추월을 못 하니 자동으로 차선 변경"): 2면 추월을 하지 않는 도로(제한 80 미만, 80~99 일반도로)에서만
              k9_lamp_ok = (self.k9BlinkerChange > 0 and not (self.k9BlinkerChange == 2 and self._k9_road_ok and not self._k9_fork_lamp) and not self.k9_merge.state and not self._k9_merge_lamp and not self._k9_lever_wait and
                            not (self._k9_prompt_frames > 0 and str(self.k9Prompt).startswith("slow:")) and
                            not (blinker_state == BLINKER_RIGHT and self._k9_return_wait()))
              # K9(12-26 교차검증): 추월·복귀의 엄한 확인(앞 간격 등)에 걸려 깜빡이를 켜도 계속 안 옮기던 것 → 3초 넘게 켜 두면 보통 차로 변경으로
              if self.k9ExitOnly and self._k9_lamp_long(blinker_state):
                k9_lamp_ok = True
              if can_start and self.k9BlinkerNoChange > 0 and driver_enabled and not torque_applied and not k9_lamp_ok:
                can_start = False
                # 추월·합류를 기다리는 중이면 핸들을 밀라고 하지 않음(앞 간격 확인을 건너뛰게 됨)
                self._k9_why_push = not (self._k9_lever_wait or (blinker_state == BLINKER_RIGHT and self._k9_return_wait()) or self.k9_merge.state or self._k9_merge_lamp or
                                         (self._k9_prompt_frames > 0 and str(self.k9Prompt).startswith("slow:")))
              if can_start and blinker_state == BLINKER_LEFT and self.k9_left_mark.yellow and not torque_applied:
                can_start = False     # K9(12-27): 왼쪽 선이 노란 중앙선이면 깜빡이만으로는 넘지 않음
              if can_start and self._k9_onc_latch and not torque_applied:
                can_start = False
                self._k9_onc_block = True
              if can_start and assistant_direction and not self.tesla_auto_signals and self.assistant_lane.signal_route != 'ordinary':
                # Reserve our lamp before publishing its intent. A delayed blink must never become driver input.
                self.boundary_indicator.own(time.monotonic(), blinker_state)
                can_start = self.assistant_lane.request_signal(assistant_direction, carstate)
              elif self.assistant_lane.signal_id:
                # Once armed, losing admission cancels the attempt rather than rearming a delayed maneuver.
                can_start = False
                self.assistant_lane.publish('rejected', 'lane_conditions_changed')
                self.carrot_lane_change_count = 0
                self.lane_change_state = LaneChangeState.off
                self.lane_change_direction = LaneChangeDirection.none
              if can_start and self._k9_merge_own and blinker_state == BLINKER_LEFT and not self._k9_merge_clear:
                can_start = False     # 합류: 시작하는 바로 그 순간에도 옆이 비어 있어야 함(핸들을 밀고 있어도)
              if can_start:
                self.lane_change_state = LaneChangeState.laneChangeStarting
                self._k9_fork_lamp_used = self._k9_fork_lamp
                self._k9_exit_own = False
                if self.atc_type == "fork right" and blinker_state == BLINKER_RIGHT:
                  self._k9_exit_own = bool(self._k9_exit_solid and atc_lane_change_only and not torque_applied and self.carrot_lane_change_count == 0)
                  # 진욱님이 깜빡이로 맨 오른쪽 차로까지 옮긴 것은 세지 않음(그 뒤 나가는 차로에 못 들어가게 됨)
                  self._k9_exit_moving = bool(atc_lane_change_only and self.carrot_lane_change_count == 0)
                  if self._k9_exit_moving or self._k9_exit_seen or self.k9_exit_open:
                    self._k9_exit_used = True
                  if self._k9_exit_own:   # 선을 넘기 전에 옆에 차가 나타나면 멈춤(비켜 주기와 같은 멈춤)
                    self._k9_yield_own, self._k9_yield_bad, self._k9_avoid_own = "R", 0, False
                    self._k9_yield_lamp = False
                if self.k9ExitOnly and driver_enabled and not torque_applied:   # K9(12-26 교차검증): 깜빡이만으로 시작한 것도 선을 넘기 전에 옆에 차가 나타나면 멈춤
                  self._k9_yield_own, self._k9_yield_bad, self._k9_avoid_own = ("L" if blinker_state == BLINKER_LEFT else "R"), 0, False
                  self._k9_yield_lamp = True      # 진욱님이 시작한 것: "차로를 옮깁니다" 알림은 띄우지 않음

        elif self.lane_change_state == LaneChangeState.laneChangeStarting:
          # A press before the car centre crossed the line re-lights this change's lamp and is ignored (never a second
          # lane at once); one after it asks for the next change. The model keeps the lane-change probability up
          # ~1.5 s past the crossing, so waiting for laneChangeFinishing missed them (2026-10-05 drive: 4/4 next-lane
          # presses came 0.1-1.1 s after the crossing, all still in laneChangeStarting).
          since_crossing = self.crossing.update(modeldata, self.lane_change_direction == LaneChangeDirection.left)
          if stalk_press != BLINKER_NONE and since_crossing >= 0.0:
            self.queued_lane_change = stalk_press
          self.lane_change_ll_prob = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)
          if lane_change_prob < 0.02 and self.lane_change_ll_prob < 0.01:
            self.lane_change_state = LaneChangeState.laneChangeFinishing
            self.finishing_timer = 0.0

        elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
          self.finishing_timer += DT_MDL
          crossed = self.crossing.since >= 0.0  # the crossing was seen during laneChangeStarting
          if stalk_press != BLINKER_NONE and (crossed or self.finishing_timer >= STALK_QUEUE_GUARD_S):
            self.queued_lane_change = stalk_press
          self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL, 1.0)
          if self.lane_change_ll_prob > 0.99:
            self.lane_change_direction = LaneChangeDirection.none
            if desire_enabled:
              self.lane_change_state = LaneChangeState.preLaneChange
              # Holding the blinker through the change still needs torque for the next one; a lever press
              # made during finishing (same side as the lamp) is an explicit request and does not.
              self.next_lane_change = not (driver_enabled and self.queued_lane_change == blinker_state)
              self.atc_repeat_crossed = crossed
              if right_atc_lane_change:
                # Re-arm only at the new last lane. The previous opening may still be visible.
                self.auto_lane_change_enable = False
              self.queued_wait = 0.0
            else:
              self.lane_change_state = LaneChangeState.off

    # timer
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.lane_change_timer = 0.0
    else:
      self.lane_change_timer += DT_MDL

    # commit last per-side
    self.left.commit_last()
    self.right.commit_last()

    self.prev_desire_enabled = desire_enabled

    # 반대 방향 토크로 cancel (기존 유지)
    steering_pressed_cancel = carstate.steeringPressed and (
      (carstate.steeringTorque < 0 and blinker_state == BLINKER_LEFT) or
      (carstate.steeringTorque > 0 and blinker_state == BLINKER_RIGHT)
    )
    if steering_pressed_cancel and self.lane_change_state != LaneChangeState.off:
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_state = LaneChangeState.off
      self.blinker_ignore = True
      self.k9_noo.cool_t = max(self.k9_noo.cool_t, 10.0)   # K9: 이 길로 멈춰도 NOO가 바로 다시 옮기지 않게

    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.crossing = LaneCrossing()
    # A queued request lives until the next change starts; waiting in preLaneChange (blocked) it gets the same
    # 5 flashes as a one-touch press, and it ends if the lamp side changes or everything goes off.
    if self.lane_change_state == LaneChangeState.preLaneChange and self.queued_lane_change != BLINKER_NONE:
      self.queued_wait += DT_MDL
    if self.lane_change_state == LaneChangeState.off or        (self.lane_change_state == LaneChangeState.laneChangeStarting and
        prev_lane_change_state == LaneChangeState.preLaneChange) or        (self.lane_change_state == LaneChangeState.preLaneChange and
        (self.queued_wait >= LEVER_REQUEST_WAIT_S or self.queued_lane_change != blinker_state)):
      self.queued_lane_change = BLINKER_NONE

    hold = self.lever_wait.update_hold(self.lane_change_state, blinker_state)
    if self.queued_lane_change != BLINKER_NONE:
      # The lamp of a press made during a change may stop before that change ends (2026-10-05: ~2.5 s after the
      # press), which would drop the request just as it becomes due: keep it lit until the queued change starts.
      hold = self.queued_lane_change
    self.blinker_hold_direction = {BLINKER_LEFT: LaneChangeDirection.left,
                                   BLINKER_RIGHT: LaneChangeDirection.right}.get(hold, LaneChangeDirection.none)

    # final desire
    if self.turn_direction != TurnDirection.none:
      self.desire = TURN_DESIRES[self.turn_direction]
      self.lane_change_direction = self.turn_direction
    else:
      self.desire = DESIRES[self.lane_change_direction][self.lane_change_state]
    self.lever_turn = lever_decided_turn and self.turn_direction != TurnDirection.none
    if self.tesla_auto_signals:
      self._update_auto_signal(carstate, carrotMan, lateral_active, atc_enabled, atc_st, driver_st, prev_lane_change_state,
                               turn_hold_allowed, turn_pose)
    if self.tesla_auto_signals and (self.lane_change_state == LaneChangeState.off or self._auto_lane_completed):
      self._auto_app_direction = BLINKER_NONE

    try:
      phase = {LaneChangeState.off: 'off', LaneChangeState.preLaneChange: 'preLaneChange',
               LaneChangeState.laneChangeStarting: 'laneChangeStarting', LaneChangeState.laneChangeFinishing: 'laneChangeFinishing'
               }.get(self.lane_change_state, 'unknown')
      direction = {LaneChangeDirection.left: 'left', LaneChangeDirection.right: 'right'}.get(self.lane_change_direction, 'none')
      self.assistant_lane.after(phase, direction, crossed=self.crossing.since >= 0)
    except (OSError, ValueError, TypeError, KeyError):
      pass  # Missing feedback is not completion; the caller must report unknown.

    # keep pulse
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.laneChangeStarting):
      self.keep_pulse_timer = 0.0
    elif self.lane_change_state == LaneChangeState.preLaneChange:
      self.keep_pulse_timer += DT_MDL
      if self.keep_pulse_timer > 1.0:
        self.keep_pulse_timer = 0.0
      elif self.desire in (log.Desire.keepLeft, log.Desire.keepRight):
        self.desire = log.Desire.none

    # Origin is latched before injected lamps can look like driver input.
    # preLaneChange is deliberately excluded: indicate only actual lane changes.
    turning = self.desire in (log.Desire.turnLeft, log.Desire.turnRight)
    changing = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    # Record the initiator once. A matching route or releasing the driver's
    # lever during a manual change must not turn it into an ATC announcement.
    if not changing:
      self.atc_lane_change = False
    elif prev_lane_change_state not in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing):
      self.atc_lane_change = bool(
        not assistant_direction and not self._auto_app_direction and self.carrot_lane_change_count == 0 and
        ((atc_enabled and not driver_enabled and atc_lane_change_only) or
         (self.tbt_lane_input and driver_enabled and not physical_stalk_press))
      )
    continuing = changing if self.auto_turn_signal_lane_change else turning
    if not continuing or self.lane_change_direction != self.auto_turn_signal:
      self.auto_turn_signal = LaneChangeDirection.none
    if self.auto_turn_signal == LaneChangeDirection.none and atc_enabled and not driver_enabled and self.atc_active == 1:
      if turning and self.atc_type in ("turn left", "turn right"):
        self.auto_turn_signal = self.lane_change_direction
        self.auto_turn_signal_lane_change = False
      elif self.lane_change_state == LaneChangeState.laneChangeStarting and atc_lane_change_only:
        self.auto_turn_signal = self.lane_change_direction
        self.auto_turn_signal_lane_change = True
    # K9: 길가·갓길 정차 차량 비켜가기 (차선 안에서만, 곡률 보정값은 modeld가 적용)
    self.k9_edge_dk = self._k9_edge_avoid(carstate, modeldata, radarState, lateral_active, carrotMan)
    # K9: 분기 앞 차로 안 미리 붙기. 길가 비켜가기가 움직이는 중이면 그쪽이 우선.
    hug_dk = self._k9_exit_hug(carstate, modeldata, lateral_active, carrotMan)
    edge_busy = self.k9_edge_dk != 0.0 or abs(self.k9_edge.offset_cmd) >= 0.02
    keep_dk = self._k9_lane_keep(carstate, modeldata, radarState, carrotMan, lateral_active,
                                 not edge_busy and hug_dk == 0.0 and abs(self.k9_hug.offset_cmd) < 0.02)
    if not edge_busy:
      self.k9_edge_dk = hug_dk if hug_dk != 0.0 or abs(self.k9_hug.offset_cmd) >= 0.02 else keep_dk
    else:
      self.k9_hug.reset()
    # 부호 바로잡기(2026-12-18): 두 모듈은 '왼쪽 +'로 계산하지만 openpilot의 action.desiredCurvature는 '오른쪽 +'다.
    # 로그 000001fc-40으로 확인: action 곡률과 '차선이 오른쪽으로 휘는 정도' 상관 +0.95, 핸들각(왼쪽 +)과 -0.98.
    # 이전까지는 부호가 반대로 더해졌다(길가 비켜가기는 어떤 로그에서도 작동한 적 없음).
    self.k9_edge_dk = -self.k9_edge_dk
    # K9: 판단 결과를 modelV2.meta.desireLog 끝에 붙여 로그·알림에 쓴다.
    base_log = self.desireLog.split(" |K9")[0]
    k9_parts = []
    # K9(12-19): 자동 추월 중(차선 옮기는 중~앞차를 30m 앞설 때까지) 가속을 잠깐 더 허용하라고 종방향 계획에 알림.
    # 형식 K9OT:<제한속도>:<가속x0.01>. 제한속도를 모르면 0(그때는 크루즈 속도까지만).
    try:
      ret = self.k9_lead_avoid.ret
      if (self.k9LeadAvoidMode >= 4 and getattr(self, "k9OvertakeAccel", 0) > 0 and ret is not None and
          ret.get('dir') == 'laneLeft' and ret.get('phase') in ('going', 'passing') and not ret.get('plain') and
          (ret.get('phase') == 'passing' or self.lane_change_state != LaneChangeState.off)):
        k9_parts.append(f"K9OT:{int(getattr(self, '_k9_road_limit', 0))}:{int(self.k9OvertakeAccel)}")
    except Exception:
      pass
    if self._k9_prompt_frames > 0 and not (self._k9_ask and self._k9_ask_t >= 8.0):
      k9_parts.append(f"K9AV:PROMPT:{self.k9Prompt}")
      if str(self.k9Prompt).startswith(("return:", "cancel:")):
        k9_parts.append(f"K9RT:{max(0, math.ceil(K9_RET_AUTO_S - self._k9_ret_ask_t))}")   # 화면의 '몇 초 뒤 스스로 복귀'
    else:
      if self._k9_ask and self._k9_ask_bad < K9_ASK_HIDE_S:
        k9_parts.append("K9AV:ASK:slow:laneLeft")
      if self._k9_log_frames > 0:        # 안내가 떠 있어도 진단 기록은 제때 남김(교차검증 12-25)
        self._k9_log_frames -= 1
        k9_parts.append(self.k9AvoidLog)
    if self.k9_noo.log:
      k9_parts.append(self.k9_noo.log)
    try:
      k9_why = self._k9_why_wait(carstate, radarState)
    except Exception:
      k9_why = ""
    k9_parts += [p for p in (k9_why, self._k9_spot_log) if p]
    if self._k9_city_solid and self.lane_change_state != LaneChangeState.off:
      k9_parts.append("K9CITY:SOLID")   # 시내 실선 넘기 조건으로 차로 옮기는 중
    if self._k9_onc_block:
      k9_parts.append("K9ONC:L")   # 왼쪽이 마주 오는 차로라 옮기지 않음
    if self._k9_prep_type:
      k9_parts.append(f"K9CITY:PREP:{self._k9_prep_side}")   # 직진 경로인데 지금 차로가 경로에 안 맞아 미리 옮기는 중
    if self._k9_noo_alert():
      k9_parts.append(f"K9NOOP:{self.k9_noo.side}")   # 화면 예고용
    elif self._k9_yield_own and not self._k9_yield_lamp and self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing):
      k9_parts.append(f"K9NOOP:{self._k9_yield_own}")  # 비켜 주기도 같은 알림
    if self.k9MergeYieldMode > 0 and self.k9_yield is not None and self.k9_yield.state:
      k9_parts.append(self.k9_yield.log())
    if self.k9CamPoorMode > 0 and self.k9_cam.low:
      k9_parts.append("K9CAM:LOW")                     # 속도는 carrot_serv
    if self.k9CamPoorMode > 0 and self.k9_cam.alert:
      k9_parts.append("K9CAMP:1")                      # 화면·소리 알림용
    k9_bl = self._k9_blinker_side(carstate, carrotMan, lateral_active, atc_valid)
    if self.k9SideCam > 0:                      # 옆 카메라: 옮기기 전 알림 때부터(깜빡이로는 쓰지 않음)
      k9_sc = k9_bl or self._k9_cam_prompt_side(lateral_active)
      if k9_sc != BLINKER_NONE:
        k9_parts.append("K9SC:L" if k9_sc == BLINKER_LEFT else "K9SC:R")
    if k9_bl != BLINKER_NONE and self.k9AutoBlinker > 0:
      k9_parts.append("K9BL:L" if k9_bl == BLINKER_LEFT else "K9BL:R")   # 깜빡이 요청(controlsd → carcontroller)
    if self.k9_merge.state:
      k9_parts.append(self.k9_merge.log())      # OPEN 합류 가능, HOLD 속도만 유지
      if self.k9_merge.prompt and self.lane_change_state == LaneChangeState.off:
        k9_parts.append("K9MGP:WAIT")             # 화면 안내용(한 번만)
    if self._k9_turn_log > 0 and self.k9_turn_mem is not None:
      self._k9_turn_log -= 1
      k9_parts.append(f"K9TM:{self.k9_turn_mem.state}")
    if self._k9_mem_log_frames > 0 and self.k9_exit_mem is not None:
      self._k9_mem_log_frames -= 1
      k9_parts.append(f"K9XM:{self.k9_exit_mem.state}")
    color_log = self.k9_color.log() if self.k9OvertakeColor > 0 else ""
    if color_log:
      k9_parts.append(color_log + (":GO" if self._k9_color_go > 0 else ""))   # GO = 켜져 있었다면 여기서 추월
    hug_log = self.k9_hug.log() if self.k9ExitHugMode > 0 else ""
    if hug_log:
      k9_parts.append(hug_log)
    for keep_log in (self.k9_truck.log(), self.k9_ramp.log() if self.k9_ramp is not None else "", self.k9_road_curve.log() if self.k9CurveCenter > 0 else ""):
      if keep_log:
        k9_parts.append(keep_log)
    edge_log = self.k9_edge.log() if self.k9EdgeAvoidMode > 0 else ""
    if edge_log:
      k9_parts.append(edge_log)
    self.desireLog = base_log + "".join(f" |{p}" for p in k9_parts)
    return self.desire

  def _k9_navi_trust(self):
    """교차검증(12-21): 티맵 "지금 몇 차로"는 시속 50 이상에서 49%가 1차로, 맨 끝 차로는 1%뿐이었고 카메라가 확실히 맨 오른쪽
    차로라고 본 장면의 0.7%만 맞음 → 카메라와 맞을 때만 씀. 맞지 않으면 None(원래 카메라 규칙만).
    - 티맵 1차로 = 카메라도 왼쪽이 맨 끝일 때만, 티맵 맨 끝 차로 = 카메라도 오른쪽이 맨 끝일 때만
    - 카메라가 맨 끝이라 보는데 티맵이 아니라고 하면 안 씀. 가운데 차로 번호는 확인할 수 없어 안 씀. 1초 넘게 계속 맞아야 씀."""
    lane = getattr(self, "k9_navi_lane", None)
    try:
      if lane is None or not bool(lane.visible):
        self._k9_navi_ok_t = 0.0
        return None
      n, cur = int(lane.count), int(lane.currentLane)
      last_l = DesireHelper._is_last_lane(self.left)
      last_r = DesireHelper._is_last_lane(self.right)
      # 교차검증 2차(12-21): 카메라는 '맨 끝인지'만 알 수 있어 가운데 차로 번호(2~n-1)는 맞는지 확인할 길이 없음 → 맨 끝 차로일 때만 씀
      ok = 1 <= cur <= n <= 16 and (cur == 1 or cur == n) and \
           ((cur == 1) == last_l) and ((cur == n) == last_r)
    except Exception:
      ok = False
    self._k9_navi_ok_t = self._k9_navi_ok_t + DT_MDL if ok else 0.0
    return lane if self._k9_navi_ok_t >= 1.0 else None

  def _k9_count_lane(self, modeldata):
    try:
      self.k9_cam_lane.update(DT_MDL, -float(modeldata.roadEdges[0].y[0]), float(modeldata.roadEdgeStds[0]),
                              self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing))
    except Exception:
      self.k9_cam_lane = CamLane()
    try:
      self.k9_new_right.update(DT_MDL, float(modeldata.laneLines[2].y[0]), float(modeldata.roadEdges[1].y[0]), float(modeldata.laneLineProbs[2]),
                               float(modeldata.roadEdgeStds[1]),
                               self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing))
    except Exception:
      self.k9_new_right = NewLane()

  def _k9_lane_spots(self, carstate, modeldata, carrotMan):
    """오른쪽 차로가 열리고 없어지는 자리 배우기. 저장은 새로 배웠을 때, 1분에 한 번까지. 실패해도 주행에 영향 없음."""
    try:
      if self.k9_spots is None:
        try:
          data = self.params.get("K9LaneSpotData")
          data = data.decode() if isinstance(data, bytes) else (data or "")
        except Exception:
          data = ""
        self.k9_spots = LaneSpots(data)
      z = self.k9_spots
      if bool(getattr(carrotMan, "k9Tunnel", False)):   # 터널: 위치가 가상이라 배우지도 쓰지도 않음
        z.reset()
        self._k9_spot_log = ""
        return
      lc = 1 if self.lane_change_state == LaneChangeState.laneChangeStarting else 0
      if self.lane_change_state == LaneChangeState.laneChangeFinishing:
        lc = 2 if self.lane_change_direction == LaneChangeDirection.right else 3
      fork = float(carrotMan.xDistToTurn) if str(carrotMan.atcType) in ("fork right", "fork right prepare") else 0.0
      z.update(DT_MDL, float(carstate.vEgo), float(getattr(carrotMan, "xPosLat", 0.0)), float(getattr(carrotMan, "xPosLon", 0.0)),
               float(getattr(carrotMan, "xPosAngle", 0.0)), float(getattr(carrotMan, "nRoadLimitSpeed", 0)),
               float(modeldata.laneLines[2].y[0]), float(modeldata.laneLineProbs[2]),
               float(modeldata.roadEdges[1].y[0]), float(modeldata.roadEdgeStds[1]), lc, fork)
      self._k9_spot_log = f"K9SPOT:{int(z.hit[0])}:{z.hit[1]}:{int(z.s)}" if z.open is not None and z.hit is not None else ""
      self._k9_spots_save_t = max(0.0, self._k9_spots_save_t - DT_MDL)
      if z.dirty and self._k9_spots_save_t <= 0.0:
        z.dirty, self._k9_spots_save_t = False, 60.0
        self.params.put_nonblocking("K9LaneSpotData", z.dumps())
    except Exception:
      if self.k9_spots is not None:
        self.k9_spots.reset()
      self._k9_spot_log = ""

  def _k9_why_wait(self, carstate, radarState):
    """K9(12-25 진욱님 1번): 진욱님이 깜빡이를 켰는데 1초 넘게 옮기지 않으면 그 이유. 화면 글에만 쓰고 판단에는 안 씀."""
    left, right = bool(carstate.leftBlinker), bool(carstate.rightBlinker)
    if left != getattr(self, "_k9_why_left", left):      # 깜빡이 쪽이 바뀌면 처음부터
      self._k9_why_t, self._k9_why, self._k9_why_n = 0.0, "", 0.0
    self._k9_why_left = left
    if self.lane_change_state != LaneChangeState.preLaneChange or left == right or self._k9_bl_pre != BLINKER_NONE or \
       self.lane_change_direction != (LaneChangeDirection.left if left else LaneChangeDirection.right):
      self._k9_why_t, self._k9_why, self._k9_why_n = 0.0, "", 0.0
      return ""
    self._k9_why_t += DT_MDL
    side = self.left if left else self.right
    if (carstate.leftBlindspot if left else carstate.rightBlindspot):
      why = "BSD"
    elif self.k9_passed_block[0 if left else 1] or side.bsd_hold_counter > 0:
      why = "PASSED"
    elif side.side_object_detected:
      why = "CAR"
    elif left and self._k9_onc_latch:
      why = "ONC"
    elif not (side.lane_available or side.edge_available):
      why = "NOLANE"
    elif left and self.k9_left_mark.yellow:
      why = "YELLOW"
    elif not side.lane_change_available_geom:
      why = "SOLID"
    elif side.lane_line_info_raw // 10 == 2 or (left and self.k9_left_mark.yellow):
      why = "YELLOW"                              # 노란 선(중앙선일 수 있음): 밀라고 하지 않음
    elif not (side.lane_line_info_raw == 0 or side.lane_line_info_mod in (0, 5)):
      why = "SOLID"
    elif (self._k9_why_push and (side.lane_line_info_raw // 10 == 1 or not left) and   # 왼쪽은 흰 점선일 때만 side.lane_available and side.lane_change_available and side.lane_exist_count.counter >= 20 and
          target_front_clear(radarState, left=left)):
      why = "PUSH"                                # 점선, 차로 1초 넘게 보임, 옆·앞 비어 있음일 때만
    else:
      why = "CHECK"
    if why == "PUSH" and self._k9_why == "":
      self._k9_why = "CHECK"                      # 처음부터 바로 뜨지 않게
    if why != self._k9_why:                       # 글이 깜박이지 않게 0.5초 이어진 이유만 바꿈
      self._k9_why_n = getattr(self, "_k9_why_n", 0.0) + DT_MDL
      if self._k9_why in ("", "PUSH") or self._k9_why_n >= 0.5:   # '밀면 옮김' 안내는 조건이 깨지면 바로 지움
        self._k9_why, self._k9_why_n = why, 0.0
    else:
      self._k9_why_n = 0.0
    return f"K9WHY:{'L' if left else 'R'}:{self._k9_why}" if self._k9_why_t >= 1.0 else ""

  def _k9_left_fork(self, carrotMan, within=5000.0):
    """내 경로가 왼쪽 분기이고 그 안(m)인가. 진욱님(12-25): 오른쪽 분기는 자동, 왼쪽 분기는 깜빡이를 켰을 때만."""
    try:
      return str(carrotMan.atcType) in ("fork left", "fork left prepare") and -100.0 < float(carrotMan.xDistToTurn) <= within
    except Exception:
      return False

  def _k9_lane_hold(self, left, dist):
    """lane_hold + 티맵 차로 그림이 잠깐 비는 동안(그림은 3~4초마다 옴) 차로를 옮기지 않았으면 'STAY'를 4초(120m)까지 이어 감."""
    cur = self.k9_cam_lane.known()
    h = lane_hold(self.k9_navi_lane, cur, left, dist, self.k9_cam_lane.sure())
    now = time.monotonic()
    if h == "STAY":
      self._k9_stay = (cur, left, dist, now)
    else:
      s = getattr(self, "_k9_stay", None)
      gap = self.k9_navi_lane is None or not bool(getattr(self.k9_navi_lane, "visible", False))
      if h == "" and gap and s is not None and s[0] == cur and s[1] == left and 0.0 <= s[2] - dist < 120.0 and now - s[3] < 4.0:
        return "STAY"        # 4초 x 시속 108
    if h == "" and not left and self.k9_two_exit.on:
      return "STAY"          # K9(12-26): 분기로 가는 차로가 둘이고 지금이 끝에서 두 번째 → 맨 오른쪽으로 옮기지 않음
    if h == "" and not left and self.k9_two_exit.wait:
      return "NEW"           # 그 차로인지(점선) 본선인지(실선) 선 종류가 들어올 때까지 최대 2초
    if h == "" and not left and getattr(self, "_k9_learned_here", 0.0) <= 0:
      v = getattr(self, "_k9_v", 0.0)
      spot = self.k9_spots.advice(dist) if self.k9_spots is not None else ""
      if spot == "GO":
        return h             # 전에 본 자리: 이 차로는 분기까지 이어짐 → 기다리지 않음
      if spot == "MERGE" and v < NEW_LANE_V_MAX and dist > max(NEW_LANE_FREE_M, v * NEW_LANE_FREE_S):
        return "NEW"         # 전에 두 번 넘게 본 자리: 분기 전에 없어지는 합류 차로
    if h == "" and not left and getattr(self, "_k9_learned_here", 0.0) <= 0 and self.k9_new_right.wait(dist, getattr(self, "_k9_v", 0.0)):
      return "NEW"           # K9(12-25): 오른쪽 차로가 막 열림(합류 차로일 수 있고, 합류해 오는 차가 있을 수 있음) → 분기 350m(25초) 앞까지 지켜봄. 시속 70 아래만. 전에 옮긴 적 있는 곳이면 안 기다림
    return h

  def _k9_two_exit_update(self, carrotMan, modeldata):
    """분기로 가는 오른쪽 차로가 둘인지, 지금이 그중 왼쪽인지(TwoExit). 실패하면 원래대로(옮김)."""
    try:
      dist = float(getattr(carrotMan, "xDistToTurn", 0) or 0)
      if self.k9NooNavi <= 0 or self.atc_type != "fork right" or not 0.0 < dist < 450.0:
        self.k9_two_exit.__init__()
        return
      oks, n, fork = route_lanes(self.k9_navi_lane, dist, FORK_POINT_M)
      cam = self.k9_cam_lane.known()
      if cam and oks and cam not in oks:
        fork = False           # 카메라가 센 지금 차로가 갈 수 없는 차로 = 아직 본선(로그 0000020d 3045초, 2차로/갈 차로 3·4)
      self._k9_two_blank = self._k9_two_blank + 1 if not oks else 0
      if not oks and self._k9_two_blank <= int(1.5 / DT_MDL) and self.k9_two_exit.ready:
        oks, n, fork = self._k9_two_pic      # 차로 그림은 깜빡깜빡 비므로 1.5초까지는 앞 그림을 이어 씀
      elif oks:
        self._k9_two_pic = (oks, n, fork)
      self.k9_two_exit.update(DT_MDL, oks, n, fork, float(modeldata.roadEdges[1].y[0]) - float(modeldata.laneLines[2].y[0]),
                              int(self.right.lane_line_info_raw),
                              self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing),
                              dist / max(1.0, float(getattr(self, "_k9_v", 0.0))))
    except Exception:
      self.k9_two_exit.__init__()

  def _k9_exit_keep(self, carrotMan, move_left):
    """K9(12-21 진욱님) NOO 켜짐(모드 2 이상)·분기 5km 안·분기 쪽 맨 끝 차로면 반대쪽 '느린 앞차 추월'을 막는다."""
    try:
      if self.k9NooMode < 2:
        return False
      atc_type = str(getattr(carrotMan, "atcType", ""))
      fork_left = "left" in atc_type
      side = self.left if fork_left else self.right
      # K9(12-25): 가운데 경로 차로에 있어도, 경로로 갈 수 없는 옆 차로로는 추월하지 않음
      dist = float(getattr(carrotMan, "xDistToTurn", 0) or 0)
      if self.k9NooNavi > 0 and "fork" in atc_type and not atc_type.endswith(" canceled") and 0 < dist <= 5000:
        cur = self.k9_cam_lane.lane
        oks, _, _ = route_lanes(self.k9_navi_lane, dist)
        if cur in oks and (cur - 1 if move_left else cur + 1) not in oks:
          return True
      return exit_keep_block(atc_type, float(getattr(carrotMan, "xDistToTurn", 0) or 0),
                             DesireHelper._is_last_lane(side), move_left)
    except Exception:
      return False

  def _k9_turn_memory(self, carstate, carrotMan, lateral_active, modeldata=None):
    """K9(12-23 진욱님) 교차로 기억. 거든 회전을 배우고, 두 번 거든 교차로에서는 핸들을 조금 일찍 감게 한다(속도는 carrot_serv)."""
    self.k9_turn_early = 0.0
    self.k9_turn_gain = 1.0
    if self.k9TurnMemMode <= 0:
      return
    try:
      if self.k9_turn_mem is None:
        data = self.params.get("K9TurnMemData")
        self.k9_turn_mem = TurnMemory(data.decode() if isinstance(data, bytes) else (data or ""))
      mem = self.k9_turn_mem
      kind = str(carrotMan.atcType)
      nav = {"turn left": "L", "atc left": "L", "turn right": "R", "atc right": "R"}.get(kind, "")
      over = 0.0
      if modeldata is not None and nav and float(carrotMan.xDistToTurn) < 60.0:
        over = over_curvature(modeldata.orientation.z, modeldata.orientationRate.z, float(carstate.vEgo), nav)
      learned = mem.update(DT_MDL, float(carrotMan.xPosLat), float(carrotMan.xPosLon), float(carrotMan.xPosAngle), float(carstate.vEgo),
                           float(carstate.steeringAngleDeg), bool(carstate.steeringPressed), float(carstate.steeringTorque),
                           bool(lateral_active), nav, float(carrotMan.xDistToTurn), over=over, base=self.k9TurnMemMode >= 3,
                           applied=self.k9TurnMemMode >= 2)
      if learned:
        self.params.put_nonblocking("K9TurnMemData", mem.dumps())
      if mem.state.startswith("LEARN"):
        self._k9_turn_log = max(self._k9_turn_log, int(2.0 / DT_MDL)) if learned or self._k9_turn_log == 0 else self._k9_turn_log
        if self._k9_turn_log == 1:
          mem.state = ""
      if self.k9TurnMemMode >= 2 and lateral_active:
        self.k9_turn_gain = min(1.0, max(0.8, float(mem.gain)))
        if self.k9_turn_gain < 1.0:
          self._k9_turn_log = max(self._k9_turn_log, 2)
          if not mem.state.startswith("LEARN"):
            mem.state = f"WIDE:{int(round(self.k9_turn_gain * 100))}"
      elif mem.state.startswith("WIDE"):
        mem.state = ""
      if mem.early > 0.0 or mem.state == "CUT":
        self._k9_turn_log = max(self._k9_turn_log, 2)
        if self.k9TurnMemMode >= 2 and lateral_active and mem.early > 0.0:
          self.k9_turn_early = mem.early * (-1.0 if mem.early_side == "L" else 1.0)
    except Exception as e:
      self.k9_turn_early = 0.0
      self.k9_turn_gain = 1.0
      self.k9AvoidLog, self._k9_log_frames = f"K9TM:ERR:{type(e).__name__}", int(2.0 / DT_MDL)

  def _k9_merge_update(self, carstate, carrotMan, radarState, modeldata, lateral_active):
    """K9(12-23 진욱님) 고속도로 합류. 지금 왼쪽으로 옮기라고 하면 True."""
    mg = self.k9_merge
    try:
      if self.k9MergeMode <= 0:
        if mg.state or mg.lamp:
          mg.reset()
        return False
      highway = "고속도로" in str(carrotMan.szPosRoadName)
      dist, kind = float(carrotMan.xDistToTurn), str(carrotMan.atcType)
      passed = -dist if dist < 0.0 and kind in ("none", "none prepare", "") else None
      left = self.left
      lines, probs = modeldata.laneLines, modeldata.laneLineProbs
      off = self.lane_change_state == LaneChangeState.off
      moving = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
      clear = bool(left.lane_available and not left.side_object_detected and left.bsd_hold_counter == 0 and not carstate.leftBlindspot and
                   target_front_clear(radarState, left=True) and target_gap_clear(radarState, modeldata, carstate.vEgo, True) and
                   self._k9_onc_t <= 0.0)
      self._k9_merge_clear = clear
      # 깜빡이: 자동 깜빡이가 실제로 나가는 상태이거나 진욱님이 왼쪽을 켰을 때만(오른쪽·비상등이면 아님)
      lamp_ok = bool((self.k9AutoBlinker > 0 or carstate.leftBlinker) and not carstate.rightBlinker)
      go = mg.update(DT_MDL, int(self.k9MergeMode), highway, int(carrotMan.nRoadLimitSpeed), passed, float(carstate.vEgo),
                     float(carstate.steeringAngleDeg), -float(modeldata.roadEdges[0].y[0]), float(probs[0]), float(probs[1]),
                     float(lines[1].y[0]) - float(lines[0].y[0]), bool(lateral_active), off,
                     moving and self.lane_change_direction == LaneChangeDirection.left, clear, int(left.lane_line_info_raw) == 0,
                     bool(carstate.steeringPressed and carstate.steeringTorque > 0), bool(carstate.steeringPressed and carstate.steeringTorque < 0),
                     [(float(o.dRel), float(o.vRel)) for o in radarState.leadsLeft], lamp_ok,
                     self.lane_change_state == LaneChangeState.laneChangeFinishing or self.crossing.since >= 0.0)
      return go is not None
    except Exception as e:
      mg.reset()
      self._k9_merge_clear = False
      self.k9AvoidLog, self._k9_log_frames = f"K9MG:ERR:{type(e).__name__}", int(2.0 / DT_MDL)
      return False

  def _k9_yield_update(self, carstate, carrotMan, radarState, modeldata, lateral_active):
    """K9(12-24 진욱님) 합류 차 비켜 주기. 지금 옮기라고 하면 'laneLeft'/'laneRight'. 옮기는 조건은 자동 추월과 같은 확인을 씀."""
    try:
      if self.k9MergeYieldMode <= 0:
        if self.k9_yield is not None:
          self.k9_yield.reset()
        return None
      if self.k9_yield is None:
        data = self.params.get("K9MergeYieldData")
        self.k9_yield = MergeYield(data.decode() if isinstance(data, bytes) else (data or ""))
      my = self.k9_yield
      lines, probs = modeldata.laneLines, modeldata.laneLineProbs
      highway = "고속도로" in str(carrotMan.szPosRoadName) and int(carrotMan.nRoadLimitSpeed) >= 80
      moving = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
      lc = "off" if not moving else "left" if self.lane_change_direction == LaneChangeDirection.left else "right"
      dist, info = float(carrotMan.xDistToTurn), int(carrotMan.xTurnInfo)
      ret = self.k9_lead_avoid.ret
      # 내 경로의 분기·회전이 3km 안이거나, 추월·회피·합류가 이미 차로를 정하고 있으면 하지 않음
      # K9OvertakeLever: 깜빡이로 답하지 않은 추월 알림은 차로를 정한 것이 아니므로 비켜 주기를 막지 않음(교차검증 12-24)
      asking = bool(self.k9OvertakeLever > 0 and not moving and not carstate.leftBlinker and str(self.k9Prompt).startswith("slow:") and
                    (ret is None or ret.get('phase') == 'going'))
      quiet = bool((info in (1, 2, 3, 4) and 0.0 < dist < 3000.0) or (self._k9_prompt_frames > 0 and not asking) or self.k9_merge.state or
                   (ret is not None and ret.get('phase') in ('going', 'passing', 'returning') and not asking))
      tunnel = bool(getattr(carrotMan, "k9Tunnel", False))
      lamps = bool(carstate.leftBlinker or carstate.rightBlinker)

      def safe(side, bsd, left):
        return bool(self.lane_change_state == LaneChangeState.off and not tunnel and not lamps and not carstate.steeringPressed and
                    abs(carstate.steeringAngleDeg) < 15.0 and not getattr(carstate, 'cruiseCancelState', False) and
                    int(side.lane_line_info_raw) == 0 and side.lane_exist_count.counter >= int(1.0 / DT_MDL) and
                    side.lane_available and side.lane_change_available and not bsd and side.bsd_hold_counter == 0 and
                    not side.side_object_detected and target_front_clear(radarState, left=left) and
                    target_gap_clear(radarState, modeldata, carstate.vEgo, left) and (not left or self._k9_onc_t <= 0.0) and
                    (self.k9AutoBlinker <= 0 or self._k9_bl_pre_block <= 0.0))

      own = [int(o.radarTrackId) for o in radarState.leadsCenter] + \
            [int(o.radarTrackId) for o in (radarState.leadOne, radarState.leadTwo) if o.status]
      objs = [(int(o.radarTrackId), float(o.dRel), float(o.vLead), float(o.yRel)) for o in (*radarState.leadsRight, *radarState.leadsRight2)
              if -7.5 < float(o.yRel) < -2.0]
      right_y = float(lines[2].y[0])
      go = my.update(DT_MDL, bool(highway and lateral_active), float(carstate.vEgo),
                     (float(carrotMan.xPosLat), float(carrotMan.xPosLon), float(carrotMan.xPosAngle)), lc,
                     float(probs[3]), float(lines[3].y[0]) - right_y, float(modeldata.roadEdges[1].y[0]) - right_y, float(modeldata.roadEdgeStds[1]),
                     objs, own, quiet, safe(self.left, bool(carstate.leftBlindspot), True), safe(self.right, bool(carstate.rightBlindspot), False),
                     lc == "left" and (self.lane_change_state == LaneChangeState.laneChangeFinishing or self.crossing.since >= 0.0),
                     min(abs(float(lines[1].y[0])), abs(right_y)) if min(float(probs[1]), float(probs[2])) >= 0.5 else 1.7)
      if my.dirty:
        my.dirty = False
        self.params.put_nonblocking("K9MergeYieldData", my.dumps())
      if self.k9MergeYieldMode < 2:
        if go:
          my.reset()             # 기록만: 옮긴 셈 치지 않음
          self.k9AvoidLog, self._k9_log_frames = f"K9MY:WOULD:{go}", int(2.0 / DT_MDL)
        return None
      if my.wants and self.k9AutoBlinker > 0:
        self._k9_bl_pre, self._k9_bl_pre_hold = (BLINKER_LEFT if my.wants == 'L' else BLINKER_RIGHT), int(0.5 / DT_MDL)
      return go
    except Exception as e:
      if self.k9_yield is not None:
        self.k9_yield.reset()
      self.k9AvoidLog, self._k9_log_frames = f"K9MY:ERR:{type(e).__name__}", int(2.0 / DT_MDL)
      return None

  def _k9_cam_update(self, carstate, carrotMan, modeldata, lateral_active):
    """K9(12-24 진욱님) 카메라가 내 차로 양쪽 선을 모두 못 믿는 상태가 2초 이어지면 알림(차로 변경·회전·분기 앞은 빼고)."""
    try:
      near = int(carrotMan.xTurnInfo) in (1, 2, 3, 4) and -50.0 < float(carrotMan.xDistToTurn) < 300.0
      # K9(12-25, 로그 00000204 1561초·00000207 3614초): 손으로 차로를 옮길 때도 차선 믿음이 2초쯤 0.1 아래로 떨어져 흐림으로 착각하고 속도를 줄임.
      # 진욱님이 핸들을 쥐고 미는 동안과 그 뒤 1.5초는 흐림으로 보지 않음
      self._k9_cam_hand = 1.5 if carstate.steeringPressed else max(0.0, self._k9_cam_hand - DT_MDL)
      use = bool(self.k9CamPoorMode > 0 and lateral_active and self.lane_change_state == LaneChangeState.off and not near and
                 (self._k9_cam_hand <= 0.0 or self.k9_cam.low))   # 교차검증: 이미 흐림으로 줄이는 중이면 알림대로 핸들을 잡아도 그대로 이어 감
      probs = modeldata.laneLineProbs
      self.k9_cam.update(DT_MDL, use, float(carstate.vEgo), max(float(probs[1]), float(probs[2])))
    except Exception as e:
      self.k9_cam.update(DT_MDL, False, 0.0, 1.0)
      self.k9AvoidLog, self._k9_log_frames = f"K9CAM:ERR:{type(e).__name__}", int(2.0 / DT_MDL)

  def _k9_cam_prompt_side(self, lateral_active):
    """옆 카메라용: 차로를 옮기겠다는 알림이 떠 있는 쪽."""
    p = str(self.k9Prompt or "") if lateral_active and self._k9_prompt_frames > 0 else ""
    return BLINKER_LEFT if p.endswith("laneLeft") else BLINKER_RIGHT if p.endswith("laneRight") else BLINKER_NONE

  def _k9_blinker_side(self, carstate, carrotMan, lateral_active, route_ok=True):
    """K9(12-22 진욱님): 차가 켤 깜빡이 쪽. 차로를 실제로 옮기는 동안(추월·복귀·나들목·시내), 그리고 경로의 좌·우회전과 분기.
    - 회전: 40m(또는 4초 거리) 앞부터, 돌기 시작했으면 핸들이 25도 안으로 풀릴 때까지(내비가 먼저 다음 안내로 넘어가도 유지)
    - 분기: 110m(또는 4초 거리) 앞부터 분기점까지
    - 핸들 보조가 꺼져 있거나 운전자가 반대쪽 깜빡이·비상등을 켜면 켜지 않음"""
    try:
      v = float(carstate.vEgo)
      if (self.k9AutoBlinker <= 0 and getattr(self, "k9SideCam", 0) <= 0) or not (lateral_active or bool(getattr(carstate, "latEnabled", False))):
        self._k9_bl_turn, self._k9_bl_turned, self._k9_bl_hold = BLINKER_NONE, False, 0.0
        return BLINKER_NONE
      lamps = int(bool(carstate.leftBlinker)) | (int(bool(carstate.rightBlinker)) << 1)
      if self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing):
        side = {LaneChangeDirection.left: BLINKER_LEFT, LaneChangeDirection.right: BLINKER_RIGHT}.get(self.lane_change_direction, BLINKER_NONE)
        return side if lamps in (BLINKER_NONE, side) else BLINKER_NONE
      # 교차검증(12-22): 경로 안내가 끊겼거나(멈춘 값), 진욱님이 반대 깜빡이로 경로 지시를 물린 뒤에는 새로 켜지 않음
      live = bool(route_ok) and getattr(self, "atc_active", 1) == 1 and not getattr(self, "blinker_ignore", False)
      kind, dist = (str(carrotMan.atcType), float(carrotMan.xDistToTurn)) if live else ("", 0.0)
      here = BLINKER_LEFT if kind.endswith(" left") else BLINKER_RIGHT if kind.endswith(" right") else BLINKER_NONE
      turn = kind in ("turn left", "turn right", "atc left", "atc right") and -30.0 < dist <= max(40.0, v * 4.0)
      fork = kind in ("fork left", "fork right") and 0.0 < dist <= max(110.0, v * 4.0)
      # 새로 켜는 것은 회전 지점 앞에서만(지나친 뒤 핸들이 풀려 끈 것을 다시 켜지 않음)
      if turn and dist > 0 and here != self._k9_bl_turn and not self._k9_bl_turned:
        self._k9_bl_turn, self._k9_bl_hold = here, 0.0
      if self._k9_bl_turn != BLINKER_NONE:
        angle = float(carstate.steeringAngleDeg) * (1.0 if self._k9_bl_turn == BLINKER_LEFT else -1.0)
        self._k9_bl_turned = self._k9_bl_turned or angle > 45.0
        same = turn and here == self._k9_bl_turn
        # 회전 지점을 지났는데 돌지 않은 채 안내만 남아 있는 시간도 셈(그냥 직진해 버린 경우 끝없이 켜 두지 않음)
        self._k9_bl_hold = 0.0 if same and (dist > 0 or self._k9_bl_turned) else self._k9_bl_hold + DT_MDL
        # 아직 돌기 전이면 안내가 0.5초 넘게 끊겨야 끔(거리 값이 한 번 튀는 것으로 깜빡이지 않게)
        done = angle < 25.0 if self._k9_bl_turned and not (same and dist > 0) else self._k9_bl_hold > (8.0 if same else 0.5)
        if done or self._k9_bl_hold > 15.0:
          self._k9_bl_turn, self._k9_bl_turned = BLINKER_NONE, False
      side = getattr(self, "_k9_bl_pre", BLINKER_NONE) or self._k9_bl_turn or (here if fork else BLINKER_NONE)
      if side == BLINKER_NONE and self.k9_merge.lamp:
        side = BLINKER_LEFT     # K9 합류: 본선 차로가 열리면 왼쪽
      return side if lamps in (BLINKER_NONE, side) else BLINKER_NONE
    except Exception:
      return BLINKER_NONE

  def _k9_overtake_road(self, carstate, carrotMan):
    """자동 추월·회피를 해도 되는 도로인지(12-22 진욱님: 제한속도 80까지).
    - 제한속도 100 이상: 원래대로 허용
    - 80~99: 티맵 도로 종류가 고속도로·도시고속도로(0·1)일 때, 티맵 정보가 없으면 차 내비가 자동차전용도로라고 할 때만.
      신호등·노란 점선 중앙선이 있는 국도에서는 왼쪽이 마주 오는 차로일 수 있어 하지 않음(교차검증: 레이더만으로는 구분 못 함)"""
    try:
      limit = int(getattr(carrotMan, "nRoadLimitSpeed", 0))
      if limit >= 100:
        return True
      if limit < 80 or self._k9_onc_t > 0.0 or self._k9_onc_latch:
        return False
      lane = getattr(self, "k9_navi_lane", None)
      # 교차검증(12-22): 10초 안에 받은 도로 종류만 믿음(고속도로를 벗어난 뒤 옛 값이 남는 것 방지)
      if lane is not None and bool(lane.meta.present) and bool(lane.roadCategoryValid):
        age = time.monotonic() - int(lane.meta.receivedMonoTimeNanos) / 1e9
        if int(lane.meta.receivedMonoTimeNanos) > 0 and 0.0 <= age <= 10.0:
          return int(lane.roadCategory) in (0, 1)
        return False
      return bool(getattr(carstate, "canValid", False) and getattr(carstate, "vehicleNaviControlledAccessRoad", False))
    except Exception:
      return False

  def _k9_avoid_auto(self, carstate, carrotMan, radarState, lateral_active):
    """K9 앞차 회피 모드 3: '정지 차량, 왼쪽/오른쪽으로' 알림이 1초 이어지고 그쪽 차로가 계속 안전하면 차선변경을 요청한다.
    고속도로(티맵 제한속도 100 이상)에서만. 일반도로는 왼쪽이 반대 방향 차로일 수 있고 K9는 차선 색을 구분하지 못해 알림만 한다."""
    self._k9_bl_pre_hold = max(0, self._k9_bl_pre_hold - 1)
    if self._k9_bl_pre_hold == 0:
      self._k9_bl_pre = BLINKER_NONE
    # 깜빡이만 켜 놓고 옮기지 못하는 일이 없게: 미리 켜기는 이어서 6초까지, 넘으면 30초 동안 미리 켜지 않음(로그 재생에서 28초 사례)
    self._k9_bl_pre_block = max(0.0, self._k9_bl_pre_block - DT_MDL)
    moving = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    self._k9_bl_pre_t = self._k9_bl_pre_t + DT_MDL if self._k9_bl_pre != BLINKER_NONE and not moving else 0.0
    if self._k9_bl_pre_t > 6.0:
      self._k9_bl_pre_block, self._k9_bl_pre_t = 30.0, 0.0
      self._k9_bl_pre, self._k9_bl_pre_hold = BLINKER_NONE, 0
    try:
      p = self.k9Prompt if self._k9_prompt_frames > 0 else ""
      self._k9_ret_ask_t = self._k9_ret_ask_t + DT_MDL if p.startswith(("return:", "cancel:")) and lateral_active else 0.0
      # K9(12-19): 모드 4는 느린 앞차 추월(slow:), 추월 뒤 복귀(return:), 추월 취소(cancel:)도 같은 안전 확인 뒤 스스로 실행
      kinds = ("stopped:",) if self.k9LeadAvoidMode < 4 else ("stopped:", "slow:", "return:", "cancel:")
      if self.k9ExitOnly:              # K9(12-26 진욱님): 멈춘 차 앞에서 스스로 옮기지 않음(알림은 뜨고, 깜빡이를 켜면 옮김)
        kinds = tuple(k for k in kinds if k != "stopped:")
      left = p.endswith("laneLeft")
      # K9(12-22): 깜빡이만으로 옮기던 기능을 없앴으므로, 알림이 뜬 쪽으로 켠 깜빡이는 '좋다'는 답으로 받음(5초 안 기다림, 안전 확인은 같음)
      same_lamp, other_lamp = (carstate.leftBlinker, carstate.rightBlinker) if left else (carstate.rightBlinker, carstate.leftBlinker)
      # 교차검증: 차가 미리 켠 깜빡이가 혹시 운전자 깜빡이로 보여도 '좋다'는 답으로 세지 않음
      confirm = bool(self.k9BlinkerNoChange > 0 and same_lamp and not other_lamp and self._k9_bl_pre == BLINKER_NONE)
      idle = self.lane_change_state == LaneChangeState.off or (confirm and self.lane_change_state == LaneChangeState.preLaneChange)
      if self.k9LeadAvoidMode < 3 or not p.startswith(kinds) or not lateral_active or not idle:
        self._k9_avoid_wait = 0
        return None
      side = self.left if left else self.right
      if bool(getattr(carrotMan, "k9Tunnel", False)) and p.startswith(("slow:", "return:", "cancel:")):   # K9(12-23): 터널 안에서는 추월·복귀 안 함
        self._k9_avoid_wait = 0
        self._k9_bl_pre, self._k9_bl_pre_hold = BLINKER_NONE, 0
        return None
      # K9(12-25 진욱님 "고속도로에서는 무조건 깜빡이 켜면 추월", 로그 00000207 4018·4046초: 출구 4.5km 전 깜빡이 추월이 두 번 막힘):
      # 진욱님이 직접 왼쪽 깜빡이를 켰으면 출구 차로 지키기보다 깜빡이가 먼저. 출구 2km 안은 판단기가 따로 막음
      k9_own_lamp = bool(self.k9OvertakeLever > 0 and left and carstate.leftBlinker and not carstate.rightBlinker)
      if p.startswith("slow:") and not k9_own_lamp and self._k9_exit_keep(carrotMan, left):   # K9(12-21): 출구 차로 지키기
        self._k9_avoid_wait = 0
        self._k9_prompt_frames = 0
        self.k9AvoidLog = "K9AV:KEEP"
        self._k9_log_frames = int(3.0 / DT_MDL)
        return None
      # K9(12-21 진욱님 "추정이라도 막음"): 옮길 차로가 티맵 버스전용차로 추정 표시면 추월·회피 안 함(알림도 끔)
      if self.k9OvertakeBusBlock > 0 and p.startswith(("slow:", "stopped:")) and \
         k9_navi_side_bus(getattr(self, "k9_navi_lane", None), left):
        self._k9_avoid_wait = 0
        self._k9_prompt_frames = 0
        self.k9AvoidLog = "K9AV:BUS"
        self._k9_log_frames = int(3.0 / DT_MDL)
        return None
      # K9(12-22 진욱님): 제한속도 80 도로까지(80~99는 고속도로·자동차전용도로만)
      # 추월 뒤 오른쪽으로 돌아오는 것은 도로 종류와 상관없이 허용(도중에 도로 정보가 끊겨도 추월 차로에 남지 않게)
      highway = self._k9_overtake_road(carstate, carrotMan) or (self._k9_over_road and p.startswith("slow:")) or (p.startswith(("return:", "cancel:")) and not left)
      bsd = bool((carstate.leftBlindspot if left else carstate.rightBlindspot) or self.k9_passed_block[0 if left else 1])
      if p.startswith(("return:", "cancel:")) and not left:   # K9(12-25): 스스로 2차로로 돌아갈 때는 더 엄한 간격, 앞차 확인
        bsd = bsd or self.k9_ret_rear or (p.startswith("return:") and self.k9_ret_stay and not self._k9_exit_right)
      k9_radar = without_fixed(radarState, carstate.vEgo)   # K9(12-25): 옆을 스치는 가드레일을 옆 차로 보지 않음
      solid = bool(left and k9_own_lamp and p.startswith("slow:") and self._k9_left_solid_ok)    # 직접 켠 왼쪽 깜빡이: 흰 실선도 넘음
      ok = (highway and (int(side.lane_line_info_raw) == 0 or solid) and side.lane_exist_count.counter >= int(1.0 / DT_MDL) and
            side.lane_available and (side.lane_change_available or solid) and not (left and self.k9_left_mark.yellow) and not bsd and side.bsd_hold_counter == 0 and
            not side.side_object_detected and target_front_clear(k9_radar, left=left) and
            # K9(12-22): 추월·복귀·취소는 옮길 차로 앞 간격을 더 엄하게(25m·1.2초, 도달 5초, 뒤 25m). 정지 차량 회피는 급하므로 원래 기준
            (p.startswith("stopped:") or target_gap_clear(k9_radar, getattr(self, "_k9_model", None), carstate.vEgo, left)) and
            not carstate.steeringPressed and not other_lamp and (confirm or not same_lamp) and
            not getattr(carstate, 'cruiseCancelState', False))
      self._k9_avoid_wait = self._k9_avoid_wait + 1 if ok else 0
      # K9(12-19 진욱님): 느린 앞차 추월은 먼저 알림 → 진욱님이 깜빡이를 켜면 그대로 추월(기존 경로),
      # 5초 넘게 반응이 없으면 그때 안전하면 스스로 추월. 복귀·취소·정지차 회피는 1초 확인 뒤 바로
      prompt_age = int(8.0 / DT_MDL) - self._k9_prompt_frames
      # K9(12-25 진욱님 "추월 문구 뜨면 내가 확인하고 깜빡이 넣는 것이니 바로 차선 바꿔"): 직접 켠 깜빡이는 0.5초만 확인(전 1초)
      need = 0.5 if (confirm and p.startswith("slow:")) else 1.0
      # K9(12-25 진욱님 "자동복귀도 깜박이넣어야들어가게"): 추월 뒤 복귀·추월 취소도 오른쪽 깜빡이를 켜야만 옮김. 알림은 그대로 뜸
      # K9(12-27 진욱님 "복귀 5초 전에 깜빡이 켜고 복귀하세요 문구, 반응 없으면 5초 뒤 오른쪽 차로 보고 자동복귀"): 위 규칙을 바꿈.
      # 깜빡이를 켜면 바로, 안 켜면 안내 5초 뒤 안전 확인이 1초 이어질 때 스스로. 옆이 안 비면 12초까지 기다렸다가 10초 쉬고 다시 안내
      if self.k9OvertakeLever > 0 and not left and p.startswith(("return:", "cancel:")):
        if self._k9_ret_latch:
          self._k9_avoid_wait = 0
          return None
        if not confirm:
          if (carstate.vEgo < K9_RET_AUTO_MIN_V or getattr(carstate, "brakePressed", False) or not self._k9_ret_auto_ok or
              (self.k9_ret_stay and not self._k9_exit_right)):
            self._k9_avoid_wait = 0
          if K9_RET_AUTO_S - 1.0 < self._k9_ret_ask_t < K9_RET_ASK_MAX_S:
            self._k9_prompt_frames = max(self._k9_prompt_frames, int(1.0 / DT_MDL))
            self.k9_lead_avoid.pending_t = min(self.k9_lead_avoid.pending_t, 5.0)
          if self._k9_ret_ask_t < K9_RET_AUTO_S:
            return None
      if self.k9AutoBlinker > 0:
        # K9(12-22 진욱님 "일단 켜고 상황을 보고 추월", "2초"): 안전해 보이는 동안 깜빡이를 먼저 켜고, 추월·복귀는 2초(정지 차량 회피·
        # 추월 취소는 1초) 계속 안전하면 옮김. 중간에 안전하지 않게 되면 깜빡이를 끄고 처음부터. 알림만 띄우고 5초 기다리던 것을 대신함
        signal = p.startswith(("slow:", "return:")) and not confirm
        need = 2.0 if signal else 1.0
        if ok and self._k9_bl_pre_block <= 0.0:
          self._k9_bl_pre, self._k9_bl_pre_hold = (BLINKER_LEFT if left else BLINKER_RIGHT), int(0.5 / DT_MDL)
        elif signal:
          self._k9_avoid_wait = 0     # 깜빡이를 못 켜는 동안(막 6초를 다 쓴 뒤 등)에는 깜빡이 없이 추월·복귀하지 않음
      elif p.startswith("slow:") and not confirm and (self.k9OvertakeLever > 0 or prompt_age < int(5.0 / DT_MDL)):
        self._k9_avoid_wait = 0 if self.k9OvertakeLever > 0 else self._k9_avoid_wait   # 깜빡이를 켠 뒤부터 1초를 셈
        return None
      # 교차검증(12-25, 로그 00000204 764초): 한 번 툭 친 깜빡이는 5초에 꺼지는데 신호는 0.5초 더 켜진 것으로 보임 → 꺼질 무렵에는 새로 시작하지
      # 않음(깜빡이 없이 옮기지 않게). 레버를 계속 켜 두면 5.5초 뒤부터 다시 됨
      if left and confirm and p.startswith("slow:") and 4.2 < self._k9_lamp_t < 5.5:
        return None
      if not left and confirm and p.startswith(("return:", "cancel:")) and 4.2 < self._k9_lamp_tr < 5.5:   # 복귀도 같음(12-26 교차검증)
        return None
      if self._k9_avoid_wait >= int(need / DT_MDL):
        self._k9_avoid_wait = 0
        self._k9_prompt_frames = 0
        self.k9AvoidLog = f"K9AV:AUTO:{'laneLeft' if left else 'laneRight'}"
        self._k9_log_frames = int(3.0 / DT_MDL)
        return 'laneLeft' if left else 'laneRight'
    except Exception:
      self._k9_avoid_wait = 0
    return None

  def _k9_update_oncoming_left(self, radarState):
    """K9(12-22) 바로 왼쪽 차로가 마주 오는 차로인지 레이더로 기억(10초). 000001fd-8: 좌회전 차로에서 왼쪽 깜빡이를 켜자
    노란 중앙선 너머로 차선변경이 시작된 일(운전자가 막음) 방지. K9 카메라는 선 색을 모르고 가끔 실선을 점선으로 읽음.
    - 25m 안(커브 오차 적음), 옆 1.5~6.5m(한 차로 건너 반대 차로는 7m 넘음), 시속 10 넘게 마주 오는 물체가 3주기 이어지면 기억.
      그 물체가 8~60m에서부터 5주기 넘게 마주 왔어야 함(교차검증: 차 바로 옆에서 갑자기 생기는 레이더 헛것 거름)
    - 왼쪽 40m 안에 같은 방향 차가 0.5초 이어지거나 차선변경을 끝까지 마치면 지움(중간에 취소한 것은 안 지움)"""
    self._k9_onc_block = False
    self._k9_onc_t = max(0.0, self._k9_onc_t - DT_MDL)
    prev, self._k9_onc_prev_lc = self._k9_onc_prev_lc, self.lane_change_state
    try:
      ids, seen = {}, False
      for p in (self.k9_live_tracks.points if self.k9_live_tracks is not None else ()):
        d, y, away = float(p.dRel), float(p.yRel), float(p.vLead) < -10 / 3.6
        if not away or not 0.0 < d < 60.0:
          continue
        n = self._k9_onc_ids.get(p.trackId, 0) + (d > 8.0)
        ids[p.trackId] = n
        seen |= n >= 5 and d < 25.0 and 1.5 < y < 6.5
      self._k9_onc_ids = ids
      self._k9_onc_n = self._k9_onc_n + 1 if seen else 0
      same = not seen and side_traffic([o for o in radarState.leadsLeft if abs(float(o.dRel)) < 40.0], True)
      self._k9_onc_same_n = self._k9_onc_same_n + 1 if same else 0
      if (self._k9_onc_same_n >= int(0.5 / DT_MDL) or
          (prev == LaneChangeState.laneChangeFinishing and self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange))):
        self._k9_onc_n, self._k9_onc_t, self._k9_onc_latch = 0, 0.0, False
      elif self._k9_onc_n >= 3:
        self._k9_onc_t = 10.0
    except Exception:
      self._k9_onc_n, self._k9_onc_ids, self._k9_onc_same_n = 0, {}, 0

  def _k9_noo_alert(self):
    """NOO 알림을 띄울지. 요청만 하고 막혔거나 이미 취소됐으면 띄우지 않음: 알림과 같은 쪽으로 실제로 옮기는 중일 때만."""
    return bool(self.k9NooMode >= 2 and self.k9_noo.notice and
                self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing) and
                self.lane_change_direction == (LaneChangeDirection.left if self.k9_noo.side == 'L' else LaneChangeDirection.right))

  def _k9_noo_observe(self, carstate, carrotMan, radarState, lateral_active, earlier_exit):
    """K9 NOO. 모드 1은 기록만, 모드 2는 시작 순간에 'laneLeft'/'laneRight'를 돌려준다. 분기 안내가 없으면 바로 끝난다."""
    noo = self.k9_noo
    if self.k9NooMode <= 0:
      noo.log = ""
      noo.hand_notice_t = 0.0
      self._k9_noo_edge_t = 0.0
      noo.notice = False
      return None
    try:
      atc_type = str(getattr(carrotMan, "atcType", ""))
      if "fork" not in atc_type and "atc" not in atc_type:
        self._k9_noo_hand_t = 0.0
        self._k9_noo_edge_t = 0.0
        noo.hand_notice_t = 0.0
        noo.log = ""
        noo.ok_t = 0.0
        noo.notice = False
        return None
      left = "left" in atc_type
      side = self.left if left else self.right
      dist = float(getattr(carrotMan, "xDistToTurn", 0) or 0)
      if left and "fork" in atc_type:   # K9(12-25 진욱님): 왼쪽 분기는 깜빡이를 켰을 때만(스스로 옮기기·예고·틈 만들기 안 함)
        self._k9_noo_moves(carrotMan, carstate, left, dist, atc_type)
        cool = noo.cool_t
        noo.__init__()
        noo.cool_t = max(0.0, cool - DT_MDL)
        noo.log = f"K9NOO:L:{int(dist)}:LAMP"
        self._k9_noo_hand_t = self._k9_noo_edge_t = 0.0
        return None
      traffic = side_traffic(radarState.leadsLeft if left else radarState.leadsRight, left)
      edge_wide = min(float(side.dist_to_edge), float(side.dist_to_edge_far)) > K9_NOO_BEYOND_EDGE_M
      lc_now = self.lane_change_state != LaneChangeState.off
      # 교차검증 3차: 쪽이 바뀌거나 차로를 옮기는 중이면 처음부터 다시 1초(옛 차로·다른 쪽 기록을 쓰지 않음)
      same = getattr(self, "_k9_noo_edge_side", None) == left
      self._k9_noo_edge_side = left
      self._k9_noo_edge_t = (getattr(self, "_k9_noo_edge_t", 0.0) + DT_MDL) if (edge_wide and same and not lc_now) else 0.0
      # 레이더 옆 목록(leadsLeft/Right)은 바로 옆 차로 차만 담김(로그: 경로 기준 5m 넘는 차 없음) → 도로 끝 폭만 증거로 씀
      beyond = self._k9_noo_edge_t >= K9_NOO_BEYOND_EDGE_S
      learned_here = self._k9_noo_moves(carrotMan, carstate, left, dist, atc_type)
      # K9(12-20): 도로 제한속도 조건 없앰(자동차전용도로·시내 분기 포함), 시속 30 이상이면 판단. 막힐 때 진출 놓침 방지
      highway = carstate.vEgo > 30 / 3.6
      if dist > K9_NOO_FAR_DIST_M and int(getattr(carrotMan, "nRoadLimitSpeed", 0) or 0) < 80:
        highway = False   # 교차검증(12-21): 2km 밖은 제한속도 80 이상 도로에서만(시내 오른쪽 끝 차로=우회전·버스 차로 방지)
      if bool(getattr(carrotMan, "k9Tunnel", False)) and dist > 600.0:
        highway = False   # K9(12-23): 터널 안에서는 미리 옮기지 않음. 분기 600m 안이면 놓치지 않게 원래대로
      bsd = bool(carstate.leftBlindspot if left else carstate.rightBlindspot)
      # 차선변경 대기 중(preLaneChange)에도 확인 시간을 세지 않음: 대기가 풀린 뒤 1초를 처음부터(교차검증 12-22)
      running = self.lane_change_state != LaneChangeState.off
      # K9(12-21 진욱님): 핸들 힘을 방향으로 나눔. 분기 쪽으로 미는 힘(직선, 1초 이상)=옮겨도 된다는 뜻 → 바로 시작,
      # 반대쪽 힘·깜빡이·크게 꺾음(15도 넘게) = 멈춤. openpilot 규약: steeringTorque 양수 = 왼쪽
      # K9(12-22 진욱님 "오토크루즈 해제해도 noo 자동하게"): 오토크루즈 취소 여부는 보지 않음(켜졌을 때와 똑같이 작동)
      lamp = bool(carstate.leftBlinker or carstate.rightBlinker)
      if self.k9BlinkerNoChange > 0 and lamp:   # 분기와 같은 쪽 깜빡이는 막지 않음(반대쪽·비상등만 멈춤)
        lamp = bool(carstate.rightBlinker if left else carstate.leftBlinker)
      other = abs(carstate.steeringAngleDeg) > 15.0 or lamp
      toward = bool(carstate.steeringPressed and not other and abs(carstate.steeringAngleDeg) < K9_NOO_HAND_MAX_ANGLE and
                    ((left and carstate.steeringTorque > 0) or (not left and carstate.steeringTorque < 0)))
      # K9(12-25): 반대쪽 차가 바짝 붙어 지나간 지 4초 안이면 피하려고 민 힘 → 옮기라는 뜻으로 보지 않음(깜빡이는 그대로)
      self._k9_v = float(carstate.vEgo)
      try:
        beside = car_beside(radarState.leadsRight if left else radarState.leadsLeft)
      except Exception:
        beside = False
      self._k9_push_car_t = K9_PUSH_CAR_S if beside else max(0.0, getattr(self, "_k9_push_car_t", 0.0) - DT_MDL)
      toward = toward and self._k9_push_car_t <= 0
      # 교차검증: 한 번 손 힘으로 시작했으면 손을 뗐다가 다시 밀어야 다음 차로(계속 밀고 있다고 연달아 옮기지 않음)
      self._k9_noo_free_t = (getattr(self, "_k9_noo_free_t", 0.0) + DT_MDL) if not carstate.steeringPressed else 0.0
      if self._k9_noo_free_t >= K9_NOO_HAND_REARM_S:
        self._k9_noo_hand_armed = True
      armed = getattr(self, "_k9_noo_hand_armed", True)
      self._k9_noo_hand_t = (getattr(self, "_k9_noo_hand_t", 0.0) + DT_MDL) if (toward and armed) else 0.0
      # 교차검증 2차: 손 힘으로 시작한 뒤 계속 밀고 있으면 '손 있음'으로 멈춤(손을 0.4초 떼야 다시 판단)
      hand_block = bool(other or (carstate.steeringPressed and not toward) or (carstate.steeringPressed and not armed))
      # 알림이 떠 있을 때 반대로 밀면 10초 동안 다시 시작하지 않음(교차검증 12-22). 이동 자체는 0.2초 넘게 밀어야 멈추므로 알림은 여기서 끄지 않음
      if noo.notice and carstate.steeringPressed and ((left and carstate.steeringTorque < 0) or (not left and carstate.steeringTorque > 0)):
        noo.cool_t = max(noo.cool_t, 10.0)
      # 교차검증(12-22): 진욱님이 분기 반대쪽으로 차로를 옮기는 중이면, 끝난 뒤 10초는 되돌아가려 하지 않음
      if self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing) and \
         self.lane_change_direction == (LaneChangeDirection.right if left else LaneChangeDirection.left):
        noo.cool_t = max(noo.cool_t, 10.0)
      # 교차검증(12-22): 왼쪽이 마주 오는 차로면 요청해도 어차피 막히므로 시작하지 않음(헛알림·10초 쉼 방지). 왼쪽으로 밀면 그대로
      oncoming = left and self._k9_onc_t > 0 and not toward
      noo.notice_s = 1.0 if self.k9AutoBlinker > 0 else 0.0
      self._k9_learned_here = float(learned_here or 0.0)
      hold = self._k9_lane_hold(left, dist) if self.k9NooNavi > 0 and "fork" in atc_type else ""
      if hold == "NEW" and (self._k9_noo_hand_t >= K9_NOO_HAND_TOWARD_S or bool(carstate.rightBlinker and not carstate.leftBlinker)):
        hold = ""   # 교차검증: 막 열린 차로라도 진욱님이 그쪽으로 밀거나 오른쪽 깜빡이를 켜면 옮김
      noo.update(DT_MDL, atc_type, dist, highway, bool(lateral_active), running,
                 bool(earlier_exit), self._is_last_lane(side), int(side.lane_line_info_raw), int(side.lane_exist_count.counter),
                 bool(side.lane_available and side.lane_change_available), bsd, int(side.bsd_hold_counter),
                 bool(side.side_object_detected or oncoming), bool(target_front_clear(radarState, left=left)),
                 hand_block, hand_toward=self._k9_noo_hand_t >= K9_NOO_HAND_TOWARD_S,
                 traffic=traffic, learned_here=learned_here, beyond=beyond,
                 navi=navi_exit_state(getattr(self, "k9_navi_trusted", None), left, dist) if self.k9NooNavi > 0 else "",
                 hold=hold)
      # K9(12-23) 틈 만들기(carrot_serv)용 표시. 마주 오는 차로는 '옆 차'와 구분하고, 차선변경 대기 중이면 왜 기다리는지 붙임
      if oncoming:
        for why in (":SIDE", ":BSD", ":FRONT"):
          noo.log = noo.log.replace(why, ":ONC", 1)
      elif (self.lane_change_state == LaneChangeState.preLaneChange and (":LC" in noo.log or ":COOL" in noo.log) and
            self.lane_change_direction == (LaneChangeDirection.left if left else LaneChangeDirection.right) and
            (int(side.lane_line_info_raw) == 0 or (atc_type == "atc right" and getattr(self, "k9CitySolidCross", 0) > 0 and
                                                   0 < int(getattr(carrotMan, "nRoadLimitSpeed", 0) or 0) <= 70 and
                                                   "버스" not in str(getattr(carrotMan, "szSdiDescr", "")) and
                                                   k9_navi_lane_verdict(getattr(self, "k9_navi_trusted", None), False) is not False)) and   # K9(12-24): 시내 오른쪽은 실선도
            bool(side.lane_available) and not self._is_last_lane(side)):
        busy = bsd or side.bsd_hold_counter > 0 or side.side_object_detected or not target_front_clear(radarState, left=left)
        noo.log += ":WAIT" if busy else ":RDY"
      if self.k9AutoBlinker > 0 and self.k9NooMode >= 2 and noo.ok_t > 0 and self._k9_bl_pre_block <= 0.0:
        # K9(12-22 진욱님): 미리 차로 옮기기도 깜빡이를 켜고 2초 본 뒤 옮김(조건이 깨지면 처음부터)
        self._k9_bl_pre, self._k9_bl_pre_hold = (BLINKER_LEFT if left else BLINKER_RIGHT), int(0.5 / DT_MDL)
      if noo.start and self._k9_noo_hand_t > 0:
        self._k9_noo_hand_armed = False
        self._k9_noo_hand_t = 0.0
      if self.k9NooMode >= 2 and noo.start and self.lane_change_state == LaneChangeState.off:
        return 'laneLeft' if left else 'laneRight'
    except Exception:
      self._k9_noo_hand_t = 0.0
      self._k9_noo_edge_t = 0.0
      noo.ok_t = 0.0
      noo.hand_notice_t = 0.0
      noo.log = ""
      noo.notice = False
    return None

  def _k9_noo_moves(self, carrotMan, carstate, left, dist, atc_type):
    """K9(12-20) 분기 쪽으로 차선변경을 끝까지 마친 곳을 GPS로 배우고, 지금 그 근처면 저장된 남은 거리를 돌려준다(아니면 0).
    배우기는 진욱님 손 차선변경·NOO·ATC 모두. 쓰임은 NOO의 '옆 차로 줄 못 봄' 대신 증거뿐. 실패해도 주행에 영향 없음."""
    try:
      if self._k9_mv is None:
        try:
          data = self.params.get("K9NooMoveData")
          data = data.decode() if isinstance(data, bytes) else (data or "")
        except Exception:
          data = ""
        self._k9_mv = NooMoves(data)
      mv = self._k9_mv
      side = 'L' if left else 'R'
      lat, lon = float(getattr(carrotMan, "xPosLat", 0.0)), float(getattr(carrotMan, "xPosLon", 0.0))
      hdg = float(getattr(carrotMan, "xPosAngle", 0.0))
      lc, prev = self.lane_change_state, self._k9_mv_prev_lc
      want = LaneChangeDirection.left if left else LaneChangeDirection.right
      if lc == LaneChangeState.laneChangeStarting and prev != LaneChangeState.laneChangeStarting:
        if self.lane_change_direction == want and carstate.vEgo > 30 / 3.6 and not atc_type.endswith(" canceled"):
          mv.note_start(lat, lon, hdg, side, dist)
      elif prev == LaneChangeState.laneChangeFinishing and lc in (LaneChangeState.off, LaneChangeState.preLaneChange):
        if mv.note_end(True):
          self.params.put_nonblocking("K9NooMoveData", mv.dumps())   # 새로 배웠을 때만 한 번 저장
      elif prev == LaneChangeState.laneChangeStarting and lc in (LaneChangeState.off, LaneChangeState.preLaneChange):
        mv.note_end(False)   # 시작했다가 취소됨: 배우지 않음
      self._k9_mv_prev_lc = lc
      return mv.here(lat, lon, hdg, side, dist)
    except Exception:
      return 0.0

  @staticmethod
  def _k9_exit_far_gap(modeldata, right):
    """앞쪽(약 50~75m)에서 내 차로 바깥 차선과 도로 끝 사이가 한 차로만큼(2.8m 이상) 넓게 보이는지. 자료가 이상하면 False."""
    try:
      edge = modeldata.roadEdges[1 if right else 0]
      line = modeldata.laneLines[2 if right else 1]
      prob = float(modeldata.laneLineProbs[2 if right else 1])
      std = float(modeldata.roadEdgeStds[1 if right else 0])
      if prob < 0.5 or std > 0.6 or len(edge.y) < 21 or len(line.y) < 21:
        return False
      sign = 1.0 if right else -1.0
      far = sorted(sign * (float(edge.y[i]) - float(line.y[i])) for i in (16, 18, 20))[1]
      return math.isfinite(far) and 2.8 <= far <= 6.0
    except Exception:
      return False

  def _k9_exit_memory(self, carrotMan, side, dist):
    """K9 나들목 기억(기록 전용). 진출 차로가 열려 실제로 들어간 지점을 GPS로 저장하고, 다음 통과 때 로그에 표시한다.
    차선변경 판단에는 영향을 주지 않는다. 분기 안내(fork left/right)가 없으면 바로 끝난다(부하 없음)."""
    fork_side = 'R' if self.atc_type == "fork right" else 'L' if self.atc_type == "fork left" else None
    lc = self.lane_change_state
    if self.k9ExitMemMode <= 0 or fork_side is None or not (60.0 < dist < 1500.0):
      if self.k9_exit_mem is not None and lc == LaneChangeState.off:
        self.k9_exit_mem.reset_pass()
      self._k9_mem_edge.clear()
      self._k9_mem_prev_lc = lc
      return False
    if (fork_side == 'R') != (side.name == "right"):
      return False
    if self.k9_exit_mem is None:
      try:
        data = self.params.get("K9ExitMemData")
        data = data.decode() if isinstance(data, bytes) else (data or "")
      except Exception:
        data = ""
      self.k9_exit_mem = ExitMemory(data)
    mem = self.k9_exit_mem
    want = LaneChangeDirection.right if fork_side == 'R' else LaneChangeDirection.left
    edge = float(side.dist_to_edge)
    if not math.isfinite(edge):
      return False
    self._k9_mem_edge.append(edge)
    # 최근 5초 중 가장 좁았던 때보다 0.8m 이상 넓어지고 3m 이상 (2초 이상 쌓인 뒤에만 판단)
    widened = len(self._k9_mem_edge) >= int(2.0 / DT_MDL) and edge >= 3.0 and edge - min(self._k9_mem_edge) >= 0.8
    lat, lon = float(getattr(carrotMan, "xPosLat", 0.0)), float(getattr(carrotMan, "xPosLon", 0.0))
    hdg = float(getattr(carrotMan, "xPosAngle", 0.0))
    # 배우기: 열린 지점 후보 → 그쪽 차선변경 시작 → 완료되면 저장
    if widened:
      mem.note_open(lat, lon, hdg, fork_side, dist)
    if lc == LaneChangeState.laneChangeStarting and self.lane_change_direction == want:
      mem.note_started(fork_side)
    if self._k9_mem_prev_lc == LaneChangeState.laneChangeFinishing and lc in (LaneChangeState.off, LaneChangeState.preLaneChange):
      if mem.note_done():
        self._k9_mem_log_frames = int(3.0 / DT_MDL)
        try:
          self.params.put_nonblocking("K9ExitMemData", mem.dumps())   # 새로 배웠을 때만 한 번 저장
          mem.dirty = False
        except Exception:
          pass
    self._k9_mem_prev_lc = lc
    hit = mem.hit(lat, lon, hdg, fork_side, dist)
    if hit:
      self._k9_mem_log_frames = max(self._k9_mem_log_frames, 2)
    return False

  def _k9_city_lane_prep(self, carrotMan, v_ego):
    """K9CityLanePrep(0 끔, 1 켬): 시내(제한 70 이하, 시속 70 미만) 직진 경로에서 티맵 차로 안내상 지금 차로가
    경로에 안 맞으면(회전 전용 차로 등) 'atc left/right' 지시를 만들어 기존 ATC 차로 옮기기 경로로 보냄.
    안내가 3초 넘게 같고, 안내 지점이 50m~K9AtcTurnStartDist(없으면 700m)일 때만. 실선·후측방·옆 차 확인은 기존 그대로."""
    try:
      if getattr(self, "k9CityLanePrep", 0) <= 0:
        return self._k9_prep_reset()
      atc = str(getattr(carrotMan, "atcType", ""))
      if atc not in ('', 'none', 'none prepare', 'straight', 'straight prepare'):
        return self._k9_prep_reset()
      lim = int(getattr(carrotMan, "nRoadLimitSpeed", 0) or 0)
      if lim > 70 or v_ego >= 70 / 3.6:
        return self._k9_prep_reset()
      lane = getattr(self, "k9_navi_trusted", None)   # 카메라와 맞는 티맵 안내만
      side = k9_navi_lane_prep(lane)
      max_d = getattr(self, "k9AtcTurnStartDist", 0) or K9_PREP_MAX_DIST
      if side is None or not K9_PREP_MIN_DIST <= int(lane.distanceM) <= max_d:
        return self._k9_prep_reset()
      if side != self._k9_prep_side:
        self._k9_prep_side, self._k9_prep_t, self._k9_prep_done_lane = side, 0.0, None
      self._k9_prep_t += DT_MDL
      if self._k9_prep_t < K9_PREP_STABLE_S:
        return ""
      typ = "atc left" if side == 'L' else "atc right"
      # 한 차로 옮긴 뒤 아직 경로 차로가 아니면(차로 번호가 바뀌었으면) 한 번 더
      if self.atc_done_type == typ:
        cur = int(lane.currentLane)
        if self._k9_prep_done_lane is None:
          self._k9_prep_done_lane = cur
        elif cur != self._k9_prep_done_lane:
          self.atc_done_type = ""
          self._k9_prep_done_lane = None
      return typ
    except Exception:
      return self._k9_prep_reset()

  def _k9_prep_reset(self):
    self._k9_prep_side, self._k9_prep_t, self._k9_prep_done_lane = None, 0.0, None
    return ""

  def _k9_exit_solid_ok(self, carstate, carrotMan, radarState, modeldata, side, blinker_state, v_ego, own):
    """K9ExitEarly 3 (12-26 진욱님 "오른쪽 분기는 자동으로 들어가게 해, 깜빡이 안 넣어도", 로그 0000020d 2495·2897초):
    나가는 차로가 열렸는데도 차 카메라가 '안쪽 점선 + 바깥 실선' 두 줄을 실선(1)으로 읽어 스스로 못 들어감.
    분기 바로 앞에서 차로 하나 폭이 확실히 열렸을 때만 실선으로 읽혀도 들어가게 한다. 크루즈·가속페달은 보지 않는다.
    - 오른쪽 분기(fork right)를 차가 스스로 할 때만, 분기점 60~250m, 이 분기에서 아직 오른쪽으로 옮긴 적 없음, 선은 흰 실선(1·11)만
    - 열림(k9_exit_open)이고 도로 끝까지 3.1~5.5m가 0.2초 이어지며, 앞쪽 50~75m도 2.8~6m로 넓음(갓길·비상주차대와 구별)
    - 옆 물체·후측방·앞 간격 통과, 핸들을 왼쪽으로 밀고 있지 않음. 시작 직전 확인(남은 시간·분기 그림 등)은 원래대로 뒤에서 한다."""
    try:
      dist = float(getattr(carrotMan, "xDistToTurn", 0))
      if self.k9ExitEarly < 3 or self.atc_type != "fork right":
        self._k9_exit_solid_n = self._k9_exit_far_n = 0
        return False
      # 확실한 눈(차선 50% 이상·도로 끝 오차 0.6m 이하)으로 본 것은 3초 기억. 분기 코앞에서는 도로 끝이 갈라져 오차가 커지므로 폭만 다시 확인
      self._k9_exit_far_n = int(3.0 / DT_MDL) if self._k9_exit_far_gap(modeldata, True) else max(0, self._k9_exit_far_n - 1)
      edge, line = modeldata.roadEdges[1], modeldata.laneLines[2]
      far = sorted(float(edge.y[i]) - float(line.y[i]) for i in (16, 18, 20))[1]
      ok = (own and blinker_state == BLINKER_RIGHT and not self._k9_exit_used and side.lane_line_info_raw in (1, 11) and
            60.0 < dist < K9_EXIT_SOLID_MAX_M and (self.k9_exit_open or self._k9_exit_seen) and self._k9_exit_far_n > 0 and 2.8 <= far <= 6.0 and
            K9_EXIT_SOLID_EDGE_M <= float(side.dist_to_edge) <= K9_EXIT_SOLID_EDGE_MAX_M and
            v_ego > 30 / 3.6 and not side.side_object_detected and side.bsd_hold_counter == 0 and not carstate.rightBlindspot and
            not (carstate.steeringPressed and carstate.steeringTorque > 0) and bool(target_front_clear(radarState, left=False)) and
            not self._k9_exit_car(carstate, radarState))       # 멈추는 조건이면 시작도 하지 않음
      self._k9_exit_solid_n = self._k9_exit_solid_n + 1 if ok else 0
      return self._k9_exit_solid_n >= int(0.2 / DT_MDL)
    except Exception:
      self._k9_exit_solid_n = 0
      return False

  @staticmethod
  def _k9_exit_car(carstate, radarState):
    """분기로 옮기는 중(선 넘기 전) 멈출 이유: 후측방 경고, 또는 바로 옆에서 함께 달리는 차. 서 있는 가드레일은 보지 않음."""
    if carstate.rightBlindspot:
      return True
    try:
      v = float(carstate.vEgo)
      return any(-6.0 < float(o.dRel) < 15.0 and v + float(o.vRel) > 4.0 for o in radarState.leadsRight)
    except Exception:
      return True

  def _k9_city_solid_ok(self, carstate, carrotMan, radarState, side, target_left, v_ego):
    """K9CitySolidCross(0 끔, 1 켬): 시내에서 경로 따라 차로를 옮길 때 실선이어도 넘어가도 되는지.
    - 시내: 티맵 제한속도 70 이하(모르면 0도 포함)이고 시속 70 미만
    - 티맵이 버스전용차로를 안내 중이면 넘지 않음(K9 카메라는 선 색을 모름)
    - 옮길 쪽에 차로나 도로 폭이 있고, 옆 물체·후측방·앞 간격 확인 통과
    - 왼쪽: 중앙선일 수 있어 레이더 전체 물체에 마주 오는 차가 없고, 최근 6초 안에 왼쪽 차로를 같은 방향으로 달린 차가 있었거나
            전에 그곳에서 차로를 옮긴 기억(K9NooMoveData)이 있을 때만(티맵 안내만으로는 안 넘음)
    - 자동차전용도로·분기(fork)는 제외, 오른쪽은 옆 차로가 보이거나 티맵이 경로 차로라 할 때만
    - 티맵 차로 안내가 있으면: 옮길 차로가 경로 차로이고 버스차로 표시가 없을 때만 넘음(안내가 없으면 위 규칙만)
    실패하면 False(원래대로 실선에서 멈춤)."""
    try:
      left_now = side_traffic(radarState.leadsLeft, True)
      self._k9_city_left_traffic_t = 6.0 if left_now else max(0.0, self._k9_city_left_traffic_t - DT_MDL)
      if getattr(self, "k9CitySolidCross", 0) <= 0:
        return False
      lim = int(getattr(carrotMan, "nRoadLimitSpeed", 0) or 0)
      if lim > 70 or v_ego >= 70 / 3.6:
        return False
      if "버스" in str(getattr(carrotMan, "szSdiDescr", "")):
        return False
      # 교차검증(12-21): 자동차전용도로·분기(고어 실선)는 제외, 시내 좌·우회전 차로 옮기기만
      if DesireHelper._controlled_access_road(carstate) or str(getattr(self, "atc_type", "")).startswith("fork"):
        return False
      if not (side.lane_available or side.edge_available) or side.side_object_detected or side.bsd_hold_counter > 0:
        return False
      if bool(carstate.leftBlindspot if target_left else carstate.rightBlindspot):
        return False
      if not target_front_clear(radarState, left=target_left):
        return False
      navi = k9_navi_lane_verdict(getattr(self, "k9_navi_trusted", None), target_left)
      if navi is False:
        return False
      # 교차검증(12-21): 오른쪽은 도로 가장자리 폭만으로는 안 넘음(갓길·정차대) → 옆 차로가 보이거나 티맵이 경로 차로라 할 때만
      if not target_left and not side.lane_available and navi is not True:
        return False
      if target_left:
        lt = self.k9_live_tracks
        if lt is None:
          return False
        for p in lt.points:
          d, y, vg = float(p.dRel), float(p.yRel), float(p.vLead)
          if 0.0 < d < 160.0 and 0.5 < y < 9.0 and vg < -1.0:
            return False
        remembered = False
        if self._k9_mv is not None:
          lat, lon = float(getattr(carrotMan, "xPosLat", 0.0)), float(getattr(carrotMan, "xPosLon", 0.0))
          remembered = self._k9_mv.here(lat, lon, float(getattr(carrotMan, "xPosAngle", 0.0)), 'L',
                                        float(getattr(carrotMan, "xDistToTurn", 0) or 0)) > 0
        # 교차검증(12-21): 티맵 차로 번호는 가끔 틀려 중앙선 근거로 쓰지 않음(막는 데만 씀) → 같은 방향 옆 차나 옮긴 기억이 있어야 함
        if self._k9_city_left_traffic_t <= 0 and not remembered:
          return False
      return True
    except Exception:
      return False

  def _k9_left_auto_ok(self, carstate):
    """K9AtcLeftAuto(0 끔 = 원래대로 운전자 확인, 1 켬): 좌회전·왼쪽 분기 차로 옮기기를 깜빡이·핸들 없이 자동으로 할 수 있는지.
    중앙선을 넘지 않도록 막는 조건:
      - 왼쪽 차선이 점선으로 1초 이상 보임(K9 카메라는 실선 1·점선 0만 구분, 색은 모름. 시내 중앙선은 실선)
      - 레이더 전체 물체(liveTracks)가 최근 것이고, 왼쪽 0.5~9m·160m 안에 마주 오는 물체(지면 속도 -1m/s 미만)가 없음
    옆 차·사각지대·차로 폭 등 나머지 확인은 원래 차선변경 조건이 그대로 한다."""
    if getattr(self, "k9AtcLeftAuto", 0) <= 0:
      self._k9_left_dash = 0
      return False
    try:
      dashed = int(getattr(carstate, "leftLaneLine", 1)) % 10 == 0
      self._k9_left_dash = min(self._k9_left_dash + 1, 1000) if dashed else 0
      if self._k9_left_dash < int(1.0 / DT_MDL):
        return False
      lt = self.k9_live_tracks
      if lt is None:
        return False
      for p in lt.points:
        d, y, vg = float(p.dRel), float(p.yRel), float(p.vLead)
        if 0.0 < d < 160.0 and 0.5 < y < 9.0 and vg < -1.0:
          return False
      return True
    except Exception:
      return False

  def _k9_exit_hug(self, carstate, modeldata, lateral_active, carrotMan):
    """K9 분기 앞 차로 안 미리 붙기. 곡률 보정값(1/m, 왼쪽 +). 모드 2가 아니면 0."""
    hug = self.k9_hug
    hug.mode = int(self.k9ExitHugMode)
    if hug.mode <= 0:
      hug.reset()
      return 0.0
    try:
      # 왼쪽은 시작 거리(도로마다 160~350m)보다 먼저인 '준비' 단계에서도 400m부터 붙음. 운전자가 취소한 분기(canceled)는 제외
      side = 1 if self.atc_type == "fork right" else -1 if self.atc_type in ("fork left", "fork left prepare") else 0
      st = self.right if side > 0 else self.left
      blind = bool(carstate.rightBlindspot if side > 0 else carstate.leftBlindspot)
      allowed = (bool(lateral_active) and not carstate.steeringPressed and side != 0 and
                 self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange) and
                 not blind and not st.side_object_detected and st.bsd_hold_counter == 0 and
                 not (side < 0 and self._k9_onc_t > 0.0))   # 왼쪽이 마주 오는 차로면 붙지 않음
      lines = modeldata.laneLines
      return float(hug.update(DT_MDL, float(carstate.vEgo), side, float(getattr(carrotMan, "xDistToTurn", 0)), allowed,
                              (list(lines[1].x), list(lines[1].y)), (list(lines[2].x), list(lines[2].y)),
                              (float(modeldata.laneLineProbs[1]), float(modeldata.laneLineProbs[2]))))
    except Exception:
      hug.reset()
      return 0.0

  def _k9_road_curve(self, carstate, modeldata, radarState, carrotMan, active, lane_ok, ll, rl, pr):
    """K9(12-29 진욱님) 고속도로가 아닌 길의 커브에서 안쪽으로 붙지 않고 차로 가운데로. 곡률 보정값(1/m, 왼쪽 +). 더하는 옆 가속은 0.3m/s²까지."""
    v = float(carstate.vEgo)
    rz = float(modeldata.orientationRate.z[0]) if len(modeldata.orientationRate.z) else 0.0     # 오른쪽 +
    k = -rz / max(v, 1.0)
    highway = bool(getattr(carrotMan, "k9Highway", False)) or "고속도로" in str(carrotMan.szPosRoadName)
    ok = road_curve_ok(v, k, highway, int(carrotMan.xTurnInfo), float(carrotMan.xDistToTurn), str(carrotMan.atcType), bool(carstate.leftBlinker or carstate.rightBlinker),
                       self.k9_road_curve.cur is not None)
    # 왼쪽으로 미는 것은 중앙선 쪽: 마주 오는 차가 보이거나 방금 있었으면 안 밂
    lt = self.k9_live_tracks
    self._k9_curve_onc = ONC_HOLD_S if lt is None or oncoming(lt.points, k) else max(0.0, self._k9_curve_onc - DT_MDL)
    onc = self._k9_onc_t > 0.0 or self._k9_curve_onc > 0.0
    return self.k9_road_curve.update(DT_MDL, int(self.k9CurveCenter), ok, 1e2, 1e2, 0.0, v, k, active, lane_ok,       # 자리를 안 외우므로 위치는 안 씀
                                     bool(carstate.steeringPressed), 0.0, ll, rl, pr,
                                     bool(carstate.leftBlindspot) or beside(radarState.leadsLeft) or onc, bool(carstate.rightBlindspot) or beside(radarState.leadsRight))

  def _k9_lane_keep(self, carstate, modeldata, radarState, carrotMan, lateral_active, free):
    """K9(12-23 진욱님) 큰 화물차 옆 비켜 가기, 없으면 램프 가운데 잡기 기억. 곡률 보정값(1/m, 왼쪽 +).
    free: 길가 비켜가기·분기 붙기가 쓰지 않는 중."""
    try:
      v = float(carstate.vEgo)
      off = self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange)
      lines, probs = modeldata.laneLines, modeldata.laneLineProbs
      ll, rl = (list(lines[1].x), list(lines[1].y)), (list(lines[2].x), list(lines[2].y))
      pr = (float(probs[1]), float(probs[2]))
      dk = 0.0
      if self.k9TruckShift > 0:
        objs = lambda q: [(float(o.dRel), float(o.yRel), float(o.vLead)) for o in q]
        room = lambda st, blind: not blind and not st.side_object_detected and st.bsd_hold_counter == 0
        curv = abs(float(modeldata.orientationRate.z[0])) / max(v, 1.0) if len(modeldata.orientationRate.z) else 0.0
        dk = self.k9_truck.update(DT_MDL, int(self.k9TruckShift), v, int(carrotMan.nRoadLimitSpeed) >= 80 and v > 60 / 3.6 and curv < 1 / 500,
                                  bool(lateral_active and free and not carstate.steeringPressed and self.lane_change_state == LaneChangeState.off),
                                  objs(radarState.leadsLeft), objs(radarState.leadsRight), bool(carstate.leftBlindspot), bool(carstate.rightBlindspot),
                                  room(self.left, carstate.leftBlindspot) and self._k9_onc_t <= 0.0, room(self.right, carstate.rightBlindspot), ll, rl, pr)
      elif self.k9_truck.side:
        self.k9_truck.reset()
      if self.k9RampMemMode > 0:
        if self.k9_ramp is None:
          data = self.params.get("K9RampMemData")
          self.k9_ramp = RampCenter(data.decode() if isinstance(data, bytes) else (data or ""))
        rz = float(modeldata.orientationRate.z[0]) if len(modeldata.orientationRate.z) else 0.0     # 오른쪽 +
        # K9(12-28 교차검증): 티맵이 끊기면 옛 도로 이름이 남아 일반 도로에서도 켜질 수 있음 → 10초 안에 받은 이름일 때만(k9Highway).
        # 바깥 차로에 나란히 가는 차는 후측방 경고가 안 켜질 수 있음 → 앞 레이더로도 봄
        rdk = self.k9_ramp.update(DT_MDL, int(self.k9RampMemMode), bool(getattr(carrotMan, "k9Highway", False)) and "고속도로" in str(carrotMan.szPosRoadName), float(carrotMan.xPosLat),
                                  float(carrotMan.xPosLon), float(carrotMan.xPosAngle), v, -rz / max(v, 1.0), bool(lateral_active and free), off,
                                  bool(carstate.steeringPressed), float(carstate.steeringTorque), ll, rl, pr,
                                  bool(carstate.leftBlindspot) or beside(radarState.leadsLeft), bool(carstate.rightBlindspot) or beside(radarState.leadsRight))
        if self.k9_ramp.dirty:
          self.k9_ramp.dirty = False
          self.params.put_nonblocking("K9RampMemData", self.k9_ramp.dumps())
        if self.k9_truck.side == 0 or self.k9TruckShift < 2:
          dk = rdk
      if self.k9CurveCenter > 0:
        cdk = self._k9_road_curve(carstate, modeldata, radarState, carrotMan, bool(lateral_active and free), off, ll, rl, pr)
        if self.k9_truck.side == 0 and (self.k9_ramp is None or self.k9_ramp.cur is None):     # 화물차 비켜 가기·램프가 먼저
          dk = cdk
      else:
        self.k9_road_curve.cur, self.k9_road_curve.lat_cmd = None, 0.0
      # 둘 사이를 오갈 때 조향이 튀지 않게 옆 가속이 초당 0.5m/s² 넘게 바뀌지 않게 함. 손을 대거나 다른 기능이 쓰면 바로 0
      if not free or carstate.steeringPressed or not lateral_active:
        self._k9_keep_dk = 0.0
        return 0.0
      step = 0.5 * DT_MDL / max(v * v, 1.0)
      self._k9_keep_dk += max(-step, min(step, dk - self._k9_keep_dk))
      return self._k9_keep_dk
    except Exception as e:
      self._k9_keep_dk = 0.0
      self.k9_truck.reset()
      if self.k9_ramp is not None:
        self.k9_ramp.cur, self.k9_ramp.lat_cmd = None, 0.0
      self.k9_road_curve.cur, self.k9_road_curve.lat_cmd = None, 0.0
      self.k9AvoidLog, self._k9_log_frames = f"K9LK:ERR:{type(e).__name__}", int(2.0 / DT_MDL)
      return 0.0

  def _k9_edge_avoid(self, carstate, modeldata, radarState, lateral_active, carrotMan=None):
    """K9 길가·갓길 정차 차량 비켜가기. 곡률 보정값(1/m, 왼쪽 +)을 돌려준다. 모드 2가 아니면 0."""
    edge = self.k9_edge
    edge.cfg.mode = int(self.k9EdgeAvoidMode)
    edge.cfg.center_mode = self.k9CenterPassMode >= 1 and edge.cfg.mode >= 1
    if edge.cfg.mode <= 0:
      edge.reset()
      edge.offset_cmd = 0.0
      return 0.0
    try:
      leads = []
      for ld in modeldata.leadsV3:
        if len(ld.x) and len(ld.y) and len(ld.v):
          leads.append((float(ld.prob), float(ld.x[0]), float(ld.y[0]), float(ld.v[0])))
      v_ego = float(carstate.vEgo)
      radar = []
      for name in ('leadsCenter', 'leadsLeft', 'leadsRight', 'leadsLeft2', 'leadsRight2'):
        for o in getattr(radarState, name, []):
          radar.append((float(o.dRel), -float(o.yRel), float(o.vLead)))  # 레이더 y(왼쪽 +) → 모델 y(오른쪽 +)
      lines = modeldata.laneLines
      left = (list(lines[1].x), list(lines[1].y))
      right = (list(lines[2].x), list(lines[2].y))
      probs = (float(modeldata.laneLineProbs[1]), float(modeldata.laneLineProbs[2]))
      # 중앙선 넘어 비켜가기 조건: 일반도로(티맵 제한속도 100 미만), 레이더 전체 물체가 최근 것, 왼쪽 후측방 경고·옆 물체 없음
      onc = ()
      lt = self.k9_live_tracks
      if lt is not None:
        onc = tuple((float(p.dRel), -float(p.yRel), float(p.vLead)) for p in lt.points)
      road = int(getattr(carrotMan, 'nRoadLimitSpeed', 0)) if carrotMan is not None else 0
      center_road_ok = (lt is not None and 0 < road < 100 and not carstate.leftBlindspot and self.left.bsd_hold_counter == 0 and
                        not self.left.side_object_detected and not carstate.leftBlinker and not carstate.rightBlinker)
      edge.cfg.onc_v = (max(60, road) + 10) / 3.6      # 마주 오는 차 속도 가정: 제한속도 + 10, 최소 70
      busy = tuple(bool(b or st.side_object_detected or st.bsd_hold_counter > 0)
                   for st, b in ((self.left, carstate.leftBlindspot), (self.right, carstate.rightBlindspot)))
      x = EdgeInput(dt=DT_MDL, v_ego=v_ego, lat_active=bool(lateral_active),
                    lane_change_active=self.lane_change_state != LaneChangeState.off,
                    driver_steering=bool(carstate.steeringPressed), leads=leads, radar=radar,
                    left_line=left, right_line=right, lane_probs=probs, center_road_ok=center_road_ok, oncoming=onc, side_busy=busy, slow_road=0 < road < 100,
                    path=(list(modeldata.position.x), list(modeldata.position.y)) if len(modeldata.position.x) else None)
      dk = edge.update(x)
      if edge.target is not None and edge.target.center and self.k9CenterPassMode < 2:
        dk, edge.cap_v = 0.0, None   # 판단만(모드 1): 중앙선 쪽으로는 움직이지 않고 속도도 바꾸지 않음
      if (edge.cfg.mode >= 2 and edge.state == 'blocked' and edge.target is not None and not edge.target.prompted and
          self.lane_change_state == LaneChangeState.off):
        edge.target.prompted = True  # 물체 하나에 한 번만 알림
        # 차선이 막힘: 반대쪽으로 피하라는 알림(차선 변경은 운전자가 레버로)
        self.k9Prompt = 'stopped:laneLeft' if edge.blocked_side == 'R' else 'stopped:laneRight'
        self._k9_prompt_frames = int(3.0 / DT_MDL)
      return float(dk)
    except Exception as e:
      self.k9AvoidLog = f"K9EV:ERR:{type(e).__name__}"
      self._k9_log_frames = int(2.0 / DT_MDL)
      edge.reset()
      edge.cap_v, edge.offset_cmd, edge.i_term, edge.dk = None, 0.0, 0.0, 0.0
      return 0.0

  def _k9_return_lamp(self, judge, carstate, moving):
    """K9(12-26 교차검증): 복귀는 깜빡이로만 하므로, 안내가 사라진 뒤에 켠 오른쪽 깜빡이도 받고 켜 두는 동안 옆이 비기를 기다린다.
    실제로 옮길지는 _k9_avoid_auto의 안전 확인(옆 차·사각지대·뒤차 간격)이 그대로 정한다."""
    ret = judge.ret
    if not carstate.rightBlinker:
      self._k9_ret_latch = False
    if self._k9_ret_again and not moving:
      self._k9_ret_latch = bool(carstate.rightBlinker)   # 옆 차로 멈춘 뒤에는 깜빡이를 껐다 켜야 다시(안내음이 되풀이되지 않게)
      self._k9_ret_again = False
      if ret is not None and ret.get('phase') == 'returning':
        ret['moved'] = False                 # 진욱님이 물린 것이 아니라 옆 차 때문에 멈춘 것: 잊지 않고 다시 물음
    if not judge.cfg.lever or ret is None or ret.get('dir') != 'laneLeft' or moving or self._k9_bl_pre != BLINKER_NONE or \
       self._k9_ret_latch or (self._k9_prompt_frames > 0 and str(self.k9Prompt).startswith("stopped:")):   # 멈춘 차 경고를 덮지 않음
      return
    left, right = bool(carstate.leftBlinker), bool(carstate.rightBlinker)
    asking = str(self.k9Prompt).startswith(("return:", "cancel:"))
    push = bool(asking and self._k9_prompt_frames > 0 and carstate.steeringPressed and carstate.steeringTorque > 0)
    self._k9_ret_push_t = self._k9_ret_push_t + DT_MDL if push else 0.0
    if (left and not right and ret['phase'] == 'returning') or self._k9_ret_push_t >= 0.3 - 1e-6:
      # 복귀 안내 중에 왼쪽 깜빡이를 켜거나 핸들을 왼쪽으로 밂: 이 추월의 복귀는 하지 않음(12-27, 전에는 곧바로 다시 물었음)
      judge.ret = judge.pending = judge.saved = None
      self._k9_ret_push_t = 0.0
      if asking:
        self._k9_prompt_frames = 0
    elif right and not left:
      if ret['phase'] == 'passing' and ret['gap'] < -judge.cfg.return_pass_margin_m:
        ret.update(phase='returning', moved=False)
        judge.pending, judge.pending_t = 'laneRight', 0.0
        self.k9Prompt, asking, self._k9_avoid_wait = "return:laneRight", True, 0
      if ret['phase'] == 'returning' and asking:
        self._k9_prompt_frames = max(self._k9_prompt_frames, int(1.0 / DT_MDL))
        judge.pending_t = min(judge.pending_t, 5.0)

  def _k9_lamp_long(self, blinker_state):
    """깜빡이를 3초 넘게 켜 두었는지. 툭 친 깜빡이가 꺼질 무렵(4.2~5.5초)은 빼고, 복귀는 막 앞지른 차가 가까우면 계속 기다림."""
    t = self._k9_lamp_t if blinker_state == BLINKER_LEFT else self._k9_lamp_tr
    if not (3.0 <= t <= 4.2 or t >= 5.5):
      return False
    return blinker_state == BLINKER_LEFT or not (self.k9_ret_rear or self._k9_ret_latch)

  def _k9_return_wait(self):
    """오른쪽 깜빡이가 '추월 뒤 복귀'로 쓰이는 중인지. 그동안은 깜빡이만으로 하는 차로 변경이 복귀 쪽의 더 엄한 확인(뒤차 간격 등)을 앞지르지 않게 함."""
    if self.k9OvertakeLever <= 0 or self.k9LeadAvoidMode < 4:
      return False
    if self._k9_exit_last and str(self.atc_type).startswith("fork right"):
      return False                       # 맨 오른쪽 차로에서 나가는 중: 복귀가 아님
    if (self._k9_tunnel or self._k9_exit_right) and not self.k9_ret_rear:
      return False                       # 터널(복귀 기능 꺼짐)·오른쪽 출구 앞에서는 보통 차로 변경. 막 앞지른 차가 가까우면 기다림
    ret = self.k9_lead_avoid.ret
    return bool(self._k9_ret_latch or (self._k9_prompt_frames > 0 and str(self.k9Prompt).startswith(("return:", "cancel:"))) or
                (ret is not None and ret.get('dir') == 'laneLeft' and
                 (ret.get('phase') == 'returning' or (ret.get('phase') == 'passing' and ret.get('gap', 0.0) < -self.k9_lead_avoid.cfg.return_pass_margin_m))))

  def _k9_drop_return_prompt(self):
    """K9(12-22): 복귀 추적이 끝났으면(직접 운전 등) 떠 있던 복귀·취소 알림도 거둠. 남겨 두면 1초 뒤 스스로 옮김."""
    self._k9_kr_frames = max(0, self._k9_kr_frames - 1) if self._k9_prompt_frames > 0 else 0
    if self._k9_prompt_frames > 0 and self.k9_lead_avoid.ret is None and self.k9Prompt.startswith(("return:", "cancel:")) and \
       self._k9_kr_frames <= 0:      # 1차로 비우기가 낸 복귀 요청은 추월 추적 없이도 유지
      self._k9_prompt_frames = 0

  def _k9_color_record(self, carstate, carrotMan, x, k9_road):
    """K9(12-23 진욱님 1번 선택) 차선 색으로 '여기는 추월해도 되는 80 국도'인지 판단해 기록만 한다(K9OC).
    실제 추월 판단(k9_lead_avoid)과 자료·상태를 나누지 않으며, 어떤 요청·알림·깜빡이도 만들지 않는다."""
    self._k9_color_go = max(0, self._k9_color_go - 1)
    if self.k9OvertakeColor <= 0 or k9_road:      # 원래 추월하는 도로(고속도로 등)는 볼 필요 없음
      self._k9_color_reset()
      return
    try:
      lane = self.k9_navi_lane
      cross = float(lane.distanceM) if lane is not None and bool(lane.visible) else None
      limit = int(carrotMan.nRoadLimitSpeed)
      ok = self.k9_color.update(DT_MDL, time.monotonic(), limit, float(carstate.vEgo), self.lane_change_state != LaneChangeState.off,
                                self._k9_onc_t > 0.0 or self._k9_onc_latch, cross)
      self._k9_color_judge.cfg.fast_margin = self.k9_lead_avoid.cfg.fast_margin
      judge = self._k9_color_judge
      want = judge.update(replace(x, road_limit_kph=limit if ok else 0)) and judge.reason == "slow:laneLeft"
      judge.ret = None         # 실제로 추월하지 않으므로 복귀 추적은 필요 없음(남으면 다음 기록이 막힘)
      # 실제 추월 경로(_k9_avoid_auto)가 더 보는 조건도 확인. 깜빡이 2초 동안 계속 안전한지는 여기서 보지 않음
      if (want and not self._k9_exit_keep(carrotMan, True) and int(self.left.lane_line_info_raw) == 0 and
          self.left.lane_exist_count.counter >= int(1.0 / DT_MDL) and self.left.lane_available and
          target_gap_clear(self._k9_color_radar, getattr(self, "_k9_model", None), carstate.vEgo, True)):
        self._k9_color_go = int(2.0 / DT_MDL)
    except Exception:
      self._k9_color_reset()

  def _k9_color_reset(self):
    """기록 상태를 모두 비움(옛 상태·쉬는 시간이 다음 도로로 넘어가지 않게)."""
    self._k9_color_go = 0
    self.k9_color.update(DT_MDL, 0.0, 0, 0.0, False, False)
    if self._k9_color_judge.pending is not None or self._k9_color_judge.cooldown > 0 or self._k9_color_judge.ldash_t > 0:
      self._k9_color_judge = LeadAvoidJudge(AvoidConfig(mode=1))

  def _k9_pass_lane_return(self, judge, x, carstate, carrotMan, r_ok, out):
    """K9PassLaneMin(분, 0 끔): 1차로(추월 차로)에 그만큼 머물렀고 앞과 오른쪽 차로가 비었으면 기존 '복귀' 요청을 냄.
    1차로 = 카메라로 센 차로가 1이고 왼쪽에 차로가 더 없음. 옮기기 전 확인(옆 차·사각지대·간격 1초)은 _k9_avoid_auto가 그대로 함."""
    atc = str(getattr(carrotMan, "atcType", ""))
    lane1 = self.k9_cam_lane.lane == 1 and self._is_last_lane(self.left)
    busy = bool(judge.cfg.mode < 4 or out or judge.ret is not None or judge.pending is not None or self._k9_prompt_frames > 0 or
                self.k9_merge.state or self._k9_ask or
                ("left" in atc and 0 < float(getattr(carrotMan, "xDistToTurn", 0)) < 5000.0))   # 왼쪽 분기 5km 안이면 1차로에 둠(NOO와 같은 거리)
    right_ok = bool(r_ok and judge.rdash_t >= judge.cfg.return_dashed_s and
                    not (self.right.lane_exist_count.counter <= 0 and self.right.dist_to_edge < 3.2))   # 넓은 갓길은 차로가 아님
    if self._k9_kr_frames > 0 and (carstate.steeringPressed or carstate.brakePressed):
      # 교차검증(12-25): 핸들·브레이크를 대면 정말로 취소(놓자마자 다시 옮기지 않게). 30초 뒤 다시 살핌
      self._k9_prompt_frames = self._k9_kr_frames = 0
      self.k9_pass_lane.cool = self.k9_pass_lane.RETRY_S
    # 교차검증(12-25): 티맵 차로 그림에서 지금 차로(1)는 경로인데 오른쪽 차로(2)가 경로가 아니면 옮기지 않음(먼저 빠지는 출구 등)
    try:
      oks, _, _ = route_lanes(getattr(self, "k9_navi_lane", None), max(0.0, float(getattr(carrotMan, "xDistToTurn", 0))))
    except Exception:
      oks = []
    if oks and 1 in oks and 2 not in oks:
      busy = True
    if self.k9_pass_lane.update(x.dt, self.k9PassLaneMin * 60.0, lane1, x, right_ok, busy, judge.cfg):
      self.k9Prompt, self._k9_prompt_frames, self._k9_avoid_wait = "return:laneRight", int(8.0 / DT_MDL), 0
      self._k9_kr_frames = self._k9_prompt_frames
      self.k9AvoidLog, self._k9_log_frames = f"K9KR:{int(self.k9_pass_lane.t)}s", int(2.0 / DT_MDL)

  def _k9_keep_asking(self, judge, x, carstate):
    """K9(12-25 진욱님 "깜빡이를 넣을 때까지 계속 그 메시지를 줘야"): 추월 안내가 8초 뜨고 32초 사라지던 것을, 느린 앞차가 있는 동안 계속 보여 줌.
    화면 표시만 한다. 차로를 옮길지는 전과 같이 깜빡이를 켠 뒤 판단기와 안전 확인이 정한다."""
    if not judge.cfg.lever or carstate.leftBlinker or carstate.rightBlinker or x.lane_change_moving or judge.ret is not None and \
       judge.ret['phase'] != 'going' or (self._k9_prompt_frames > 0 and not str(self.k9Prompt).startswith("slow:")):
      self._k9_ask = False
    elif self._k9_prompt_frames > 0:
      # 처음 8초는 소리 나는 알림(PROMPT), 그 뒤는 소리 없는 안내(ASK). 소리를 계속 붙여 두면 '멈춘 차' 알림 소리가 묻힘
      self._k9_ask_t = self._k9_ask_t + x.dt if self._k9_ask else 0.0
      self._k9_ask, self._k9_ask_bad = True, 0.0
    elif self._k9_ask:
      self._k9_ask_t = max(8.0, self._k9_ask_t)
      self._k9_ask_bad = 0.0 if judge._lever_valid(x) else self._k9_ask_bad + x.dt
      if self._k9_ask_bad >= K9_ASK_FORGET_S:
        self._k9_ask = False

  def _k9_lead_avoid(self, carstate, carrotMan, radarState, lateral_active, stalk_press):
    """K9 앞차 회피 판단. 모드 2에서 알림(self.k9Prompt)을 설정한다. 차선 변경을 직접 요청하지 않는다."""
    lc = self.lane_change_state
    # K9(12-22): 깜빡이만으로는 안 옮기는 설정에서, 알림이 뜬 쪽 깜빡이로 '대기'가 된 것은 알림을 지우지 않음(깜빡이 = 좋다는 답)
    k9_answer = (self.k9BlinkerNoChange > 0 and lc == LaneChangeState.preLaneChange and self._k9_prompt_frames > 0 and
                 bool(carstate.leftBlinker if str(self.k9Prompt).endswith("laneLeft") else carstate.rightBlinker))
    if lc != LaneChangeState.off and not k9_answer:
      self._k9_prompt_frames = 0  # 레버로 차선 변경이 시작되면 알림 종료
    self._k9_prompt_frames = max(0, self._k9_prompt_frames - 1)
    # K9(12-22): 깜빡이·경로 요청이 켜진 채 끝나면 off가 아니라 preLaneChange로 감(원본 상태기계) → 이것도 '끝남'
    # 차선을 이미 넘은 뒤 반대 힘 등으로 취소된 것도 차로는 바뀐 것이므로 '끝남'
    moving = lc in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    if not moving and (self._k9_prev_lc == LaneChangeState.laneChangeFinishing or
                       (self._k9_prev_lc == LaneChangeState.laneChangeStarting and self._k9_avoid_crossed)):
      self._k9_avoid_done = True
      for k9_p in self._k9_passed:   # 차로가 바뀜: 전에 옆에 있던 차는 이제 옆 차로가 아님
        k9_p.forget_past()
      # 선만 넘고 취소됐거나, 옮기던 쪽과 반대로 밀고 있으면 '물린 것'으로 봄
      push_back = carstate.steeringPressed and (carstate.steeringTorque < 0 if self._k9_avoid_dir == 'laneLeft' else carstate.steeringTorque > 0)
      self._k9_avoid_cancelled = bool(self._k9_prev_lc == LaneChangeState.laneChangeStarting or push_back)
    self._k9_prev_lc = lc
    self._k9_avoid_crossed = moving and self.crossing.since >= 0.0
    if moving and self.lane_change_direction != LaneChangeDirection.none:
      self._k9_avoid_dir = 'laneLeft' if self.lane_change_direction == LaneChangeDirection.left else 'laneRight'
    judge = self.k9_lead_avoid
    judge.cfg.mode = int(self.k9LeadAvoidMode)
    self._k9_left_solid_ok = self._k9_over_road = self._k9_ret_auto_ok = False
    judge.cfg.fast_margin = K9_FAST_KPH / 3.6 if self.k9OvertakeFast > 0 and self.k9LeadAvoidMode >= 4 else 0.0
    if judge.cfg.mode <= 0 or not lateral_active:
      judge.manual(DT_MDL)
      self._k9_ask = False
      self._k9_avoid_off_n += 1
      if self._k9_avoid_off_n * DT_MDL >= 1.0:
        self._k9_avoid_done = False    # 오래된 '끝남'을 나중에 알리지 않음
      self._k9_drop_return_prompt()
      self._k9_color_reset()   # 핸들 보조가 꺼져 있으면 기록도 쉼(옛 상태를 남기지 않음)
      return None
    self._k9_avoid_off_n = 0
    try:
      cfg = judge.cfg
      dist_turn = float(carrotMan.xDistToTurn) if carrotMan.xTurnInfo > 0 else 99999.0
      j_type = getattr(carrotMan, 'vehicleNaviJunctionType', 0)
      j_dist = getattr(carrotMan, 'vehicleNaviJunctionDistance', 0)
      if j_type and j_dist >= 0:
        dist_turn = min(dist_turn, float(j_dist))
      # xTurnInfo 2·4 = 오른쪽 회전·분기(1·3 왼쪽, 나머지는 톨게이트·목적지 등)
      # 가까운 합류점·왼쪽 분기가 함께 있어도 오른쪽 출구가 2km 안이면 인정(둘 중 하나라도)
      exit_right = bool((int(carrotMan.xTurnInfo) in (2, 4) and float(carrotMan.xDistToTurn) < cfg.turn_block_m) or
                        (j_type == 1 and getattr(carrotMan, 'vehicleNaviJunctionSide', 0) == 2 and 0 <= j_dist < cfg.turn_block_m))
      self._k9_exit_right = exit_right   # 오른쪽 출구 2km 안: 앞차가 느려도 복귀 허용
      v_turn_kph = abs(carrotMan.vTurnSpeed)

      # K9(12-27 진욱님): 80 이상 도로는 왼쪽 선이 흰색이면 고속도로가 아니어도 추월. 흰 실선도 깜빡이로 넘음. 노란 중앙선·터널은 안 함
      tunnel = bool(getattr(carrotMan, "k9Tunnel", False))
      k9_road = self._k9_overtake_road(carstate, carrotMan)   # K9(12-22): 80~99 도로는 고속도로·자동차전용도로일 때만
      k9_white = self.k9_left_mark.white
      k9_local = bool(not k9_road and int(carrotMan.nRoadLimitSpeed) >= 80 and k9_white and not self._k9_onc_t > 0.0 and not self._k9_onc_latch)
      self._k9_over_road = bool(k9_road or k9_local)
      sl = self.left
      k9_bus_left = self.k9OvertakeBusBlock > 0 and k9_navi_side_bus(getattr(self, "k9_navi_lane", None), True)   # 버스차로 추정이면 실선은 핸들까지 밀어야
      self._k9_left_solid_ok = bool(self._k9_over_road and not tunnel and not k9_bus_left and carstate.vEgo >= cfg.min_speed and sl.lane_line_info_raw != 0 and
                                    sl.lane_line_info_raw // 10 != 2 and (k9_white or k9_road) and self.k9_left_mark.yellow_age > 10.0 and
                                    sl.lane_available and sl.lane_exist_count.counter >= int(1.0 / DT_MDL) and sl.dist_to_edge >= 3.2 and
                                    (self.k9_cam_lane.known() != 1 if k9_white else self.k9_cam_lane.known() >= 2))   # 색을 모르면 2차로 이상이 확실할 때만

      def side_info(side, objs, blindspot):
        objs = list(objs)
        objs = [o for o in objs if not fixed_beside(float(o.dRel), float(carstate.vEgo) + float(o.vRel), float(carstate.vEgo))]   # K9(12-25): 가드레일 빼기
        block = any(-cfg.side_block_rear_m < o.dRel < cfg.side_block_front_m for o in objs)
        ok = bool(((side.lane_change_available and side.lane_change_available_geom) or (side is self.left and self._k9_left_solid_ok)) and not side.side_object_detected and
                  side.bsd_hold_counter == 0 and not block and not blindspot)
        ahead = [o for o in objs if 0 < o.dRel < cfg.left_look_m]
        near = min(ahead, key=lambda z: z.dRel) if ahead else None
        return ok, side.lane_line_info_mod == 0, near

      l_ok, l_dash, l_lead = side_info(self.left, radarState.leadsLeft, carstate.leftBlindspot or self.k9_passed_block[0])
      r_ok, r_dash, r_lead = side_info(self.right, radarState.leadsRight, carstate.rightBlindspot or self.k9_passed_block[1])
      # K9(12-25): 직접 켠 왼쪽 깜빡이용. 앞쪽 40m 안에 차가 있어도 나보다 시속 5 이상 빠르면 간격 확인(1.2초·3초 뒤)에 맡김
      v_e = float(carstate.vEgo)
      l_dash = l_dash or self._k9_left_solid_ok
      k9_lever_ok = bool(((self.left.lane_change_available and self.left.lane_change_available_geom) or self._k9_left_solid_ok) and not self.left.side_object_detected and
                         self.left.bsd_hold_counter == 0 and not carstate.leftBlindspot and not self.k9_passed_block[0] and
                         not (self.k9OvertakeBusBlock > 0 and k9_navi_side_bus(getattr(self, "k9_navi_lane", None), True)) and
                         target_gap_clear(without_fixed(radarState, v_e), getattr(self, "_k9_model", None), v_e, True) and
                         not any(5.0 < o.dRel < cfg.side_block_front_m and o.vRel < 5 / 3.6 for o in radarState.leadsLeft))
      # K9(12-25 진욱님 "2차로 앞 차가 천천히 가는데 굳이 들어가서 속도 줄일 필요가 있니, 그 차까지 추월해야지", 로그 00000204 857초:
      # 106m 앞 시속 87 차 뒤로 복귀해 104 → 83으로 줄임. 그 차는 레이더 '오른쪽 차' 목록에 없고 '앞차'로만 잡혔음):
      # 돌아갈 쪽·앞쪽에 보이는 달리는 차 가운데 가장 가까운 '나보다 느린 차'를 판단기에 넘김
      k9_slow = None
      try:
        v0 = float(carstate.vEgo)
        cands = [(float(o.dRel), float(o.vLead)) for o in radarState.leadsRight if o.dRel > 0 and o.vLead > 8.0]
        cands += [(float(o.dRel), float(o.vLead)) for o in (radarState.leadOne, radarState.leadTwo) if o.status and o.dRel > 0 and o.vLead > 8.0]
        cands = [c for c in cands if c[1] < v0 - cfg.return_slow_margin]
        k9_slow = min(cands) if cands else None
      except Exception:
        k9_slow = None
      # 교차검증(12-25): 레이더가 그 차를 한두 번 놓쳐도 바로 복귀하지 않게 2초 동안은 마지막 값을 씀
      if k9_slow is not None:
        self._k9_slow_last, self._k9_slow_t = k9_slow, 2.0
      elif getattr(self, "_k9_slow_t", 0.0) > 0:
        self._k9_slow_t -= DT_MDL
        k9_slow = self._k9_slow_last
      # K9(12-25 진욱님 복귀 규칙 1~5): 옆·뒤차 간격과 2차로 앞차 속도. 셈이 고장 나면 복귀하지 않음
      try:
        y0 = lambda o: float(o.dPath) if getattr(o, "dPath", 0.0) else float(o.yRel)
        front = front_car(v_e, [(float(o.dRel), v_e + float(o.vRel)) for o in radarState.leadsRight],
                          [(float(o.dRel), v_e + float(o.vRel), y0(o)) for o in (radarState.leadOne, getattr(radarState, "leadTwo", None)) if o is not None and o.status])
        self.k9_ret_stay = self._k9_ret_front.update(DT_MDL, set_speed_ms(float(carstate.vCruise), v_e, float(getattr(carstate, "vEgoCluster", 0.0))), front)
        self.k9_ret_rear = self._k9_passed[1].return_block(v_e)
      except Exception:
        self.k9_ret_stay = self.k9_ret_rear = True
      if self.k9OvertakeBusBlock > 0:   # K9(12-21): 티맵 버스전용차로 추정 표시 차로로는 추월·회피 제안 자체를 안 함
        navi_lane = getattr(self, "k9_navi_lane", None)
        l_ok = l_ok and not k9_navi_side_bus(navi_lane, True)
        r_ok = r_ok and not k9_navi_side_bus(navi_lane, False)
      if tunnel and self._k9_prompt_frames > 0 and lc == LaneChangeState.off and str(self.k9Prompt).startswith(("slow:", "return:", "cancel:")):
        self._k9_prompt_frames = 0              # K9(12-23): 터널 안에서는 추월·복귀·취소를 쉼(정지 차량 회피는 그대로)
      self._k9_road_ok = bool(k9_road)
      k9_pic = getattr(self, "k9_navi_lane", None)
      k9_cross = bool(not k9_road and k9_pic is not None and bool(k9_pic.visible) and 0.0 <= float(k9_pic.distanceM) <= 500.0)
      lead = radarState.leadOne
      self._k9_road_limit = int(carrotMan.nRoadLimitSpeed)
      x = AvoidInput(
        dt=DT_MDL, v_ego=carstate.vEgo, v_cruise=carstate.vCruise * CV.KPH_TO_MS,
        road_limit_kph=int(carrotMan.nRoadLimitSpeed) if self._k9_over_road else 0, dist_to_turn_m=dist_turn,
        local_road=k9_local, cross_near=k9_cross,
        v_turn=(v_turn_kph * CV.KPH_TO_MS if v_turn_kph else 99.0),
        lead_status=bool(lead.status), lead_drel=float(lead.dRel), lead_vlead=float(lead.vLead), lead_prob=float(lead.modelProb),
        lead_alead=float(getattr(lead, "aLeadK", 0.0) or 0.0),
        tunnel=tunnel, lead_radar=bool(getattr(lead, "radar", False)), lead_track=int(getattr(lead, "radarTrackId", -1)),
        left_ok=l_ok, right_ok=r_ok, lever_ok=k9_lever_ok, left_dashed=l_dash, right_dashed=r_dash,
        left_lead_status=l_lead is not None, left_lead_drel=float(l_lead.dRel) if l_lead else 0.0,
        left_lead_vlead=float(l_lead.vLead) if l_lead else 0.0,
        right_lead_status=r_lead is not None, right_lead_drel=float(r_lead.dRel) if r_lead else 0.0,
        right_lead_vlead=float(r_lead.vLead) if r_lead else 0.0,
        ret_stay=self.k9_ret_stay, ret_rear=self.k9_ret_rear,
        ret_slow_drel=k9_slow[0] if k9_slow else 0.0, ret_slow_vlead=k9_slow[1] if k9_slow else 0.0,
        lane_change_idle=(lc == LaneChangeState.off), lane_change_done=self._k9_avoid_done,
        lane_change_dir=self._k9_avoid_dir, lane_change_moving=moving, exit_right=exit_right,
        lane_change_cancelled=self._k9_avoid_cancelled,
        driver_override=bool(carstate.steeringPressed or carstate.brakePressed),
        blinker=bool(carstate.leftBlinker or carstate.rightBlinker or stalk_press))
      # K9(12-27 교차검증): 깜빡이 없이 스스로 돌아가는 것은 진욱님이 보고 켠 것이 아니므로 더 엄하게.
      # 오른쪽 차로의 멈춘·아주 느린 차(8초 안), 버스차로 추정, 일반도로 교차로 500m 안, 커브, 경로가 아닌 오른쪽 갈림길 500m 안이면 기다림
      try:
        k9_y = lambda o: -(float(o.dPath) if getattr(o, "dPath", 0.0) else float(o.yRel))
        k9_ahead = list(radarState.leadsRight) + [o for o in (radarState.leadOne, getattr(radarState, "leadTwo", None)) if o is not None and o.status]
        k9_slow_right = self._k9_slow_right.update(DT_MDL, [(float(o.dRel), float(o.vRel), k9_y(o)) for o in k9_ahead])
        k9_side_exit = bool(j_type and getattr(carrotMan, 'vehicleNaviJunctionSide', 0) == 2 and 0 <= j_dist < 500 and
                            not (int(carrotMan.xTurnInfo) in (2, 4) and float(carrotMan.xDistToTurn) < cfg.turn_block_m))   # K9는 이 신호가 늘 0(로그), 들어오는 차를 위해 둠
        k9_bend = bool(v_turn_kph and v_turn_kph < v_e * 3.6 * cfg.curve_block_ratio)
        k9_bus = self.k9OvertakeBusBlock > 0 and k9_navi_side_bus(getattr(self, "k9_navi_lane", None), False)
        self._k9_ret_auto_ok = not (k9_slow_right or k9_side_exit or k9_bend or k9_bus or k9_cross)
      except Exception:
        self._k9_ret_auto_ok = False
      self._k9_color_radar = radarState
      self._k9_color_record(carstate, carrotMan, x, k9_road)
      # K9(12-25): 왼쪽 분기 5km 안에서 깜빡이로 왼쪽에 간 뒤에는 오른쪽으로 스스로 돌아가지 않음(분기 차로를 벗어나지 않게)
      if judge.ret is not None and judge.ret.get("phase") in ("passing", "returning") and lc == LaneChangeState.off and \
         (self._k9_left_fork(carrotMan) or (int(carrotMan.xTurnInfo) == 1 and 0 < float(carrotMan.xDistToTurn) < cfg.turn_block_m)):   # 좌회전 2km 안도 같음(12-27)
        judge.ret = judge.pending = None
      judge.cfg.lever = self.k9OvertakeLever > 0 and self.k9LeadAvoidMode >= 4
      judge.cfg.always_return = judge.cfg.lever
      judge.cfg.lever_always, judge.cfg.stay_mid = judge.cfg.lever, self.k9LeadAvoidMode >= 4   # K9(12-25 진욱님)
      x.pass_lane = bool(self._is_last_lane(self.left) or self.k9_cam_lane.lane == 1)
      if judge.cfg.lever:
        x.lever_left = bool(carstate.leftBlinker and not carstate.rightBlinker)
        if self.k9_merge.state:
          judge.lever_used = x.lever_left      # 합류하려고 켠 깜빡이는 추월로 보지 않음(껐다 켜야 추월)
        # 넓은 갓길은 차로로 보지 않음(위 '마지막 차로' 판단과 같은 기준)
        x.right_lane = bool(self.right.lane_available and not (self.right.lane_exist_count.counter <= 0 and self.right.dist_to_edge < 3.2))
      self._k9_return_lamp(judge, carstate, moving)
      out = judge.update(x)
      self._k9_lever_wait = bool(judge.cfg.lever and x.lever_left and not judge.lever_used and judge._lever_valid(x))
      if judge.cfg.lever and not out and judge.ret is None and str(self.k9Prompt).startswith("slow:"):
        self._k9_prompt_frames = 0        # 추월할 이유가 사라졌으면 알림도 거둠(깜빡이가 켜져 있어도 옮기지 않음)
      elif not moving and judge.cfg.lever and x.lever_left and judge.ret is not None and judge.ret['phase'] == 'going' and str(self.k9Prompt).startswith("slow:"):
        self._k9_prompt_frames = max(self._k9_prompt_frames, int(1.0 / DT_MDL))   # 깜빡이를 켜 두고 옆이 비기를 기다리는 동안 유지
      self._k9_avoid_done = False
      self._k9_drop_return_prompt()
      self._k9_keep_asking(judge, x, carstate)
      self._k9_pass_lane_return(judge, x, carstate, carrotMan, r_ok, out)
      if self._k9_ask and self._k9_exit_keep(carrotMan, True):
        self._k9_ask = False        # 출구 차로를 지키는 동안은 추월을 권하지 않음
    except Exception as e:
      self._k9_ask = False
      self.k9AvoidLog = f"K9AV:ERR:{type(e).__name__}"
      self._k9_log_frames = int(2.0 / DT_MDL)
      return None
    if out and str(judge.reason).startswith("slow:") and not (judge.cfg.lever and x.lever_left) and \
       self._k9_exit_keep(carrotMan, str(judge.reason).endswith("laneLeft")):
      # 교차검증: 판단기가 '요청 대기'에 들어가면 40초 동안 정지 차량 회피까지 막히므로 대기 상태를 바로 풀어 줌
      judge.pending, judge.pending_t, judge.ret = None, 0.0, None
      self.k9AvoidLog = "K9AV:KEEP"           # K9(12-21): 출구 차로에서는 느린 앞차 추월 알림도 안 띄움
      self._k9_log_frames = int(2.0 / DT_MDL)
      return None
    if out:
      self.k9AvoidLog = f"K9AV:{judge.reason}:v{carstate.vEgo * 3.6:.0f}:L{lead.dRel:.0f}/{lead.vLead * 3.6:.0f}"
      self._k9_log_frames = int(2.0 / DT_MDL)
      if not out.startswith('shadow:'):
        self.k9Prompt = judge.reason          # slow:laneLeft / stopped:laneLeft / stopped:laneRight / return:laneRight
        self._k9_prompt_frames = int(8.0 / DT_MDL)
        self._k9_avoid_wait = 0               # K9(12-22): 알림이 바뀌면 '1초 이어서 안전' 확인을 처음부터
    return None

  def _update_auto_signal(self, carstate, carrot_man, lateral_active, atc_enabled, atc_st, driver_st, previous,
                          turn_hold_allowed, turn_pose):
    direction = LaneChangeDirection.none
    if self.atc_type != self._auto_atc_type:
      self._auto_lane_completed = False
    self._auto_atc_type = self.atc_type
    if previous == LaneChangeState.laneChangeFinishing and self.lane_change_state != previous:
      self._auto_lane_completed = True
    if self.lane_change_state == LaneChangeState.laneChangeStarting and previous != self.lane_change_state:
      self._auto_lane_completed = False
    if ((self.carrot_lane_change_count > 0 or self._auto_app_direction) and previous == LaneChangeState.off and
        self.lane_change_state == LaneChangeState.preLaneChange):
      self._auto_lane_completed = False
    common = (self.tesla_auto_signals and not getattr(carstate, "cruiseCancelState", False) and carstate.canValid and not carstate.trailerConnected and
                 not getattr(carstate, "vehicleSensorsInvalid", False) and
                 str(getattr(carstate, "gearShifter", "drive")) == "drive" and carstate.turnSignalDriverValid and
                 not driver_st and not self._manual_signal_direction and
                 not (carstate.leftBlinker and carstate.rightBlinker) and self.desire_disable_count == 0)
    stopped_hold = (self.auto_turn_journey.direction and turn_hold_allowed and getattr(carstate, "standstill", False) and
                    math.isfinite(carstate.vEgo) and abs(carstate.vEgo) < .1 and self.auto_signal_request_id and
                    getattr(carstate, "autoTurnSignalReadyRequestId", 0) == self.auto_signal_request_id)
    turn_desire = (1 if self.desire == log.Desire.turnLeft else 2 if self.desire == log.Desire.turnRight else 0) if atc_enabled else 0
    direction = self.auto_turn_journey.update(time.monotonic(), carstate, turn_pose, self.atc_type,
      getattr(carrot_man, "xDistToTurn", None), turn_desire, common and (lateral_active or stopped_hold), lateral_active)
    permitted = common and lateral_active
    if not permitted or self.lane_change_state == LaneChangeState.off or self._auto_lane_completed:
      if not permitted and self._auto_lane_direction != LaneChangeDirection.none:
        self._auto_lane_completed = True
      self._auto_lane_direction = LaneChangeDirection.none
    elif (atc_enabled and self._auto_lane_direction == LaneChangeDirection.none and
          (self.lane_change_state == LaneChangeState.preLaneChange or previous == LaneChangeState.preLaneChange)):
      # The existing FSM owns the maneuver, including a bounded App preparation wait.
      self._auto_lane_direction = LaneChangeDirection.left if atc_st == BLINKER_LEFT else LaneChangeDirection.right
    if permitted and not direction and not self.auto_turn_journey.consumed:
      if self._auto_lane_direction != LaneChangeDirection.none:
        direction = self._auto_lane_direction
      elif (not self._auto_lane_completed and self.atc_active != 2 and not self.blinker_ignore and
            self.atc_type in ("atc left", "atc right") and getattr(carrot_man, "xTurnInfo", 0) in (1, 2) and
            0 < getattr(carrot_man, "xDistToTurn", 0) <= min(250, max(40, carstate.vEgo * 8 + 20))):
        direction = LaneChangeDirection.left if carrot_man.xTurnInfo == 1 else LaneChangeDirection.right
    if direction != LaneChangeDirection.none and direction != self.auto_signal_direction:
      self._auto_signal_counter += 1
    self.auto_signal_direction = direction
    self.auto_signal_request_id = self._auto_signal_counter if direction != LaneChangeDirection.none else 0
