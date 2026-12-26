"""K9(12-26 진욱님): 스스로 하는 차로 변경은 '맨 오른쪽 차로에서 나가는 차로가 열리면 들어가기'뿐. 나머지는 깜빡이로 직접."""
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.controls.lib import desire_helper as dh

S = log.LaneChangeState
SHUT, LANE = 1.8, 5.4          # 차 가운데~도로 끝: 갓길뿐 / 옆에 한 차로


@pytest.fixture(params=[0, 4], ids=['추월끔', '추월켬'])
def drive(monkeypatch, request):
  monkeypatch.setattr(dh, 'Params', lambda: NS(get_int=lambda k: 4, get_bool=lambda k: False, get_float=lambda k: 0.0, get=lambda k, *a, **kw: None))
  monkeypatch.setattr(dh, 'CommandReader', lambda *a, **kw: NS(read=lambda **kw: None))
  monkeypatch.setattr(dh, 'read_json', lambda *a: {})
  h = dh.DesireHelper()
  h._update_params_periodic = lambda: None
  h._check_desire_state = lambda *a: None
  h.k9LeadAvoidMode, h.k9OvertakeLever, h.k9OvertakeBusBlock = request.param, int(request.param > 0), 0
  h._k9_exit_only()
  h.k9ExitEarly, h.k9ForkLateCut, h.laneLineCheck, h.laneChangeNeedTorque = 3, 40, 2, 0
  cs = car.CarState.new_message(canValid=True, gearShifter='drive', vEgo=20.0, tbtRearInputsAvailable=True, tbtRightRearBlocked=False, leftLaneLine=11, rightLaneLine=11)
  md = log.ModelDataV2.new_message()
  md.meta.desireState = [0.0] * 8
  radar = log.RadarState.new_message()
  nav = NS(atcType='none', xDistToTurn=900.0, carrotCmdIndex=0, carrotCmd='', carrotArg='', nRoadLimitSpeed=80)
  st = NS(h=h, cs=cs, nav=nav, radar=radar, now=10.0, speed=0.0)

  def road(right_edge, left=True, right_lane=False):
    md.laneLines = [{'x': list(range(33)), 'y': [y] * 33} for y in (-5.4, -1.8, 1.8, 5.4)]
    md.roadEdges = [{'x': list(range(33)), 'y': [y] * 33} for y in (-8.0 if left else -2.2, right_edge)]
    md.laneLineProbs = [1.0 if left else 0.0, 1.0, 1.0, 1.0 if right_lane else 0.0]
    md.roadEdgeStds = [0.3, 0.3]

  def step(n, prob=0.5):
    out = []
    for _ in range(n):
      st.now += 0.05
      nav.xDistToTurn -= st.speed * 0.05
      cs.laneLineInfoMonoTime = int((st.now - 0.01) * 1e9)
      h.update(cs, md, True, prob, nav, radar, atc_valid=True)
      out.append((h.lane_change_state, h.lane_change_direction, h.desire))
    return out
  monkeypatch.setattr(dh.time, 'monotonic', lambda: st.now)
  st.road, st.step = road, step
  road(2.6)
  step(60)
  yield st


def _started(out):
  return any(x[0] == S.laneChangeStarting for x in out)


def _fork(d, dist=440.0, kind='fork right'):
  d.nav.atcType, d.nav.xDistToTurn = kind, dist
  return d.step(40)


def _enter(d, dist=200.0):
  d.nav.xDistToTurn = dist
  d.road(5.2)
  return _started(d.step(40))


def test_enters_the_exit_from_the_last_lane_without_blinker(drive):
  assert not _started(_fork(drive))
  assert drive.h._k9_exit_last
  drive.nav.xDistToTurn = 200.0
  drive.road(5.2)                       # 나가는 차로가 열림, 선은 실선(11)으로 읽힘
  assert _started(drive.step(30))


def test_gas_and_no_cruise_do_not_matter(drive):
  drive.cs.gasPressed = True
  drive.cs.cruiseState.enabled = False
  _fork(drive)
  drive.nav.xDistToTurn = 200.0
  drive.road(5.2)
  assert _started(drive.step(30))


def test_only_once_per_fork(drive):
  _fork(drive)
  drive.nav.xDistToTurn = 240.0
  drive.road(5.2)
  assert _started(drive.step(30))
  drive.step(60, prob=0.0)              # 다 옮김
  drive.road(2.6)
  drive.step(60, prob=0.0)
  drive.nav.xDistToTurn = 200.0
  drive.road(5.2)
  assert not _started(drive.step(60, prob=0.0))
  drive.nav.atcType = 'none'
  drive.step(5)
  assert not drive.h._k9_exit_used and not drive.h._k9_exit_last


def test_not_in_the_last_lane_means_no_move_and_no_pull(drive):
  drive.road(8.0, right_lane=True)
  drive.step(60)
  drive.cs.rightLaneLine = 10           # 점선이어도
  out = _fork(drive) + drive.step(60)
  drive.nav.xDistToTurn = 200.0
  out += drive.step(60)
  assert all(x[0] == S.off and x[2] == log.Desire.none for x in out)     # 오른쪽으로 끄는 지시도 없음


@pytest.mark.parametrize('kind', ['fork left', 'atc left', 'atc right'])
@pytest.mark.parametrize('torque', [0.0, 1.0, -1.0])
def test_other_route_moves_are_gone(drive, kind, torque):
  drive.road(8.0, right_lane=True)
  drive.cs.leftLaneLine = drive.cs.rightLaneLine = 10
  drive.step(60)
  drive.cs.steeringTorque, drive.cs.steeringPressed = torque, torque != 0
  out = _fork(drive, 300.0, kind) + drive.step(100)
  assert all(x[0] == S.off for x in out)


@pytest.mark.parametrize('kind', ['none', 'fork right', 'fork left', 'atc left', 'atc right', 'fork right prepare'])
@pytest.mark.parametrize('left', [True, False])
def test_driver_blinker_changes_lane_on_every_route(drive, kind, left):
  drive.road(8.0, right_lane=True)
  drive.cs.leftLaneLine = drive.cs.rightLaneLine = 10
  drive.step(60)
  _fork(drive, 400.0, kind)
  drive.cs.leftBlinker, drive.cs.rightBlinker = left, not left
  out = drive.step(20)
  assert _started(out)
  assert drive.h.lane_change_direction == (log.LaneChangeDirection.left if left else log.LaneChangeDirection.right)


def test_blinker_still_waits_for_a_car_beside(drive):
  drive.road(8.0, right_lane=True)
  drive.cs.rightLaneLine = 10
  drive.cs.rightBlindspot = True
  drive.step(60)
  drive.cs.rightBlinker = True
  assert not _started(drive.step(40))


def test_exit_waits_for_a_car_then_goes(drive):
  _fork(drive)
  drive.cs.rightBlindspot = True
  drive.nav.xDistToTurn = 240.0
  drive.road(5.2)
  assert not _started(drive.step(100))
  drive.cs.rightBlindspot = False
  assert _started(drive.step(60))


def test_push_back_ends_it_for_this_fork(drive):
  """07:32 여수: 한 번 막았는데 14초 뒤 또 옮기려 했음."""
  _fork(drive)
  drive.nav.xDistToTurn = 240.0
  drive.road(5.2)
  assert _started(drive.step(30))
  drive.cs.steeringTorque, drive.cs.steeringPressed = 1.0, True
  assert drive.step(5)[-1][0] == S.off
  drive.cs.steeringTorque, drive.cs.steeringPressed = 0.0, False
  assert not _started(drive.step(300))


def test_left_blinker_opts_out_of_the_right_exit(drive):
  _fork(drive)
  drive.cs.leftBlinker = True
  drive.cs.leftBlindspot = True         # 왼쪽도 아직 못 옮김
  drive.step(10)
  drive.cs.leftBlinker = drive.cs.leftBlindspot = False
  drive.step(10)
  drive.nav.xDistToTurn = 200.0
  drive.road(5.2)
  assert not _started(drive.step(60))


def test_everything_else_is_forced_off_whatever_is_stored(drive):
  h = drive.h
  off = ('k9NooMode', 'k9MergeMode', 'k9MergeYieldMode', 'k9CityLanePrep', 'k9AtcLeftAuto', 'k9ExitHugMode', 'k9CenterPassMode', 'k9PassLaneMin')
  kept = ('k9LeadAvoidMode', 'k9OvertakeAccel', 'k9OvertakeFast', 'k9OvertakeLever', 'k9OvertakeBusBlock')
  for k in off + kept:
    setattr(h, k, 4)
  h._k9_exit_only()
  assert not any(getattr(h, k) for k in off) and all(getattr(h, k) == (1 if k == 'k9OvertakeLever' else 4) for k in kept)      # 추월·복귀는 남김(12-26 밤)


def test_params_path_calls_it(monkeypatch):
  class P:
    def get_int(self, k): return 0 if k in ("K9AutoBlinker",) else 2
    def get_bool(self, k): return False
    def get_float(self, k): return 0.0
    def get(self, k, *a, **kw): return None
  h = dh.DesireHelper()
  h.params, h.frame = P(), 0
  h._update_params_periodic()
  assert h.k9NooMode == h.k9CenterPassMode == 0 and h.k9LeadAvoidMode == 2 and h.k9BlinkerChange == 1


@pytest.mark.parametrize('kind', ['fork right', 'fork left', 'atc left', 'atc right', 'none'])
@pytest.mark.parametrize('line', [11, 21])
@pytest.mark.parametrize('left', [True, False])
def test_blinker_alone_never_crosses_a_solid_line(drive, kind, line, left):
  """교차검증(12-26): 경로 안내가 있을 때 깜빡이만 켜도 중앙선·실선을 넘던 것."""
  drive.road(8.0, right_lane=True)
  drive.cs.leftLaneLine = drive.cs.rightLaneLine = line
  drive.nav.nRoadLimitSpeed = 100       # 시내 실선 규칙(K9CitySolidCross)이 아닌 길
  drive.step(60)
  _fork(drive, 190.0, kind)
  drive.cs.leftBlinker, drive.cs.rightBlinker = left, not left
  assert not _started(drive.step(80))


def test_blinker_with_an_open_exit_still_enters(drive):
  _fork(drive)
  drive.cs.rightBlinker = True
  assert _enter(drive)


def test_next_fork_right_after_the_first(drive):
  _fork(drive)
  assert _enter(drive)
  drive.step(60, prob=0.0)
  drive.road(2.6)
  drive.step(60, prob=0.0)
  drive.nav.xDistToTurn = 20.0
  drive.step(5, prob=0.0)
  drive.nav.atcType, drive.nav.xDistToTurn = 'fork right prepare', 1200.0
  drive.step(20, prob=0.0)
  _fork(drive)
  assert _enter(drive)


def test_left_then_right_blinker_brings_the_exit_back(drive):
  _fork(drive)
  drive.cs.leftBlindspot = True
  drive.cs.leftBlinker = True
  drive.step(10)
  drive.cs.leftBlinker = False
  drive.step(5)
  drive.cs.rightBlinker = True
  drive.step(10)
  drive.cs.rightBlinker = False
  drive.step(5)
  assert _enter(drive)


def test_lost_outer_line_does_not_make_a_middle_lane_the_last(drive):
  drive.road(8.6)                       # 바깥 선만 안 보임, 도로 끝은 두 차로 밖
  drive.nav.atcType, drive.nav.xDistToTurn = 'fork right prepare', 750.0
  drive.step(60)
  assert not drive.h._k9_exit_last
  drive.cs.rightLaneLine = 10
  drive.road(8.0, right_lane=True)
  assert not _started(_fork(drive) + drive.step(60))


def test_last_lane_far_away_does_not_count(drive):
  drive.nav.atcType, drive.nav.xDistToTurn = 'fork right prepare', 2900.0
  drive.step(60)
  drive.road(8.0, right_lane=True)
  drive.cs.rightLaneLine = 10
  drive.step(40)
  assert not _started(_fork(drive) + drive.step(60))


def test_dashed_exit_line(drive):
  _fork(drive)
  drive.cs.rightLaneLine = 10
  assert _enter(drive)


@pytest.mark.parametrize('glitch', [0.0, 420.0])
def test_distance_glitch_does_not_allow_a_second_start(drive, glitch):
  _fork(drive)
  assert _enter(drive, 240.0)
  drive.step(60, prob=0.0)
  drive.road(2.6)
  drive.step(60, prob=0.0)
  drive.nav.xDistToTurn = glitch
  drive.step(2, prob=0.0)
  drive.nav.xDistToTurn = 200.0
  drive.step(30, prob=0.0)
  drive.road(5.2)
  assert drive.h._k9_exit_used and not _started(drive.step(60, prob=0.0))


# ---- 12-26 밤 "자동추월기능은 남겨놔 자동복귀하고": 왼쪽 깜빡이 = 추월, 오른쪽 깜빡이 = 복귀 ----
def _overtake(drive, prompt, left=None, frames=200, blind=False):
  h = drive.h
  h.k9LeadAvoidMode, h.k9OvertakeLever, h.k9OvertakeFast, h.k9OvertakeBusBlock = 4, 1, 1, 0
  h._k9_exit_only()
  drive.nav.nRoadLimitSpeed = 110
  drive.cs.vEgo = 25.0
  drive.nav.xTurnInfo, drive.nav.vTurnSpeed, drive.cs.vCruise = -1, 0, 100.0
  drive.cs.leftLaneLine = drive.cs.rightLaneLine = 0       # 실차 점선 값(로그 0000020b)
  drive.road(8.0, right_lane=True)
  drive.step(60)
  h.k9Prompt = prompt
  if left is not None:
    drive.cs.leftBlinker, drive.cs.rightBlinker = left, not left
  drive.cs.leftBlindspot = drive.cs.rightBlindspot = blind
  out = []
  for _ in range(frames):
    h.k9Prompt, h._k9_prompt_frames = prompt, 20
    if prompt.startswith('return:') and h.lane_change_state == S.off:      # 추월을 마치고 복귀를 묻는 중
      h.k9_lead_avoid.ret = dict(dir='laneLeft', phase='returning', gap=-90.0, vlead=20.0, wait=0.0, moved=False, t=5.0)
      h.k9_lead_avoid.pending, h.k9_lead_avoid.pending_t = 'laneRight', 0.0
    out += drive.step(1)
  return out


def test_overtake_does_not_start_without_blinker(drive):
  assert not _started(_overtake(drive, 'slow:laneLeft', frames=400))


def test_return_starts_by_itself_after_five_seconds(drive):
  assert not _started(_overtake(drive, 'return:laneRight', frames=95))
  assert _started(_overtake(drive, 'return:laneRight', frames=130)) and 'K9NOOP:R' in drive.h.desireLog


def _marks(drive, color, n, **road):
  drive.nav.nRoadLimitSpeed, drive.cs.vEgo = road.get('limit', 80), road.get('v', 25.0)
  drive.nav.xTurnInfo, drive.nav.vTurnSpeed, drive.cs.vCruise = -1, 0, 100.0
  drive.cs.leftLaneLine = road.get('line', 1)
  drive.road(8.0, right_lane=True)
  drive.color = color
  for _ in range(n):
    ns = int((drive.now + 0.05) * 1e9)
    drive.h.k9_color.marks = {'left': {'type': ('solid', ns + 10 ** 9), 'color': (color, ns + 10 ** 9)}} if color else None
    drive.step(1)


def _lamp(drive, color, n=100, **road):
  drive.cs.leftBlinker = True
  out = []
  for _ in range(n):
    ns = int((drive.now + 0.05) * 1e9)
    drive.h.k9_color.marks = {'left': {'type': ('solid', ns + 10 ** 9), 'color': (color, ns + 10 ** 9)}} if color else None
    out += drive.step(1)
  return out


@pytest.mark.parametrize('color,road,want', [
  ('white', dict(limit=80), True),                # 80 국도, 흰 실선
  ('white', dict(limit=110), True),               # 고속도로, 흰 실선
  (None, dict(limit=110), True),                  # 고속도로: 색을 못 읽어도
  (None, dict(limit=80), False),                  # 국도에서 색을 모르면 안 함
  ('yellow', dict(limit=80), False),              # 노란 중앙선
  ('yellow', dict(limit=110), False),
  ('yellow', dict(limit=80, line=0), False),      # 점선으로 읽혀도 노랑이면 안 함
  ('white', dict(limit=60), False),               # 80 미만
])
def test_left_blinker_crosses_a_white_solid_line(drive, color, road, want):
  """12-27 진욱님 "고속도로나 80이상도로 실선이어도 추월해"."""
  drive.h.k9LeadAvoidMode, drive.h.k9OvertakeLever = 4, 1
  drive.h._k9_exit_only()
  _marks(drive, color, 90, **road)
  assert not _started(drive.step(5)) and 'K9AV:ERR' not in drive.h.k9AvoidLog
  assert _started(_lamp(drive, color)) == want


def test_solid_line_is_not_crossed_after_yellow_was_seen(drive):
  drive.h.k9LeadAvoidMode, drive.h.k9OvertakeLever = 4, 1
  drive.h._k9_exit_only()
  _marks(drive, 'yellow', 40)
  _marks(drive, 'white', 60)
  assert not _started(_lamp(drive, 'white', 60))


def test_solid_line_needs_a_lane_a_clear_side_and_no_tunnel(drive):
  h = drive.h
  h.k9LeadAvoidMode, h.k9OvertakeLever = 4, 1
  h._k9_exit_only()
  _marks(drive, 'white', 90)
  drive.cs.leftBlindspot = True
  assert not _started(_lamp(drive, 'white'))
  drive.cs.leftBlindspot = drive.cs.leftBlinker = False
  _marks(drive, 'white', 90)
  drive.nav.k9Tunnel = True
  assert not _started(_lamp(drive, 'white'))
  drive.nav.k9Tunnel = drive.cs.leftBlinker = False
  drive.road(8.0, left=False, right_lane=True)             # 왼쪽은 중앙분리대
  drive.step(90)
  assert not _started(_lamp(drive, 'white'))


def test_left_blinker_starts_the_overtake(drive):
  out = _overtake(drive, 'slow:laneLeft', left=True)
  assert _started(out) and drive.h.lane_change_direction != log.LaneChangeDirection.right


def test_right_blinker_starts_the_return(drive):
  assert _started(_overtake(drive, 'return:laneRight', left=False))


@pytest.mark.parametrize('prompt,left', [('slow:laneLeft', True), ('return:laneRight', False)])
def test_overtake_waits_for_a_car_beside(drive, prompt, left):
  assert not _started(_overtake(drive, prompt, left=left, blind=True))


def test_never_dodges_a_stopped_car_by_itself(drive):
  assert not _started(_overtake(drive, 'stopped:laneLeft', frames=400))


def test_blinker_without_a_slow_lead_is_a_plain_lane_change(drive):
  drive.h.k9LeadAvoidMode, drive.h.k9OvertakeLever = 4, 1
  drive.h._k9_exit_only()
  drive.road(8.0, right_lane=True)
  drive.cs.leftLaneLine = drive.cs.rightLaneLine = 10
  drive.step(60)
  drive.cs.leftBlinker = True
  assert _started(drive.step(20))


@pytest.mark.parametrize('mode', [3, 4])
def test_a_stored_lever_setting_of_zero_still_needs_a_blinker(drive, mode):
  h = drive.h
  h.k9LeadAvoidMode, h.k9OvertakeLever = mode, 0
  h._k9_exit_only()
  assert h.k9OvertakeLever == 1
  h._k9_exit_only = lambda: None
  drive.nav.nRoadLimitSpeed, drive.cs.vEgo = 110, 25.0
  drive.cs.leftLaneLine = drive.cs.rightLaneLine = 0
  drive.road(8.0, right_lane=True)
  drive.step(60)
  out = []
  for _ in range(400):
    h.k9Prompt, h._k9_prompt_frames = 'slow:laneLeft', 20
    out += drive.step(1)
  assert not _started(out)


@pytest.mark.parametrize('left', [True, False])
def test_held_blinker_changes_lane_even_behind_a_same_speed_car(drive, left):
  """교차검증(12-26): 제한 110에서 옆 차로 30m 앞에 같은 속도 차가 있으면 깜빡이를 켜도 끝없이 안 옮기던 것."""
  lead = dict(status=True, dRel=30.0, vRel=0.0, vLead=27.8, yRel=3.6 if left else -3.6, modelProb=0.0)
  setattr(drive.radar, 'leadLeft' if left else 'leadRight', lead)
  drive.nav.nRoadLimitSpeed, drive.cs.vEgo = 110, 27.8
  drive.cs.leftLaneLine = drive.cs.rightLaneLine = 0
  drive.road(8.0, right_lane=True)
  drive.step(60)
  if not left and drive.h.k9LeadAvoidMode:
    drive.h.k9_lead_avoid.ret = dict(dir='laneLeft', phase='passing', gap=-80.0, wait=0.0, moved=False, t=0.0)
  drive.cs.leftBlinker, drive.cs.rightBlinker = left, not left
  assert _started(drive.step(90))


def test_right_blinker_with_a_pending_return_still_enters_the_exit(drive):
  drive.cs.leftLaneLine = drive.cs.rightLaneLine = 11
  _fork(drive)
  drive.h._k9_return_wait = type(drive.h)._k9_return_wait.__get__(drive.h)
  drive.h.k9_lead_avoid.ret = dict(dir='laneLeft', phase='passing', gap=-80.0, wait=0.0, moved=False, t=0.0)
  drive.cs.rightBlinker = True
  assert _enter(drive)


@pytest.mark.parametrize('left', [True, False])
@pytest.mark.parametrize('blind', [True, False])
def test_blinker_change_stops_when_a_car_appears_before_the_line(drive, left, blind):
  drive.road(8.0, right_lane=True)
  drive.cs.leftLaneLine = drive.cs.rightLaneLine = 0
  drive.step(60)
  drive.cs.leftBlinker, drive.cs.rightBlinker = left, not left
  out = []
  while not _started(out):
    out = drive.step(1)
    assert 'K9NOOP' not in drive.h.desireLog                  # 직접 켠 것에는 '차로를 옮깁니다' 알림 없음
    assert drive.now < 40
  setattr(drive.cs, 'leftBlindspot' if left else 'rightBlindspot', blind)
  assert (drive.step(15)[-1][0] != S.laneChangeStarting) == blind and 'K9NOOP' not in drive.h.desireLog


def _count_starts(drive, color, sec):
  """차선 변경이 끝나도록 모델 확률을 내려 주며 시작 횟수를 셈."""
  n, prev, t_on = 0, None, 0
  for _ in range(int(sec / 0.05)):
    ns = int((drive.now + 0.05) * 1e9)
    drive.h.k9_color.marks = {'left': {'type': ('solid', ns + 10 ** 9), 'color': (color, ns + 10 ** 9)}}
    st = drive.step(1, prob=0.0 if t_on > 20 else 0.5)[0][0]
    t_on = t_on + 1 if st in (S.laneChangeStarting, S.laneChangeFinishing) else 0
    n += st == S.laneChangeStarting and prev != S.laneChangeStarting
    prev = st
  return n


def test_one_blinker_crosses_only_one_solid_line(drive):
  """재생(12-27, 0000020b 2964초): 실선에서 깜빡이 한 번에 두 차로를 잇따라 옮기려던 것."""
  drive.h.k9LeadAvoidMode, drive.h.k9OvertakeLever = 4, 1
  drive.h._k9_exit_only()
  _marks(drive, 'white', 90, limit=110)
  drive.cs.leftBlinker = True
  assert _count_starts(drive, 'white', 20.0) == 1
  drive.cs.leftBlinker = False
  _count_starts(drive, 'white', 2.0)
  drive.cs.leftBlinker = True
  assert _count_starts(drive, 'white', 6.0) == 1       # 껐다 켜면 다시


def test_overtake_request_on_a_solid_line_starts_at_once(drive):
  """재생(12-27): 추월 요청이 실선에서 시작되지 못해 알림이 0.5초마다 되풀이되던 것."""
  drive.h.k9LeadAvoidMode, drive.h.k9OvertakeLever, drive.h.k9OvertakeBusBlock = 4, 1, 0
  drive.h._k9_exit_only()
  drive.radar.leadOne = dict(status=True, dRel=90.0, vRel=-5.0, vLead=20.0, modelProb=0.95, radar=True, radarTrackId=3)
  _marks(drive, 'white', 90, limit=110)
  assert _started(_lamp(drive, 'white', 40)) and drive.h.k9_lead_avoid.ret['phase'] == 'going'


def test_solid_line_into_a_bus_lane_needs_the_wheel(drive, monkeypatch):
  drive.h.k9LeadAvoidMode, drive.h.k9OvertakeLever, drive.h.k9OvertakeBusBlock = 4, 1, 1
  drive.h._k9_exit_only()
  monkeypatch.setattr(dh, 'k9_navi_side_bus', lambda lane, left: left)
  _marks(drive, 'white', 90, limit=110)
  assert not _started(_lamp(drive, 'white'))
