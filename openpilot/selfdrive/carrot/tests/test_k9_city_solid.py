"""K9(12-20) 시내 경로 차로 옮기기 실선 넘기(K9CitySolidCross) 판단."""
from types import SimpleNamespace as N

from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.carrot.k9_noo_moves import NooMoves


def lead(d, y, v_kph):
  return N(dRel=d, yRel=y, vLead=v_kph / 3.6)


def fake(mode=1, tracks=(), mv=None):
  return N(k9CitySolidCross=mode, _k9_city_left_traffic_t=0.0, k9_live_tracks=N(points=list(tracks)), _k9_mv=mv)


def call(o, left=False, lim=50, v_kph=40, sdi="", side=None, bsd=False, leads_left=(), front=True, xpos=(0.0, 0.0, 0.0, 300)):
  side = side or N(lane_available=True, edge_available=False, side_object_detected=False, bsd_hold_counter=0)
  cs = N(leftBlindspot=bsd, rightBlindspot=bsd)
  cm = N(nRoadLimitSpeed=lim, szSdiDescr=sdi, xPosLat=xpos[0], xPosLon=xpos[1], xPosAngle=xpos[2], xDistToTurn=xpos[3])
  rs = N(leadsLeft=list(leads_left), leadsRight=[], leadOne=N(status=False), leadTwo=N(status=False))
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  saved = dh.target_front_clear
  dh.target_front_clear = lambda radarState, left: front
  try:
    return DesireHelper._k9_city_solid_ok(o, cs, cm, rs, side, left, v_kph / 3.6)
  finally:
    dh.target_front_clear = saved


def test_right_city_crosses_solid_unless_blocked():
  assert call(fake())                                   # 시내 오른쪽: 거리 상관없이 넘어감
  assert not call(fake(mode=0))                         # 설정 끔
  assert not call(fake(), lim=80)                       # 시내 아님(제한 80)
  assert not call(fake(), v_kph=75)                     # 시속 70 이상
  assert call(fake(), lim=0)                            # 제한속도 모름 + 저속은 시내로 봄
  assert not call(fake(), sdi="버스전용차로구간")         # 티맵 버스차로 안내
  assert not call(fake(), bsd=True)
  assert not call(fake(), front=False)
  assert not call(fake(), side=N(lane_available=False, edge_available=False, side_object_detected=False, bsd_hold_counter=0))
  assert not call(fake(), side=N(lane_available=True, edge_available=False, side_object_detected=True, bsd_hold_counter=0))


def test_left_needs_no_oncoming_and_same_direction_evidence():
  assert not call(fake(), left=True)                    # 왼쪽 증거 없음 → 중앙선일 수 있어 안 넘음
  o = fake()
  assert call(o, left=True, leads_left=[lead(30, 3.4, 45)])          # 왼쪽 차로를 같은 방향으로 달리는 차
  assert call(o, left=True)                                          # 6초 동안 기억
  o = fake(tracks=[lead(60, 3.0, -40)])
  assert not call(o, left=True, leads_left=[lead(30, 3.4, 45)])      # 마주 오는 차 있으면 안 넘음
  o = fake(tracks=[])
  o.k9_live_tracks = None
  assert not call(o, left=True, leads_left=[lead(30, 3.4, 45)])      # 레이더 전체 목록 없으면 안 넘음
  m = NooMoves()
  m.note_start(35.0, 126.5, 90.0, 'L', 300.0)
  assert m.note_end(True)
  assert call(fake(mv=m), left=True, xpos=(35.0, 126.5, 90.0, 300))  # 전에 그곳에서 왼쪽으로 옮긴 기억


# --- 티맵 차로 안내 연동 ---
from types import SimpleNamespace as _NS
from openpilot.selfdrive.controls.lib.desire_helper import k9_navi_lane_verdict


def _lane(cur, turn, avail, etc, visible=True):
  return _NS(visible=visible, count=len(turn), currentLane=cur, turnInfo=turn, available=avail, etcInfo=etc)


def test_navi_none_when_missing():
  assert k9_navi_lane_verdict(None, True) is None
  assert k9_navi_lane_verdict(_lane(-1, [8, 8], [8, 8], [0, 0]), True) is None
  assert k9_navi_lane_verdict(_lane(1, [8, 8], [8, 8], [0, 0], visible=False), False) is None


def test_navi_move_when_current_lane_not_on_route():
  # 3차로에 있는데 경로는 1·2차로(직진) -> 왼쪽으로 넘어감, 오른쪽은 안 됨
  ln = _lane(3, [8, 8, 16], [8, 8, 0], [0, 0, 2])
  assert k9_navi_lane_verdict(ln, True) is True
  ln2 = _lane(2, [8, 8, 16], [8, 8, 0], [0, 0, 2])
  assert k9_navi_lane_verdict(ln2, False) is False


def test_navi_block_bus_lane_and_edge():
  ln = _lane(2, [8, 8, 8], [8, 8, 8], [0x40, 0, 0])
  assert k9_navi_lane_verdict(ln, True) is False   # 왼쪽이 버스차로 표시
  assert k9_navi_lane_verdict(_lane(1, [8, 8], [8, 8], [0, 0]), True) is False  # 왼쪽에 차로 없음


def test_navi_recommended_side():
  ln = _lane(2, [8, 8, 8], [8, 8, 8], [0, 0, 0x80])
  assert k9_navi_lane_verdict(ln, False) is True
  assert k9_navi_lane_verdict(ln, True) is False
  # 둘 다 경로 차로고 추천 표시 없음: 경로 차로가 더 이어지는 쪽만
  ln2 = _lane(3, [2, 2, 2, 8], [2, 2, 2, 0], [0, 0, 0, 0])
  assert k9_navi_lane_verdict(ln2, True) is True
  assert k9_navi_lane_verdict(ln2, False) is False



def test_navi_overrides_left_evidence_and_blocks():
  o = fake()
  o.k9_navi_trusted = _lane(3, [8, 8, 16], [8, 8, 0], [0, 0, 2])
  assert not call(o, left=True)      # 교차검증(12-21): 티맵 안내만으로는 왼쪽(중앙선 가능) 안 넘음
  o._k9_city_left_traffic_t = 6.0
  assert call(o, left=True)          # 같은 방향 옆 차를 봤으면 넘음
  o._k9_city_left_traffic_t = 0.0
  assert not call(o, left=False)     # 오른쪽은 경로 차로 아님
  o.k9_navi_trusted = _lane(2, [8, 8, 8], [8, 8, 8], [0x40, 0, 0])
  assert not call(o, left=True)      # 버스차로 표시면 안 넘음
  o.k9_live_tracks = N(points=[lead(60, 3.0, -40)])
  o.k9_navi_trusted = _lane(3, [8, 8, 16], [8, 8, 0], [0, 0, 2])
  assert not call(o, left=True)      # 마주 오는 차 있으면 티맵 안내가 있어도 안 넘음


# --- 시내 미리 줄 서기(K9CityLanePrep) ---
from openpilot.selfdrive.controls.lib.desire_helper import k9_navi_lane_prep, DT_MDL


def test_prep_side_from_lane_guidance():
  assert k9_navi_lane_prep(_lane(3, [8, 8, 32], [8, 8, 0], [0, 0, 0])) == 'L'   # 우회전 전용에 갇힘 → 왼쪽
  assert k9_navi_lane_prep(_lane(1, [2, 8, 8, 40], [0, 8, 8, 8], [0, 0, 0, 0])) == 'R'
  assert k9_navi_lane_prep(_lane(2, [8, 8, 8], [8, 8, 8], [0, 0, 0x80])) is None  # 지금 차로도 경로 차로면 그대로
  assert k9_navi_lane_prep(_lane(2, [8, 8, 8], [0x8, 0, 0], [0x40, 0, 0])) is None  # 버스차로뿐이면 안 옮김
  assert k9_navi_lane_prep(None) is None


def _prep_obj(lane, dist=300):
  lane.distanceM = dist
  return N(k9CityLanePrep=1, k9AtcTurnStartDist=700, k9_navi_trusted=lane, atc_done_type="",
           _k9_prep_side=None, _k9_prep_t=0.0, _k9_prep_done_lane=None,
           _k9_prep_reset=lambda: "")


def _prep(o, atc="straight", lim=50, v=40, frames=1):
  cm = N(atcType=atc, nRoadLimitSpeed=lim)
  r = ""
  o._k9_prep_reset = lambda: DesireHelper._k9_prep_reset(o)
  for _ in range(frames):
    r = DesireHelper._k9_city_lane_prep(o, cm, v / 3.6)
  return r


def test_prep_waits_3s_then_requests_atc():
  o = _prep_obj(_lane(3, [8, 8, 32], [8, 8, 0], [0, 0, 0]))
  assert _prep(o, frames=int(2.0 / DT_MDL)) == ""
  assert _prep(o, frames=int(1.5 / DT_MDL)) == "atc left"


def test_prep_blocked_cases():
  lane = _lane(3, [8, 8, 32], [8, 8, 0], [0, 0, 0])
  n = int(4 / DT_MDL)
  assert _prep(_prep_obj(lane), atc="turn right", frames=n) == ""   # 이미 회전 안내 중이면 원래 ATC
  assert _prep(_prep_obj(lane), lim=80, frames=n) == ""             # 시내 아님
  assert _prep(_prep_obj(lane, dist=1500), frames=n) == ""          # 안내 지점이 너무 멀다
  assert _prep(_prep_obj(lane, dist=30), frames=n) == ""            # 교차로 바로 앞
  o = _prep_obj(lane); o.k9CityLanePrep = 0
  assert _prep(o, frames=n) == ""


def test_prep_repeats_after_lane_number_changes():
  lane = _lane(3, [8, 8, 32, 32], [8, 0, 0, 0], [0, 0, 0, 0])
  o = _prep_obj(lane)
  assert _prep(o, frames=int(3.5 / DT_MDL)) == "atc left"
  o.atc_done_type = "atc left"           # 한 차로 옮김 끝
  _prep(o)
  lane.currentLane = 2                   # 티맵 차로 번호가 바뀜(아직 경로 차로 아님)
  _prep(o)
  assert o.atc_done_type == ""           # 다시 옮기기 허용


def test_crosscheck_fixes_12_21():
  # 자동차전용도로·분기는 제외
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  o = fake()
  assert call(o)
  o.atc_type = "fork right"
  assert not call(o)
  o.atc_type = "atc right"
  saved = dh.DesireHelper._controlled_access_road
  dh.DesireHelper._controlled_access_road = staticmethod(lambda cs: True)
  try:
    assert not call(o)
  finally:
    dh.DesireHelper._controlled_access_road = staticmethod(saved)
  # 오른쪽: 도로 가장자리 폭만 있으면 안 넘음, 티맵이 경로 차로라 하면 넘음
  edge_only = N(lane_available=False, edge_available=True, side_object_detected=False, bsd_hold_counter=0)
  assert not call(fake(), side=edge_only)
  o = fake(); o.k9_navi_trusted = _lane(2, [8, 8, 8], [0, 0, 8], [0, 0, 0])
  assert call(o, side=edge_only)


# --- 교차검증(12-21): 티맵 차로 번호는 카메라와 맞을 때만 ---
def _side(last):
  # last=True: 옆 차선 없고 도로 끝 가까움(맨 끝 차로)
  return N(lane_exist_count=N(counter=-5 if last else 30), lane_change_available_geom=not last, dist_to_edge=1.0 if last else 6.0)


def _trust(lane, last_l, last_r, frames):
  o = N(k9_navi_lane=lane, left=_side(last_l), right=_side(last_r), _k9_navi_ok_t=0.0)
  r = None
  for _ in range(frames):
    r = DesireHelper._k9_navi_trust(o)
  return r


def test_navi_trust_needs_camera_agreement():
  n = int(1.2 / DT_MDL)
  ln = _lane(1, [8, 8, 8], [8, 8, 8], [0, 0, 0])
  assert _trust(ln, last_l=False, last_r=True, frames=n) is None     # 티맵 1차로인데 카메라는 맨 오른쪽 → 안 씀
  assert _trust(ln, last_l=True, last_r=False, frames=n) is ln       # 둘 다 맨 왼쪽 → 씀
  mid = _lane(2, [8, 8, 8], [8, 8, 8], [0, 0, 0])
  assert _trust(mid, last_l=False, last_r=False, frames=n) is None   # 가운데 차로 번호는 확인할 수 없어 안 씀
  last = _lane(3, [8, 8, 8], [8, 8, 8], [0, 0, 0])
  assert _trust(last, last_l=False, last_r=True, frames=n) is last   # 맨 오른쪽 둘 다 맞음
  assert _trust(mid, last_l=False, last_r=True, frames=n) is None    # 카메라 맨 끝인데 티맵 가운데 → 안 씀
  assert _trust(mid, last_l=False, last_r=False, frames=int(0.5 / DT_MDL)) is None   # 1초 안 됨
  assert _trust(_lane(4, [8, 8, 8], [8, 8, 8], [0, 0, 0]), False, False, n) is None  # 차로 수보다 큰 번호
