"""K9ExitEarly 3(12-26 순천IC·신대교차로): 나가는 차로가 열렸으면 실선으로 읽혀도 오른쪽 분기에 스스로 들어감."""
import inspect
from types import SimpleNamespace as NS

import pytest

import openpilot.selfdrive.controls.lib.desire_helper as dh
from openpilot.selfdrive.carrot.k9_noo import FORK_POINT_M, TwoExit

R, L = dh.BLINKER_RIGHT, dh.BLINKER_LEFT


def _radar(right=()):
  err = NS(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False)
  none = NS(status=False, dRel=0.0, vRel=0.0, vLead=0.0, yRel=0.0)
  return NS(radarErrors=err, leadsLeft=[], leadsRight=list(right), leadLeft=none, leadRight=none)


def _model(edge=5.0, prob=0.9, std=0.5):
  xs = [float(i * 5) for i in range(33)]
  line = lambda y: NS(x=xs, y=[y] * 33)
  return NS(laneLines=[line(-5.0), line(-1.7), line(1.5), line(5.0)], roadEdges=[line(-6.0), line(edge)],
            laneLineProbs=[prob] * 4, roadEdgeStds=[std] * 2)


def _obj(d, y, v, v_ego=17.0):
  return NS(status=True, dRel=d, yRel=y, vRel=v - v_ego, vLead=v)


def _run(n=6, raw=1, used=False, model_edge=5.0, mode=3, dist=95.0, edge=3.4, opened=True, lamp=R, atc="fork right", own=True, radar=None, obj=False, hold=0, blind=False,
         torque=0.0, v=17.0, **cs):
  h = NS(k9ExitEarly=mode, atc_type=atc, k9_exit_open=opened, _k9_exit_solid_n=0, _k9_exit_far_n=0, _k9_exit_seen=False, _k9_exit_used=used, _k9_exit_far_gap=dh.DesireHelper._k9_exit_far_gap,
         _k9_exit_car=dh.DesireHelper._k9_exit_car)
  side = NS(lane_line_info_raw=raw, dist_to_edge=edge, side_object_detected=obj, bsd_hold_counter=hold)
  car = NS(rightBlindspot=blind, steeringPressed=torque != 0, steeringTorque=torque, vEgo=v, **cs)
  out = False
  for _ in range(n):
    out = dh.DesireHelper._k9_exit_solid_ok(h, car, NS(xDistToTurn=dist), radar or _radar(), _model(model_edge), side, lamp, v, own)
  return out


def test_opens_after_a_short_wait():
  assert _run()
  assert not _run(n=2)


@pytest.mark.parametrize("cs", [dict(gasPressed=True), dict(cruiseCancelState=True), dict(gasPressed=True, cruiseCancelState=True)])
def test_pedal_and_cruise_do_not_matter(cs):
  assert _run(**cs)


@pytest.mark.parametrize("kw", [dict(mode=2), dict(dist=300.0), dict(dist=50.0), dict(edge=2.8), dict(opened=False), dict(lamp=L, atc="fork left"),
                                dict(atc="fork right prepare"), dict(atc="fork right canceled"), dict(own=False), dict(obj=True), dict(hold=3),
                                dict(blind=True), dict(torque=200.0), dict(v=7.0),
                                dict(raw=0), dict(raw=2), dict(raw=20), dict(used=True), dict(edge=6.0), dict(model_edge=3.5), dict(model_edge=9.0)])
def test_blocked(kw):
  assert not _run(**kw)


def test_white_solid_variant():
  assert _run(raw=11)


def test_car_or_unknown_object_in_front_blocks():
  assert not _run(radar=_radar([_obj(10.0, -3.2, 0.0)]))
  assert not _run(radar=_radar([_obj(8.0, -3.2, 15.0)]))


def test_same_car_that_would_abort_also_blocks_the_start():
  assert not _run(radar=_radar([_obj(12.0, -3.2, 17.0)]))


def test_unsure_picture_blocks():
  assert dh.DesireHelper._k9_exit_far_gap(_model(), True)
  assert not dh.DesireHelper._k9_exit_far_gap(_model(prob=0.3), True)
  assert not dh.DesireHelper._k9_exit_far_gap(_model(std=0.9), True)


def test_abort_only_for_blindspot_or_car_running_beside():
  f = dh.DesireHelper._k9_exit_car
  car = lambda b=False: NS(rightBlindspot=b, vEgo=17.0)
  assert f(car(True), _radar())
  assert f(car(), _radar([_obj(3.0, -3.0, 16.0)]))
  assert not f(car(), _radar([_obj(3.0, -4.0, 0.0)]))      # 서 있는 가드레일
  assert not f(car(), _radar([_obj(40.0, -3.0, 16.0)]))
  assert f(car(), NS())                                     # 자료 이상이면 멈춤 쪽


def _two(seq, oks=(4, 5), n=5, own=True, left_s=9.0):
  t, out = TwoExit(), []
  for room, raw, sec in seq:
    for _ in range(int(sec * 20)):
      t.update(0.05, list(oks), n, own, room, raw, False, left_s)
      out.append((t.on, t.wait))
  return t, out


def test_two_exit_lanes_dashed_stays():
  t, out = _two([(1.5, 1, 2.0), (3.2, 1, 1.4), (4.2, 0, 1.0)])   # 로그 0000020d 3850초: 선 종류가 1.4초 늦게 점선으로
  assert out[45] == (False, True) and t.on
  t, _ = _two([(1.5, 1, 2.0), (3.2, 1, 1.0), (4.2, 0, 1.5), (4.0, 1, 2.0)])
  assert t.on                                              # 점선이 1초 넘게 이어진 뒤 분기 코앞 실선은 그대로


def test_two_exit_lanes_solid_goes_in():
  t, out = _two([(1.5, 1, 2.0), (3.5, 1, 2.5)])            # 본선|출구 실선 → 최대 2초 뒤 원래대로 들어감
  assert not t.on and not t.wait and not any(on for on, _ in out)
  t, _ = _two([(1.5, 1, 2.0), (3.5, 0, 0.3), (3.5, 1, 0.5)])
  assert not t.on                                          # 점선이 잠깐 스친 것


@pytest.mark.parametrize("kw", [dict(oks=(5,)), dict(oks=(4,)), dict(own=False), dict(oks=(1, 2), n=2)])
def test_two_exit_needs_the_picture(kw):
  t, out = _two([(1.5, 0, 2.0), (3.5, 0, 1.0)], **kw)
  assert not any(on or w for on, w in out)


def test_two_exit_needs_last_lane_first_and_no_wait_when_close():
  assert not _two([(3.5, 0, 3.0)])[0].on                   # 처음부터 오른쪽에 차로가 있었으면 몇 번째인지 모름
  assert not any(w for _, w in _two([(1.5, 1, 2.0), (3.5, 1, 1.0)], left_s=4.0)[1])


def test_two_exit_releases_when_a_second_lane_opens():
  t, _ = _two([(1.5, 1, 2.0), (3.5, 0, 1.5), (7.0, 0, 0.5)])
  assert not t.on                                          # 오른쪽에 두 차로 = 아직 본선


def _helper(dist, oks_pic=True, room=1.5, raw=1, cam=0):
  h = dh.DesireHelper.__new__(dh.DesireHelper)
  h.k9NooNavi, h.atc_type, h._k9_v, h.lane_change_state = 1, "fork right", 18.0, dh.LaneChangeState.preLaneChange
  h.k9_two_exit, h._k9_two_blank, h._k9_two_pic = TwoExit(), 0, ([], 0, False)
  h.k9_cam_lane = NS(known=lambda: cam)
  h.right = NS(lane_line_info_raw=raw)
  h.k9_navi_lane = NS(visible=True, count=5, distanceM=int(dist), currentLane=1, available=[0, 0, 0, 16, 16],
                      turnInfo=[8, 8, 8, 16, 16], etcInfo=[0] * 5)
  return h


def _feed(h, dist, room, raw, sec):
  h.right.lane_line_info_raw = raw
  for i in range(int(sec * 20)):
    pic = h.k9_navi_lane
    if i % 7 == 3:
      h.k9_navi_lane = None                                # 차로 그림은 깜빡임
    h._k9_two_exit_update(NS(xDistToTurn=dist), _model(1.5 + room))
    h.k9_navi_lane = pic


def test_helper_really_runs_and_holds():
  h = _helper(170.0)
  _feed(h, 170.0, 1.5, 1, 2.0)
  assert h.k9_two_exit.none_t > 1.5                        # 오류가 조용히 묻히지 않는지(값이 실제로 쌓임)
  _feed(h, 170.0, 3.5, 0, 0.5)
  assert h.k9_two_exit.on
  h.atc_type = "none"
  h._k9_two_exit_update(NS(xDistToTurn=170.0), _model())
  assert not h.k9_two_exit.on


def test_helper_camera_says_not_an_exit_lane():
  h = _helper(170.0, cam=2)
  _feed(h, 170.0, 1.5, 1, 2.0)
  _feed(h, 170.0, 3.5, 0, 0.5)
  assert not h.k9_two_exit.on and not h.k9_two_exit.wait


def test_wired_in():
  src = inspect.getsource(dh.DesireHelper.update)
  assert "self._k9_city_solid or self._k9_exit_solid) and side_clear_without_line" in src
  assert "not self._k9_city_solid and not self._k9_exit_solid" in src
  assert 'self._k9_yield_own, self._k9_yield_bad, self._k9_avoid_own = "R", 0, False' in src
  assert "self._k9_two_exit_update(carrotMan, modeldata)" in src
  assert FORK_POINT_M == 180.0
  assert src.index("self._k9_exit_track(carrotMan, modeldata)") < src.index("self._update_atc_blinker(carrotMan") < src.index("self._k9_exit_solid_ok(")
  assert "self.atc_active = 2            # 스스로" in src
  assert "not (carstate.leftBlinker if target_left else carstate.rightBlinker) and float(" in src
