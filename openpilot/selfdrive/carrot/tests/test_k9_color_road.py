"""K9 80 국도 추월 판단 기록(차선 색): 언제 인정하는지, 그리고 차를 움직이는 어떤 것도 만들지 않는지."""
import json
from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.desire_lib.k9_color_road import ColorRoad

DT = 0.05


def _packet(kind="dashed", color="white", age=0):
  side = {"type": kind, "typeAgeNs": age if kind != "unknown" else None, "color": color, "colorAgeNs": age if color != "unknown" else None}
  return json.dumps({"type": "ccncLaneMarking", "version": 1, "mode": "stripnet", "frameId": 1, "cameraMonoTimeNanos": 1,
                     "left": side, "right": side}).encode()


class Road:
  def __init__(self):
    self.c, self.now = ColorRoad(), 1000.0

  def run(self, sec, kind="dashed", color="white", limit=80, v=20.0, lc=False, onc=False, cross=None, feed=True):
    r = False
    for k in range(round(sec / DT)):
      self.now += DT
      if feed and k % 4 == 0:
        self.c.feed(_packet(kind, color), self.now)
      r = self.c.update(DT, self.now, limit, v, lc, onc, cross)
    return r


def test_needs_12_seconds_of_white_dashed():
  r = Road()
  assert not r.run(11.0) and r.c.state == "W"
  assert r.run(2.0) and r.c.log().startswith("K9OC:OK:")
  for kw, st in (({"color": "yellow"}, "Y"), ({"kind": "solid"}, "S"), ({"v": 10.0}, "V"), ({"lc": True}, "L"), ({"onc": True}, "O"),
                 ({"limit": 60}, ""), ({"limit": 100}, "")):
    r = Road()
    assert r.run(13.0)
    assert not r.run(0.2, **kw) and r.c.state == st, kw
    assert not r.run(5.0)                               # 처음부터 다시 12초


def test_short_unreadable_time_is_tolerated_but_long_is_not():
  r = Road()
  assert r.run(13.0)
  assert not r.run(0.6, "unknown", "unknown")           # 못 읽는 동안은 인정하지 않음
  assert r.run(0.5)                                     # 다시 읽으면 이어서
  assert not r.run(2.0, "unknown", "unknown") and not r.run(5.0)
  s = Road()
  assert s.run(13.0)
  assert not s.run(3.0, feed=False) and s.c.t == 0.0    # 인식 프로그램이 멈추면(옛 값 0.5초 뒤 만료) 인정 안 함


def test_intersection_ahead_blocks():
  r = Road()
  assert not r.run(13.0, cross=300.0) and r.c.state == "X"
  assert r.run(0.5, cross=900.0) and r.run(0.5)


def test_bad_packet_is_dropped():
  r = Road()
  r.run(13.0)
  r.c.feed(b"not json", r.now + 0.01)
  assert not r.c.update(DT, r.now + 0.02, 80, 20.0, False, False) and r.c.state == "N"


def _helper(color_mode, monkeypatch, gap=True):
  """실제 판단 함수(_k9_lead_avoid → _k9_avoid_auto)를 80 국도·느린 앞차 장면으로 돌림."""
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  now = [1000.0]
  monkeypatch.setattr(dh.time, "monotonic", lambda: now[0])
  d = dh.DesireHelper()
  d.k9LeadAvoidMode, d.k9OvertakeFast, d.k9OvertakeColor, d.k9AutoBlinker = 4, 1, color_mode, 1
  for s in (d.left, d.right):
    s.lane_change_available = s.lane_change_available_geom = s.lane_available = True
    s.side_object_detected, s.bsd_hold_counter = False, 0
    s.lane_line_info_mod = s.lane_line_info_raw = 0
    s.lane_exist_count.counter = 100
  cs = NS(vEgo=75 / 3.6, vCruise=80.0, leftBlindspot=False, rightBlindspot=False, steeringPressed=False, brakePressed=False,
          leftBlinker=False, rightBlinker=False, steeringTorque=0.0, canValid=True, vehicleNaviControlledAccessRoad=False)
  cm = NS(nRoadLimitSpeed=80, xDistToTurn=0, xTurnInfo=-1, vTurnSpeed=200, atcType="none")
  lead = NS(status=True, dRel=50.0, vLead=45 / 3.6, modelProb=0.95, aLeadK=0.0, radar=True, radarTrackId=3)
  rs = NS(leadOne=lead, leadsLeft=[], leadsRight=[])
  monkeypatch.setattr(dh, "target_gap_clear", lambda *a: gap)
  out = {"go": 0, "remote": 0, "prompt": 0, "pre": 0, "err": 0}
  for k in range(int(30 / DT)):
    now[0] += DT
    if k % 4 == 0:
      d.k9_color.feed(_packet(), now[0])
    d.k9_left_mark.update(DT, dh.k9_marking.current(d.k9_color.marks, 'left', int(now[0] * 1e9))[1])      # 차에서는 update()가 부름
    d._k9_lead_avoid(cs, cm, rs, True, False)
    r = d._k9_avoid_auto(cs, cm, rs, True)
    out["go"] += d._k9_color_go > 0
    out["remote"] += r is not None
    out["prompt"] += d._k9_prompt_frames > 0
    out["pre"] += d._k9_bl_pre != dh.BLINKER_NONE
    out["err"] += "ERR" in d.k9AvoidLog
  return out


def test_records_only_and_never_acts(monkeypatch):
  on, off = _helper(1, monkeypatch), _helper(0, monkeypatch)
  assert on["err"] == off["err"] == 0
  assert on["go"] >= 30 and off["go"] == 0              # 기록에는 '여기서 추월했을 것'이 남음
  assert _helper(1, monkeypatch, gap=False)["go"] == 0  # 옮길 차로 앞 간격이 모자라면 기록하지 않음
  for o in (on, off):                                   # 켜든 끄든 요청·알림·깜빡이는 없음
    assert o["remote"] == 0 or o["pre"] > 0
    assert o["prompt"] > 0                              # 12-27 진욱님: 왼쪽 선이 흰색인 80 국도에서도 추월을 권함(옮기는 것은 깜빡이를 켤 때만)


def test_state_does_not_carry_over(monkeypatch):
  """고속도로에 들어서거나 핸들 보조가 꺼지면 기록 상태와 쉬는 시간이 모두 비워짐."""
  import openpilot.selfdrive.controls.lib.desire_helper as dh
  d = dh.DesireHelper()
  d.k9OvertakeColor = 1
  d.k9_color.t, d.k9_color.state, d._k9_color_go = 13.0, "OK", 10
  d._k9_color_judge.cooldown = 30.0
  d._k9_color_record(None, None, None, True)
  assert d.k9_color.log() == "" and d._k9_color_go == 0 and d._k9_color_judge.cooldown == 0.0
  d.k9_color.t, d.k9_color.state = 13.0, "OK"
  d._k9_color_record(None, None, None, False)             # 자료가 이상해 오류가 나도 옛 상태를 남기지 않음
  assert d.k9_color.log() == ""
