from types import SimpleNamespace as NS

from openpilot.selfdrive.selfdrived.k9_hints import Hints, LaneGone, TurnShort

DT = 0.01


def lane(z, sec, v=8.0, p=0.05, use=True, held=False):
  return any([z.update(DT, use, v, p, held) for _ in range(round(sec / DT))])


def test_lane_gone_needs_time_and_distance():
  assert not lane(LaneGone(), 2.9, v=15.0) and lane(LaneGone(), 3.2, v=15.1)
  assert not lane(LaneGone(), 5.0, v=8.0) and lane(LaneGone(), 6.0, v=8.0)      # 40m 교차로에서는 안 뜸
  assert not lane(LaneGone(), 7.5, v=3.0) and lane(LaneGone(), 8.2, v=3.0)      # 골목
  assert not lane(LaneGone(), 30.0, v=0.2) and not lane(LaneGone(), 30.0, v=20.0) and not lane(LaneGone(), 30.0, p=0.6)
  assert not lane(LaneGone(), 30.0, use=False) and not lane(LaneGone(), 30.0, held=True)
  assert not lane(LaneGone(), 30.0, p=float('nan')) and not lane(LaneGone(), 30.0, v=float('nan'))


def test_lane_gone_tells_once_then_waits():
  z = LaneGone()
  assert lane(z, 8.0)
  lane(z, 4.0)
  assert not lane(z, 100.0)                       # 같은 길에서는 한 번만
  lane(z, 3.0, p=0.9)
  assert lane(z, 8.0)                             # 차선이 돌아왔다가 다시 없어지면


def turn(z, sec, want=0.1, now=0.08, v=4.0, force=-1.0, hand=60.0, use=True):
  return any([z.update(DT, use, v, want, now, force, hand) for _ in range(round(sec / DT))])


def test_turn_short():
  assert not turn(TurnShort(), 0.3) and turn(TurnShort(), 0.5)
  assert turn(TurnShort(), 0.5, want=-0.1, now=-0.08, force=1.0, hand=-60.0)    # 왼쪽도 같음
  for k in (dict(now=0.095), dict(force=-0.5), dict(v=1.0), dict(v=12.0), dict(want=0.02, now=0.01), dict(use=False),
            dict(hand=-120.0), dict(hand=180.0), dict(now=float('nan'))):
    assert not turn(TurnShort(), 2.0, **k), k
  z = TurnShort()
  assert turn(z, 0.5) and turn(z, 1.0)
  turn(z, 1.5)
  assert not turn(z, 4.0) and turn(z, 3.0)        # 8초에 한 번


def test_turn_short_silent_while_unwinding():
  z = TurnShort()
  assert not any([z.update(DT, True, 4.0, 0.12 - i * 0.0005, 0.6 * (0.12 - i * 0.0005), -1.0, 60.0) for i in range(180)])


def test_alert_text_follows_key():
  from openpilot.cereal import log
  from openpilot.selfdrive.selfdrived import events as E
  f = E.EVENTS[log.OnroadEvent.EventName.k9CamPoor][E.ET.PERMANENT]
  got = {}
  for key in ("", "LANE", "TURN"):
    E.k9_hints.key = key
    a = f(None, None, None, True, 0, None)
    got[key] = a.alert_text_1
  E.k9_hints.key = ""
  assert got == {"": "차선이 잘 안 보입니다", "LANE": "차선 없음", "TURN": "핸들이 덜 꺾였습니다"}


def test_hints_wiring():
  h = Hints()
  cs = NS(vEgo=8.0, steeringAngleDeg=3.0, steeringTorque=0.0, steeringPressed=False)
  assert [h.update(DT, cs, True, [0.05, 0.1], False, False, 0.0, 0.0, 0.0) for _ in range(700)][-1] == "LANE"
  h = Hints()
  assert not any(h.update(DT, cs, True, [0.05, 0.1], False, True, 0.0, 0.0, 0.0) for _ in range(2000))    # 회전 앞
  assert not any(h.update(DT, cs, False, [0.05, 0.1], False, False, 0.0, 0.0, 0.0) for _ in range(2000))
