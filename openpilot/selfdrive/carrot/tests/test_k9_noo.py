from openpilot.selfdrive.carrot.k9_noo import NooObserver


def run(o, n=1, **kw):
  a = dict(dt=0.05, atc_type="fork right prepare", dist=1500.0, highway=True, lateral_active=True, lane_change_running=False,
           earlier_exit=False, is_last_lane=False, line_raw=0, lane_seen_frames=40, side_available=True, bsd=False, bsd_hold=0,
           side_object=False, front_clear=True, hand=False)
  a.update(kw)
  r = ""
  for _ in range(n):
    r = o.update(**a)
  return r


def test_k9_noo_observer():
  o = NooObserver()
  assert run(o) == "K9NOO:R:1500:OK"
  assert run(o, 25).endswith(":GO") and o.notice and not o.start      # 1초 넘게 유지되면 예고
  r = [run(o) for _ in range(45)]
  assert any(x.endswith(":START") for x in r) and r[-1].endswith(":COOL")   # 예고 2초 뒤 한 번 시작, 그 뒤 10초 쉼
  o.cool_t = 0.0
  assert run(o, dist=100.0).endswith(":NEAR")
  assert run(o, bsd=True).endswith(":BSD") and run(o).endswith(":OK")   # 끊기면 다시 1초 확인
  assert run(o, line_raw=1).endswith(":SOLID")
  assert run(o, lane_seen_frames=3).endswith(":NOLINE")
  assert run(o, side_object=True).endswith(":SIDE")
  assert run(o, front_clear=False).endswith(":FRONT")
  assert run(o, hand=True).endswith(":HAND")
  assert run(o, earlier_exit=True).endswith(":EXIT")
  assert run(o, atc_type="fork left").startswith("K9NOO:L:")
  for kw in (dict(highway=False), dict(dist=2500.0), dict(dist=0.0), dict(atc_type="turn left"), dict(atc_type="fork right canceled"),
             dict(lateral_active=False), dict(is_last_lane=True), dict(atc_type="none")):
    assert run(o, **kw) == ""
