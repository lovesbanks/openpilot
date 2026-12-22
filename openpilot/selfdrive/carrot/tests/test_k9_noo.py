from openpilot.selfdrive.carrot.k9_noo import NooObserver, exit_keep_block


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
  r = [run(o) for _ in range(25)]
  i = next(k for k, x in enumerate(r) if x.endswith(":START"))
  assert 17 <= i <= 21                                     # 1초 확인 뒤 기다리지 않고 바로 시작(12-22 진욱님)
  assert sum(x.endswith(":START") for x in r) == 1 and r[-1].endswith(":COOL") and o.notice   # 한 번만 시작, 알림은 시작과 함께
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
  for kw in (dict(highway=False), dict(dist=5500.0), dict(dist=0.0), dict(atc_type="turn left"), dict(atc_type="fork right canceled"),
             dict(lateral_active=False), dict(is_last_lane=True), dict(atc_type="none")):
    assert run(o, **kw) == ""


def test_k9_noo_5km_start():
  o = NooObserver()
  assert run(o, dist=4800.0) == "K9NOO:R:4800:FAR"    # K9(12-21): 5km 안부터 판단, 2km 밖은 너머 차로 증거 필요
  assert run(o, dist=4800.0, beyond=True) == "K9NOO:R:4800:OK"
  assert run(o, dist=4700.0) == "K9NOO:R:4700:OK"     # 증거는 8초 기억
  o.beyond_t = 0.0
  assert run(o, dist=1900.0) == "K9NOO:R:1900:OK"     # 2km 안은 증거 없어도 됨
  assert run(o, dist=5001.0) == ""


def test_k9_noo_hand_toward_starts_now():
  o = NooObserver()
  assert run(o, hand_toward=True, dist=3000.0).endswith(":FAR:H") and not o.start   # 2km 밖 증거 없으면 손 힘도 안 됨
  assert run(o, 3, hand_toward=True).endswith(":OK:H") and not o.start   # 안전 조건 0.3초 확인
  r = [run(o, hand_toward=True) for _ in range(4)]
  assert any(x.endswith(":START:H") for x in r) and len(r) < 20   # 분기 쪽으로 미는 힘: 2초 예고 없이 바로
  o.cool_t = 0.0
  assert run(o, hand_toward=True, bsd=True).endswith(":BSD:H") and not o.start   # 안전 확인은 그대로
  assert run(o, hand_toward=True, line_raw=1).endswith(":SOLID:H") and not o.start
  assert run(o, hand=True).endswith(":HAND") and not o.start                     # 반대쪽 힘은 멈춤


def test_k9_exit_keep_block():
  assert exit_keep_block("fork right prepare", 3000, True, True)        # 오른쪽 출구 끝 차로: 왼쪽 추월 막음
  assert not exit_keep_block("fork right prepare", 3000, True, False)   # 같은 쪽은 상관없음
  assert not exit_keep_block("fork right prepare", 3000, False, True)   # 아직 출구 차로 아님
  assert not exit_keep_block("fork right prepare", 6000, True, True)    # 5km 밖
  assert not exit_keep_block("fork right canceled", 3000, True, True)
  assert not exit_keep_block("turn left", 300, True, False)
  assert exit_keep_block("fork left", 1000, True, False)


def test_k9_noo_two_seconds_with_auto_blinker():
  """깜빡이 자동(12-22 진욱님 "2초"): 조건이 맞기 시작한 때부터 2초 뒤 시작. 그동안 ok_t > 0 → 호출 쪽이 깜빡이를 켬."""
  o = NooObserver()
  o.notice_s = 1.0
  r = [run(o) for _ in range(60)]
  i = next(k for k, x in enumerate(r) if x.endswith(":START"))
  assert 37 <= i <= 41
  o = NooObserver()
  o.notice_s = 1.0
  [run(o) for _ in range(30)]
  assert o.ok_t > 0
  run(o, bsd=True)                                          # 중간에 사각지대 → 처음부터
  assert o.ok_t == 0.0
  r = [run(o) for _ in range(45)]
  assert 37 <= next(k for k, x in enumerate(r) if x.endswith(":START")) <= 41
