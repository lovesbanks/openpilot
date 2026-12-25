"""K9(12-25) 추월 가속을 천천히, 최종 명령이 튀지 않게."""
from openpilot.selfdrive.controls.lib.k9_overtake_accel import OvertakeRamp, parse

LOG = "left |K9OT:100:80 |K9NOO:x"


def test_ramp_is_gradual_and_bounded():
  r = OvertakeRamp()
  v = [r.update(.05, LOG, 77 / 3.6, 0.1, 0.8) for _ in range(200)]
  assert v[0] == 0.3 and max(v) == 0.8
  assert max(b - a for a, b in zip(v, v[1:], strict=False)) <= 0.2 * .05 + 1e-9
  assert 2.0 <= sum(x < 0.8 for x in v) * .05 <= 3.0
  assert r.update(.05, "left |K9NOO:x", 25., 0.1, 0.8) is None and r.value is None         # 추월이 끝나면 원래대로


def test_target_follows_setting_and_limit():
  def end(log, kph, normal):
    r = OvertakeRamp()
    return [r.update(.05, log, kph / 3.6, 0.7, normal) for _ in range(400)][-1]
  assert end("x |K9OT:100:120", 80, 0.8) == 1.2 and end("x |K9OT:100:120", 99, 0.7) == 0.7
  assert end("x |K9OT:0:120", 99, 0.7) == 1.2 and end("x |K9OT:100:60", 80, 0.8) == 0.8
  assert end("x |K9OT:100:80", 80, None) == 0.8
  r = OvertakeRamp()
  assert r.update(.01, LOG, 25., 1.5, 0.8) == 0.8 and r.update(.01, LOG, 25., -1.0, 0.8) == 0.8


def test_bad_log_changes_nothing():
  for log in ("", "x |K9OT:", "x |K9OT:a:b", "x |K9OT:100", "x |K9OT:100:0", "x |K9OT:100:900"):
    assert parse(log) is None and OvertakeRamp().update(.05, log, 25., 0., 0.8) is None


def test_limit_survives_a_dropout_and_releases_slowly():
  """로그 00000207: 차로 옮기기가 끝나는 순간 표시가 0.07초 빠짐. 한도가 통째로 풀리면 명령이 1.0 → 1.75로 튐."""
  r, out = OvertakeRamp(), []
  for i in range(900):
    log = "" if 300 <= i < 307 or i >= 600 else LOG
    out.append(r.update(.01, log, 22., 0.5, release=1.8))
  assert abs(out[299] - 0.8) < 1e-6 and max(out[300:320]) <= 0.84 and abs(out[400] - 0.8) < 1e-6
  tail = out[600:]
  assert tail[0] <= 0.81 and max(b - a for a, b in zip(tail, tail[1:], strict=False) if a is not None and b is not None) <= 0.5 * .01 + 1e-9
  assert tail[-1] is None and 1.9 <= sum(x is not None for x in tail) * .01 <= 2.1
  assert all(x is None or x <= 1.8 for x in out)
  r = OvertakeRamp()
  assert r.update(.01, "", 22., 0.5, release=1.8) is None                      # 추월한 적 없으면 아무것도 안 함
