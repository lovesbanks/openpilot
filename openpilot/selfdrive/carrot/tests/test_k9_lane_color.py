"""K9 차선 색 인식(기록 전용): 모델이 불러와지는지, K9에서만·설정이 켜졌을 때만 시작하는지, 결과가 주행 판단에 연결돼 있지 않은지."""
import ast
import os
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))))


def test_model_loads_and_matches_manifest():
  from openpilot.selfdrive.carrot.lane_type.strip_model import load
  m = load()
  assert m is not None and m.version == 4
  info = m.info()
  assert info['sha256'] and "03e5f51537013160cb33d88f6694edda534baf7df49ee7ca563c8686e7d4b2ad".startswith(info['sha256'][:8])


def test_starts_only_on_k9_when_enabled():
  src = open(os.path.join(ROOT, 'openpilot/system/manager/process_config.py'), encoding='utf-8').read()
  fn = next(n for n in ast.parse(src).body if isinstance(n, ast.FunctionDef) and n.name == 'enable_k9_lane_color')
  ns = {}
  exec(compile(ast.Module(body=[fn], type_ignores=[]), 'x', 'exec'), {'car': NS(CarParams=object)}, ns)
  check = ns['enable_k9_lane_color']
  P = lambda v: NS(get_int=lambda k: v)   # noqa: E731
  k9, other = NS(carFingerprint="KIA_K9"), NS(carFingerprint="HYUNDAI_SONATA")
  assert check(True, P(1), k9) and check(True, P(3), k9)
  assert not check(True, P(0), k9) and not check(True, P(9), k9)
  assert not check(False, P(1), k9) and not check(True, P(1), other)


def test_result_is_not_used_for_driving_yet():
  # 12-23부터 modeld가 색을 받아 '80 국도 추월 판단 기록'(K9OC)에만 씀. 차가 움직이지 않는 것은 test_k9_color_road가 확인
  for path in ('openpilot/selfdrive/controls/lib/desire_helper.py',
               'openpilot/selfdrive/car/card.py', 'openpilot/selfdrive/controls/controlsd.py'):
    assert 'customReservedRawData2' not in open(os.path.join(ROOT, path), encoding='utf-8').read(), path


def test_recorder_crash_does_not_raise_a_driving_alert():
  src = open(os.path.join(ROOT, 'openpilot/selfdrive/selfdrived/selfdrived.py'), encoding='utf-8').read()
  assert "self.ignored_processes = set(self.ignored_processes) | {'k9_lane_color'}" in src
  assert src.index("| {'k9_lane_color'}") > src.index("self.ignored_processes = {'loggerd', }")


def test_log_schema_has_the_record_field():
  from openpilot.cereal import log
  import openpilot.cereal.messaging as messaging
  log.Event.new_message().init('customReservedRawData2', 4)
  m = messaging.new_message('customReservedRawData2', size=3)
  m.customReservedRawData2 = b'{}\n'
  with log.Event.from_bytes(m.to_bytes()) as e:
    assert e.which() == 'customReservedRawData2' and bytes(e.customReservedRawData2) == b'{}\n'


def test_wrapper_swallows_errors_and_waits_instead_of_exiting():
  from openpilot.selfdrive.carrot.k9_lane_color import run
  logs, sleeps, left = [], [], [3]

  def boom():
    raise RuntimeError("x")

  def enabled():
    left[0] -= 1
    return left[0] > 0
  assert run(boom, enabled, sleep=sleeps.append, log=logs.append) is True
  assert len(logs) == 1 and len(sleeps) == 2             # 한 번만 기록하고, 설정이 꺼질 때까지 1초씩 쉼
  assert run(lambda: None, lambda: True, sleep=sleeps.append) is False      # 정상 종료(설정 꺼짐)는 그대로 끝남

  def bad_log(_):
    raise OSError()
  assert run(boom, lambda: False, sleep=sleeps.append, log=bad_log) is True  # 기록 자체가 실패해도 끝나지 않음
  src = open(os.path.join(ROOT, 'openpilot/system/manager/process_config.py'), encoding='utf-8').read()
  assert '"k9_lane_color", "openpilot.selfdrive.carrot.k9_lane_color"' in src
