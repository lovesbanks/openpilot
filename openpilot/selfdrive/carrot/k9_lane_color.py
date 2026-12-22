"""K9(12-22) 차선 색 인식 기록 프로그램의 겉껍질. 실제 인식은 lane_type/marking_daemon(ssikssik 포크에서 그대로 가져옴).
- 무거운 것을 불러오기 전에 먼저 작은 코어(0~3)로 옮기고 우선순위를 낮춘다(주행 프로그램은 4~7번 코어).
- 안에서 오류가 나도 프로그램을 끝내지 않는다. 끝나면 관리 프로그램이 0.5초마다 다시 띄워 콤마에 부담을 주기 때문.
  오류를 한 번만 기록하고, 설정이 꺼지거나 주행이 끝나 종료 신호가 올 때까지 쉰다."""
import os
import time


def _lower_priority():
  try:
    if hasattr(os, 'sched_setaffinity'):
      cores = set(os.sched_getaffinity(0)) & {0, 1, 2, 3}
      if cores:
        os.sched_setaffinity(0, cores)
    if hasattr(os, 'nice'):
      os.nice(10)
  except OSError:
    pass


def run(daemon_main, enabled, sleep=time.sleep, log=None):
  """daemon_main이 오류로 끝나면 True(쉬다가 끝남), 정상으로 끝나면 False."""
  try:
    daemon_main()
    return False
  except Exception as e:   # noqa: BLE001  기록 전용 프로그램이므로 어떤 오류든 주행에 영향이 없게 삼킴
    if log is not None:
      try:
        log(f"K9 lane colour recorder stopped: {type(e).__name__}: {e}")
      except Exception:
        pass
    while enabled():
      sleep(1.0)
    return True


def main():
  _lower_priority()
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog
  from openpilot.selfdrive.carrot.lane_type import marking_daemon
  from openpilot.selfdrive.carrot.lane_type.marking import mode_of
  params = Params()
  run(marking_daemon.main, lambda: bool(mode_of(params)), log=cloudlog.error)


if __name__ == "__main__":
  main()
