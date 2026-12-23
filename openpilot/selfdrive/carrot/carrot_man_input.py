import time


CARROT_MAN_TIMEOUT = 1.0


def get_carrot_man(sm):
  """Return a received navigation cap, never the zero-initialized SubMaster value.

  carrotMan is registered as an on-demand service, so alive/valid alone do not
  prove that it has published anything or that its last message is still fresh.
  Its publisher normally runs at 20 Hz. Navigation caps must be positive;
  traffic/lead stopping is handled independently by the longitudinal planner.
  """
  service = 'carrotMan'
  if not (sm.seen[service] and sm.alive[service] and sm.valid[service]):
    return None
  age = time.monotonic() - sm.recv_time[service]
  if not 0.0 <= age <= CARROT_MAN_TIMEOUT:
    return None
  carrot_man = sm[service]
  # K9(12-24): 0은 '멈춤'을 정한 k9stop(정지 차량 앞 정지·비켜가기 대기)일 때만 받음. 전에는 0이 '제한 없음'으로 버려져 다시 가속했음
  if carrot_man.desiredSpeed == 0 and str(getattr(carrot_man, "desiredSource", "")) == "k9stop":
    return carrot_man
  return carrot_man if 0 < carrot_man.desiredSpeed <= 250 else None
