"""K9(12-22): 스스로 옮길 차로의 앞·옆·뒤 간격 확인. 기준은 ssikssik/openpilot carrot-ssikssik(MIT)의 자동 추월 안전 확인에서 가져옴.
- 앞차: 간격이 max(25m, 1.2초 거리) 이상, 3초 뒤 예상 간격도 그 이상, 65m 안에서 따라잡는 시간 5초 이상
- 옆·바로 뒤(-15~+5m): 막음. 뒤 -25~-15m: 멀어지는 중(초속 1m 넘게)이 아니면 막음
- 레이더(옆 차로 목록)와 카메라(모델이 본 앞차 중 그 차로에 있는 것) 둘 다 확인. 레이더 오류면 막음
외부 의존성 없음(로그 재생·차량 공용)."""
import math
from types import SimpleNamespace

FRONT_MIN_GAP_M = 25.0
FRONT_GAP_TIME_S = 1.2
FRONT_PROJECT_S = 3.0
FRONT_TTC_S = 5.0
FRONT_TTC_MAX_DIST_M = 65.0
REAR_BLOCK_M = 15.0
REAR_CLOSING_M = 25.0
VISION_PROB = 0.35


FIXED_EGO_MIN = 50.0 / 3.6     # 내 차가 이보다 빠를 때만 아래를 씀
FIXED_V_MAX = 6.0              # 땅 기준 이보다 느린 것(시속 22). 로그의 헛것은 거의 다 시속 20 아래(교차검증: 느린 화물차를 빼지 않게 8 → 6)
FIXED_AHEAD_M = 5.0            # 앞으로 이 거리까지만(그보다 앞의 멈춘 것은 멈춘 차일 수 있어 그대로 막음)


def fixed_beside(d, v_abs, v_ego):
  """바로 옆·뒤를 스쳐 지나가는 고정물(가드레일·중앙분리대)인가.
  K9(12-25 로그 00000204 986·1257·1465초): 시속 80으로 가는데 옆 -2~3m, 4.2~5.4m에 '시속 11~17' 물체가 계속 잡혀(중앙분리대)
  깜빡이를 켠 추월이 5초 내내 막힘. 옆에서 나란히 가는 차라면 이렇게 느릴 수 없음(0.3초면 지나감)."""
  return v_ego > FIXED_EGO_MIN and d <= FIXED_AHEAD_M and abs(v_abs) < FIXED_V_MAX


def without_fixed(radar, v_ego):
  """옆 차로 목록에서 위의 고정물만 뺀 레이더. 이상한 값이 있으면 원래 것을 그대로 돌려줌(막는 쪽)."""
  try:
    v_ego = float(v_ego)
    drop = lambda o: bool(getattr(o, "status", True)) and fixed_beside(float(o.dRel), v_ego + float(o.vRel), v_ego)
    one = lambda o: _NoLead if o is not None and drop(o) else o
    return SimpleNamespace(radarErrors=radar.radarErrors, leadsLeft=[o for o in radar.leadsLeft if not drop(o)],
                           leadsRight=[o for o in radar.leadsRight if not drop(o)],
                           leadLeft=one(radar.leadLeft), leadRight=one(radar.leadRight))
  except Exception:
    return radar


_NoLead = SimpleNamespace(status=False, dRel=0.0, vRel=0.0, vLead=0.0)


def _front_blocked(d, v_rel, gap):
  if d < gap or d + v_rel * FRONT_PROJECT_S < gap:
    return True
  return v_rel < -0.5 and d < FRONT_TTC_MAX_DIST_M and d / (-v_rel) < FRONT_TTC_S


def _line_y(line, x):
  """차선의 x 거리에서의 옆 위치(선형 보간). x 목록이 없으면 맨 앞 값."""
  ys = list(line.y)
  xs = list(getattr(line, "x", []) or [])
  if len(xs) != len(ys) or len(xs) < 2:
    return float(ys[0])
  if x <= xs[0]:
    return float(ys[0])
  for k in range(1, len(xs)):
    if x <= xs[k]:
      r = (x - xs[k - 1]) / max(xs[k] - xs[k - 1], 1e-6)
      return float(ys[k - 1] + r * (ys[k] - ys[k - 1]))
  return float(ys[-1])


def target_gap_clear(radar, model, v_ego, left):
  try:
    v_ego = max(0.0, float(v_ego))
    gap = max(FRONT_MIN_GAP_M, v_ego * FRONT_GAP_TIME_S)
    errors = getattr(radar, "radarErrors", None)
    if errors is not None and any(bool(getattr(errors, n, False)) for n in ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary")):
      return False
    tracks = list(radar.leadsLeft if left else radar.leadsRight)
    one = getattr(radar, "leadLeft" if left else "leadRight", None)
    if one is not None:
      tracks.append(one)
    for o in tracks:
      if not bool(getattr(o, "status", True)):
        continue
      d = float(o.dRel)
      v_rel = float(getattr(o, "vRel", float(o.vLead) - v_ego))
      if not (math.isfinite(d) and math.isfinite(v_rel)):
        return False
      if -REAR_BLOCK_M <= d <= 5.0:
        return False
      if -REAR_CLOSING_M <= d < -REAR_BLOCK_M and v_rel > -1.0:
        return False
      if d > 5.0 and _front_blocked(d, v_rel, gap):
        return False
    # 카메라: 모델 좌표는 오른쪽이 +. 옮길 차로의 옆 범위는 그 차가 있는 거리에서의 차선 위치로 잼(커브에서 내 차로 앞차를 옆 차로로 잘못 보지 않게).
    # 차선을 못 읽으면 1.2~5.5m
    lines = getattr(model, "laneLines", None) if model is not None else None

    def band(x):
      try:
        if lines is not None and len(lines) >= 4:
          i_near, i_far = (1, 0) if left else (2, 3)
          near, far = (_line_y(lines[i_near], x), _line_y(lines[i_far], x))
          near, far = (-near, -far) if left else (near, far)
          if math.isfinite(near) and math.isfinite(far) and far > near:
            return near - 0.5, max(near + 2.0, far + 0.8)
      except Exception:
        pass
      return 1.2, 5.5

    for lead in (getattr(model, "leadsV3", None) or ()) if model is not None else ():
      if float(getattr(lead, "prob", 0.0) or 0.0) < VISION_PROB:
        continue
      x, y = float(lead.x[0]), float(lead.y[0])
      v = float(lead.v[0]) if len(lead.v) > 0 else v_ego
      if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(v)):
        return False
      lo, hi = band(x)
      side_y = -y if left else y
      if lo <= side_y <= hi and _front_blocked(x, v - v_ego, gap):
        return False
    return True
  except Exception:
    return False
