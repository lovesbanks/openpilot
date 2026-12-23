"""K9(12-23 진욱님) 고속도로 합류 도우미. 외부 의존성 없음(로그 재생·차량 공용).

램프를 돌아 나와 왼쪽에 본선 차로가 열린 것을 카메라로 알아본다. 로그의 합류 장면으로 정한 모양:
  (1) 고속도로인데 램프: 제한속도 80 이하, 방금(2.5km 안) 분기·진입 안내를 지났고 새 안내가 없음
  (2) 최근 25초 안에 왼쪽 도로 끝이 5.2m 안(왼쪽에 차로 없음)으로 5초 넘게 이어졌고 램프를 2초 넘게 돌았음
  (3) 지금은 왼쪽 도로 끝이 6.2m 밖이고 왼쪽 차로가 0.5초 넘게 보이며 핸들이 거의 곧음
상태: '' 해당 없음, OPEN 왼쪽이 열림(깜빡이·속도), MOVE 옮기는 중(선을 넘기 전에 멈추면 끝), HOLD 선을 넘은 뒤 제한속도 정보가 바뀔 때까지 속도만 유지.
옮기지 않고 끝나면(거절·시간 초과·다시 굽은 길·왼쪽이 닫힘) 속도도 바로 되돌린다.
K9는 뒤쪽을 보는 레이더가 없다(사각지대 경고뿐). 그래서 기본(모드 2)은 진욱님이 핸들을 왼쪽으로 살짝 밀어야 옮긴다."""
KPH = 1 / 3.6
NEAR_EDGE, OPEN_EDGE = 5.2, 6.2
NEAR_S, CURVE_S, RECENT_S = 5.0, 2.0, 25.0
OPEN_CONFIRM_S = 0.5
PASSED_M = 2500.0
RAMP_LIMIT = 80
MIN_V = 35 * KPH
LAMP_MAX_S = 12.0        # 옮기지 않으면 깜빡이를 여기까지만(램프가 그대로 내 차로가 되는 곳도 있음)
HOLD_MAX_S = 25.0        # 속도 유지 상한
MAIN_S = 2.0             # 옮기지 않았는데 제한속도가 본선 값으로 바뀐 채 이만큼 지나면 이미 본선: 깜빡이 끔
LAMP_FIRST_S = 2.0       # 깜빡이를 켠 뒤 이만큼 안전해야
NUDGE_S = 0.25           # 왼쪽으로 미는 힘이 이만큼 이어지면 '옮기자'(안내가 뜬 뒤 손을 놓았다가 새로 민 것만)
PROMPT_S = 3.0           # 안내는 한 번만
RETRY_S = 3.0            # 요청했는데 막혔으면 이만큼 쉬고 다시
AUTO_FIRST_S = 3.0       # 모드 3(완전 자동)
AUTO_MIN_V = 70 * KPH
FAST_PASS_MS, FAST_PASS_S = 6.0, 8.0    # 왼쪽에서 이만큼 빠른 차가 최근 지나갔으면 모드 3은 옮기지 않음


class MergeAssist:
  def __init__(self):
    self.fast_ago = 99.0
    self.reset()

  def reset(self):
    self.near_t = self.near_ago = 0.0
    self.curve_t = self.curve_ago = 0.0
    self.low_ago = 99.0
    self.open_t = 0.0
    self.state = ""
    self.t = 0.0             # OPEN 뒤 지난 시간
    self.lamp = False        # 왼쪽 깜빡이 요청
    self.lamp_t = 0.0        # 깜빡이가 켜져 있던 시간
    self.safe_t = self.nudge_t = self.main_t = self.lost_t = self.retry = 0.0
    self.armed = False       # 안내 뒤 손을 놓은 적이 있음
    self.prompt_t = 0.0      # 안내를 띄운 시간
    self.prompt = False
    self.speed = False       # 합류 속도로 올려도 됨
    self.why = ""

  def update(self, dt, mode, highway, limit, passed_m, v_ego, angle, edge_left, line_far_p, line_near_p, lane_w, lateral, lc_off, lc_left_moving,
             clear, dashed, push_left, push_right, side_objs, lamp_ok=True, crossed=False):
    """'go'(지금 왼쪽으로 옮김) 또는 None. passed_m: 지난 안내에서 온 거리(새 안내가 있으면 None). clear: 왼쪽 앞·옆·사각지대가 빔.
    push_left/right: 핸들에 그쪽 힘. side_objs: 왼쪽 옆 차로 [(dRel, vRel)]. lamp_ok: 왼쪽 깜빡이가 실제로 켜질 수 있음. crossed: 차선변경에서 선을 넘음"""
    if mode <= 0 or not highway or not lateral or v_ego < MIN_V:
      self.reset()
      return None
    self.fast_ago = 0.0 if any(-15 < d < 60 and v > FAST_PASS_MS for d, v in side_objs) else min(99.0, self.fast_ago + dt)
    if self.state:
      return self._run(dt, mode, limit, passed_m, v_ego, angle, edge_left, lc_off, lc_left_moving, clear, dashed, push_left, push_right, lamp_ok, crossed)
    self.near_ago += dt
    self.curve_ago += dt
    if edge_left < NEAR_EDGE:
      self.near_t, self.near_ago = min(8.0, self.near_t + dt), 0.0
    if abs(angle) > 8.0:
      self.curve_t, self.curve_ago = min(8.0, self.curve_t + dt), 0.0
    if self.near_ago > RECENT_S:
      self.near_t = 0.0
    if self.curve_ago > RECENT_S:
      self.curve_t = 0.0
    self.low_ago = 0.0 if 0 < limit <= RAMP_LIMIT else min(99.0, self.low_ago + dt)
    ok = (lc_off and passed_m is not None and passed_m < PASSED_M and self.low_ago < 5.0 and
          self.near_t >= NEAR_S and self.curve_t >= CURVE_S and
          edge_left > OPEN_EDGE and line_far_p > 0.3 and line_near_p > 0.6 and 2.6 < lane_w < 4.5 and abs(angle) < 8.0)
    self.open_t = self.open_t + dt if ok else 0.0
    if self.open_t >= OPEN_CONFIRM_S:
      self.state, self.t = "OPEN", 0.0
    return None

  def _run(self, dt, mode, limit, passed_m, v_ego, angle, edge_left, lc_off, lc_left_moving, clear, dashed, push_left, push_right, lamp_ok, crossed):
    self.t += dt
    self.prompt = False
    if passed_m is None or self.t > HOLD_MAX_S or (self.state == "HOLD" and limit > RAMP_LIMIT):
      self.reset()
      return None
    if self.state == "HOLD":
      return None
    if self.state == "MOVE":
      if crossed:
        self.state = "HOLD"
      elif not lc_left_moving:                                  # 선을 넘기 전에 멈춤(반대로 밀기·사각지대): 속도도 되돌림
        self.reset()
      return None
    if lc_left_moving:                                          # 옮기기 시작
      self.state, self.lamp, self.why = "MOVE", False, ""
      self.speed = mode >= 2
      return None
    self.main_t = self.main_t + dt if limit > RAMP_LIMIT and lc_off else 0.0
    self.lost_t = self.lost_t + dt if lc_off and (abs(angle) > 12.0 or edge_left < NEAR_EDGE) else 0.0
    # 오른쪽으로 밀어 거절, 시간 초과, 이미 본선, 다시 굽은 길·왼쪽이 닫힘 → 깜빡이도 속도도 끝
    if push_right or self.t > LAMP_MAX_S or self.main_t > MAIN_S or self.lost_t > 1.0:
      self.reset()
      return None
    self.speed = mode >= 2
    if not lc_off:
      return None                                               # 대기 단계: 판단은 원래 차선변경 기능이 함
    self.lamp = mode >= 2
    self.lamp_t = self.lamp_t + dt if self.lamp and lamp_ok else 0.0
    self.safe_t = self.safe_t + dt if clear else 0.0
    self.retry = max(0.0, self.retry - dt)
    first = LAMP_FIRST_S if mode == 2 else AUTO_FIRST_S
    ready = self.safe_t >= 1.0 and self.lamp_t >= first and self.retry <= 0.0
    self.why = "LAMP" if mode >= 2 and not lamp_ok else "WAIT" if ready else "SIDE" if not clear else ""
    if mode == 2:
      if ready and self.prompt_t < PROMPT_S:
        self.prompt, self.prompt_t = True, self.prompt_t + dt
      elif self.prompt_t > 0.0:
        self.prompt_t = PROMPT_S                                # 한 번 끊기면 다시 띄우지 않음(소리 반복 방지)
      if not ready:
        self.armed, self.nudge_t = False, 0.0                   # 옆에 차가 있을 때 밀고 있던 힘은 승낙이 아님
      elif not push_left:
        self.armed, self.nudge_t = True, 0.0
      elif self.armed:
        self.nudge_t += dt
      if ready and self.nudge_t >= NUDGE_S:
        self.armed, self.nudge_t, self.retry = False, 0.0, RETRY_S
        return "go"
    if mode >= 3 and ready and self.safe_t >= AUTO_FIRST_S and dashed and v_ego >= AUTO_MIN_V and self.fast_ago >= FAST_PASS_S:
      self.retry = RETRY_S
      return "go"
    return None

  def log(self):
    if not self.state:
      return ""
    return f"K9MG:{self.state}:{self.t:.0f}" + (f":{self.why}" if self.why else "") + (":SPD" if self.speed else "")
