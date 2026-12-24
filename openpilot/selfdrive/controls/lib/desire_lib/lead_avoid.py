"""K9 앞차 회피(차선 변경 요청) 판단부.

목적: 고속도로에서 (1) 서 있는 차, (2) 느린 앞차를 만나면 옆 차선으로 차선 변경을 '요청'한다.
실제 차선 변경 실행과 옆 차선 안전 확인은 기존 DesireHelper(차선 변경 상태기계)가 맡는다.
이 모듈은 요청 방향('laneLeft' / 'laneRight')만 돌려준다. 느린 앞차 추월 뒤에는 원래 차선 복귀를 요청한다.
서 있는 차를 피한 경우에는 복귀하지 않는다.

외부 의존성이 없어서 로그 재생 시험과 차량 코드에서 똑같이 쓸 수 있다.
모든 수치는 출발값이며 로그 재생 결과로 조정한다(실차 검증 전).
"""
from dataclasses import dataclass, replace

KPH = 1 / 3.6


@dataclass
class AvoidConfig:
  mode: int = 1                     # 0 끔, 1 판단만 기록(그림자), 2 알림(운전자가 레버로 확인하면 기존 기능이 차선 변경)
  min_speed: float = 60 * KPH       # 이 속도 이상에서만 작동
  highway_limit_kph: int = 80       # 내비 제한속도가 이 값 이상인 도로에서 작동(12-22 진욱님: 80까지. 100 미만은 호출 쪽이 고속도로·자동차전용도로일 때만 넘겨 줌)
  # 서 있는 차
  stop_vlead: float = 7 * KPH       # 앞차 속도가 이 값 미만이면 '서 있음'
  stop_confirm_s: float = 1.0       # 서 있음이 이 시간 이상 이어져야 함
  stop_ttc_max: float = 7.0         # 앞차까지 도달 시간이 이 값 이하일 때 요청 시작
  stop_ttc_min: float = 2.5         # 이보다 가까우면 차선 변경 대신 기존 제동에 맡김
  # 느린 앞차
  slow_margin: float = 15 * KPH     # 설정 속도보다 이만큼 이상 느리면 '느린 앞차'(12-22 진욱님: 15)
  slow_confirm_s: float = 8.0       # 느린 상태가 이 시간 이상 이어져야 함
  slow_dist_max: float = 90.0       # 앞차가 이 거리 안에 있을 때만(실제로 막힌 상황)
  slow_min_vlead: float = 30 * KPH  # 이보다 느리면 정체로 보고 추월하지 않음
  # K9(12-22, ssikssik에서 가져옴): 따라붙기 전에 미리 추월. 0이면 끔
  fast_margin: float = 0.0          # 앞차가 기준 속도보다 이만큼 이상 느리면(켜면 20km/h)
  fast_confirm_s: float = 0.8       # 이 시간 이어지면 8초를 기다리지 않고 요청
  fast_dist_min: float = 25.0       # 앞차 거리 범위
  fast_dist_max: float = 130.0
  fast_alead_min: float = -1.5      # 앞차가 이보다 세게 감속 중이면(사고·정체 끝) 하지 않음
  left_gain_min: float = 10 * KPH   # 왼쪽 차선 앞차가 현재 앞차보다 이만큼 이상 빠르지 않으면 추월 안 함(차로 전체 정체)
  left_look_m: float = 120.0        # 왼쪽 차선 앞차를 볼 거리
  dashed_confirm_s: float = 8.0     # 옆 차선과의 경계선이 점선으로 이 시간 이상 이어져야 함(터널 안 실선이 4초간 점선으로 잘못 읽힌 사례 있음, 000001ea 3449~3453초)
  refuse_cooldown_s: float = 30.0   # 요청했는데 차선 변경이 안 됐을 때(또는 그림자 모드) 다음 요청까지 대기
  # 공통 제외 조건
  turn_block_m: float = 2000.0      # 내비 분기·출구까지 이 거리 안이면 작동 안 함(12-19 진욱님: 나들목 2km 전부터 추월 금지)
  curve_block_ratio: float = 1.15   # 커브 목표속도(vTurn)가 현재속도x이 값보다 낮으면(커브) 작동 안 함
  cooldown_s: float = 60.0          # 차선 변경 뒤 이 시간 동안 새 요청 안 함
  lead_prob_min: float = 0.5        # 앞차 인식 신뢰도
  # 복귀
  return_pass_margin_m: float = 50.0  # 추월한 차보다 이만큼 앞서면 복귀(12-19 진욱님: 50m)
  return_timeout_s: float = 180.0     # 이 시간 안에 복귀 못 하면 포기(여러 대 연속 추월 고려, 12-19 진욱님: 3분)
  return_touch_s: float = 1.0         # K9(12-22): 핸들·브레이크 조작이 이만큼 이어져야 복귀 포기(로그: 고속도로에서 잡힌 134번 중 108번이 1초 이하로 스친 것)
  return_tries: int = 3               # 복귀 요청이 옆 차 등으로 막혔을 때 다시 해 보는 횟수(처음 포함)
  return_retry_s: float = 10.0        # 다시 해 보기까지 쉬는 시간
  return_look_m: float = 80.0         # 복귀할 차로 앞쪽 이 거리 안에 느린 차가 또 있으면 복귀하지 않고 계속 추월
  return_slow_margin: float = 5 * KPH  # 그 차가 우리보다 이만큼 이상 느리면 '또 추월할 차'
  stall_cancel_s: float = 15.0        # 추월 중 앞차와의 차이가 줄지 않는 시간이 이만큼이면 추월 취소하고 원래 차로로
  stall_closing: float = 3 * KPH      # 이 속도 차이보다 덜 빠르면 '못 따라잡는 중'
  side_block_front_m: float = 40.0    # 옆 차선 앞쪽 이 거리 안에 차가 있으면 그쪽은 막힘
  side_block_rear_m: float = 15.0     # 옆 차선 뒤쪽 이 거리 안에 차가 있으면 막힘
  # K9(12-23 진욱님): 왼쪽 깜빡이를 켜면 상황을 보고 추월(알림을 기다리지 않음). 복귀는 스스로
  lever: bool = False
  lever_margin: float = 5 * KPH       # 앞차가 설정 속도보다 이만큼 이상 느려야 '추월'(아니면 그냥 켠 깜빡이로 봄)


@dataclass
class AvoidInput:
  dt: float
  v_ego: float              # m/s
  v_cruise: float           # m/s (설정 속도)
  road_limit_kph: int       # 내비 제한속도(0이면 모름)
  dist_to_turn_m: float     # 다음 분기·출구까지 거리(없으면 큰 값)
  v_turn: float             # 커브 목표속도 m/s(없으면 큰 값)
  lead_status: bool
  lead_drel: float
  lead_vlead: float
  lead_prob: float
  left_ok: bool             # 왼쪽 차선 존재 + 점선 + 비어 있음(차선 변경 상태기계도 다시 확인함)
  left_dashed: bool         # 왼쪽 경계선이 점선(차량 CAN leftLaneLine 기준)
  right_dashed: bool
  left_lead_status: bool    # 왼쪽 차선 앞차(레이더)
  left_lead_drel: float
  left_lead_vlead: float
  right_ok: bool
  lane_change_idle: bool    # 현재 차선 변경 중이 아님
  lane_change_done: bool    # 이번 프레임에 차선 변경이 끝남
  driver_override: bool     # 핸들·브레이크 조작
  blinker: bool = False     # 방향지시등 켜짐(운전자 레버). 새 판단은 쉬지만 복귀 추적은 유지
  right_lead_status: bool = False  # 오른쪽 차선 앞차(레이더). 연속 추월 판단용
  right_lead_drel: float = 0.0
  right_lead_vlead: float = 0.0
  lane_change_dir: str = ''        # 방금 끝난 차선 변경 방향('laneLeft'/'laneRight', 모르면 '')
  lane_change_moving: bool = False # 차가 실제로 옆으로 옮기는 중(대기 단계 제외)
  lane_change_cancelled: bool = False  # 끝났지만 선을 넘은 뒤 취소된 것(진욱님이 되돌렸을 수 있음)
  exit_right: bool = False         # 다음 안내가 오른쪽 출구·분기·회전(거리는 dist_to_turn_m)
  lead_alead: float = 0.0          # 앞차 가속도(m/s²)
  lead_radar: bool = True          # 앞차를 레이더가 잡고 있음(카메라만 본 것이 아님)
  lead_track: int = 0              # 레이더 물체 번호(바뀌면 다른 차)
  right_lane: bool = True          # 오른쪽에 차로가 있음(cfg.lever일 때만 씀)
  lever_left: bool = False         # 진욱님이 왼쪽 깜빡이를 켬(비상등 제외). cfg.lever일 때만 씀
  tunnel: bool = False             # 터널 안: 새 추월·복귀·추월 취소를 쉼(정지 차량 회피는 그대로)


class LeadAvoidJudge:
  def __init__(self, cfg: AvoidConfig = None):
    self.cfg = cfg or AvoidConfig()
    self.stop_t = 0.0
    self.slow_t = 0.0
    self.fast_t = 0.0
    self.cooldown = 0.0
    self.slow_cool = 0.0      # 취소된 추월을 바로 다시 하지 않게(정지 차량 회피는 막지 않음)
    self.pending = None       # 요청 후 상태기계 반응 대기 중인 방향
    self.pending_t = 0.0
    self.ret = None           # 복귀 추적: {'dir','gap','t','vlead'}
    self.reason = ''
    self.ldash_t = 0.0
    self.rdash_t = 0.0
    self.lever_prev = False   # 깜빡이로 추월하는 방식에서만 씀
    self.lever_used = False   # 이 깜빡이로 이미 한 번 옮겼음(껐다 켜야 다시)
    self.lever_bad = 0.0

  def _gate(self, x: AvoidInput):
    c = self.cfg
    if c.mode == 0: return 'off'
    if x.v_ego < c.min_speed: return 'slow_ego'
    if x.road_limit_kph < c.highway_limit_kph: return 'not_highway'
    if x.dist_to_turn_m < c.turn_block_m: return 'near_turn'
    if x.v_turn < x.v_ego * c.curve_block_ratio: return 'curve'
    if x.driver_override or x.blinker: return 'driver'
    return None

  def update(self, x: AvoidInput):
    """요청 방향('laneLeft'/'laneRight') 또는 None. self.reason에 판단 이유."""
    c = self.cfg
    self.cooldown = max(0.0, self.cooldown - x.dt)
    self.slow_cool = max(0.0, self.slow_cool - x.dt)
    self.reason = ''
    if x.tunnel and self.pending is not None and self.ret is not None and self.ret['phase'] in ('going', 'returning') and x.lane_change_idle:
      # K9(12-23): 터널에 들어섰는데 아직 옮기기 전인 추월·복귀 요청은 거둠. 남겨 두면 시간 초과 뒤 정지 차량 회피까지 30초 막힘
      self.pending = None
      if self.ret['phase'] == 'going':
        self.ret = None
      else:
        self.ret.update(phase='passing', wait=0.0, moved=False)
    if self.ret is not None:
      self.ret['off'] = 0.0
      if self.ret['phase'] in ('passing', 'returning'):   # 복귀를 요청해 둔 동안에도 시간·거리·손 조작을 이어서 셈
        self.ret['t'] += 0.0 if x.tunnel else x.dt      # 터널에서 기다린 시간은 세지 않음
        self.ret['gap'] -= (x.v_ego - self.ret['vlead']) * x.dt
        self.ret['wait'] = max(0.0, self.ret.get('wait', 0.0) - x.dt)
        # K9(12-22): 한순간 스친 손·브레이크로 복귀를 잊지 않음. 1초 넘게 이어지면 진욱님이 직접 운전하는 것으로 보고 포기
        self.ret['touch'] = self.ret.get('touch', 0.0) + x.dt if x.driver_override else 0.0
        if x.lane_change_idle and (self.ret['t'] > c.return_timeout_s or self.ret['touch'] >= c.return_touch_s - 1e-6):
          self._forget()
      if self.ret is not None and x.lane_change_moving:
        self.ret['moved'] = True
    self.ldash_t = self.ldash_t + x.dt if x.left_dashed else 0.0
    self.rdash_t = self.rdash_t + x.dt if x.right_dashed else 0.0
    left_ok = x.left_ok and self.ldash_t >= c.dashed_confirm_s
    right_ok = x.right_ok and self.rdash_t >= c.dashed_confirm_s

    if c.lever:
      self._lever_track(x)

    if x.lane_change_done:
      self.cooldown = c.cooldown_s
      other_way = self.ret is not None and x.lane_change_dir not in ('', self.ret['dir'])
      if self.ret is not None and self.ret.get('phase') == 'going':
        if other_way or x.lane_change_cancelled:
          self.ret = None     # 반대쪽으로 옮겼거나 진욱님이 추월을 물린 것: 복귀도 하지 않음
        else:
          self.ret.update(phase='passing', t=0.0, wait=0.0, moved=False)
      elif self.ret is not None and (self.ret.get('phase') == 'returning' or other_way):
        # K9(12-22): 추월 중(passing)이라도 진욱님·NOO가 이미 오른쪽으로 돌아왔으면 끝. 안 지우면 한 차로 더 옮기려 함
        self.ret = None
      self.pending = None

    if self.pending is not None:
      self.pending_t += x.dt
      if not x.lane_change_idle or self.pending_t > 10.0:
        if self.pending_t > 10.0:
          if self.ret is not None and self.ret.get('phase') == 'returning' and c.mode >= 4:
            self._retry_return()     # 쉬는 시간은 'wait'가 맡음(정지 차량 회피는 막지 않음)
          else:
            if c.lever and self.ret is not None and self.ret.get('phase') == 'going':
              self.slow_cool = c.refuse_cooldown_s   # 깜빡이로 답하지 않은 알림: 추월 알림만 쉬고 정지 차량 회피는 막지 않음
            else:
              self.cooldown = max(self.cooldown, self.cfg.refuse_cooldown_s)
            if self.ret is not None and self.ret.get('phase') in ('going', 'returning'):
              self.ret = None
        self.pending = None
    elif self.ret is not None and self.ret.get('phase') in ('going', 'returning') and x.lane_change_idle:
      # K9(12-22): 끝나지 않고 멈춤. 안 지우면 '추월 중'으로 남아 정지 차량 회피까지 계속 막힘
      if self.ret['phase'] == 'returning' and not self.ret.get('moved'):
        self._retry_return()      # 움직이기 전에 옆 차 등으로 막힌 것: 다시 살핌
      else:
        if self.ret['phase'] == 'going':
          self.slow_cool = c.refuse_cooldown_s
        self.ret = None           # 추월이 취소됐거나, 돌아오다 멈춘 것(진욱님이 반대로 밀었을 수 있음)

    # 앞차 상태 누적
    lead = x.lead_status and x.lead_prob >= c.lead_prob_min and x.lead_drel > 0
    stopped = lead and x.lead_vlead < c.stop_vlead
    # K9(12-19): 기준 속도는 설정 속도와 제한속도 중 낮은 쪽. 제한속도를 넘겨야 하는 추월은 하지 않는다.
    v_ref = x.v_cruise
    if x.road_limit_kph > 0:
      v_ref = min(v_ref, x.road_limit_kph * KPH)
    slow = (lead and not stopped and x.lead_drel < c.slow_dist_max and x.lead_vlead >= c.slow_min_vlead and
            x.lead_vlead < v_ref - c.slow_margin)
    self.stop_t = self.stop_t + x.dt if stopped else 0.0
    self.slow_t = self.slow_t + x.dt if slow else 0.0
    fast = (c.fast_margin > 0 and lead and not stopped and c.fast_dist_min <= x.lead_drel <= c.fast_dist_max and
            x.lead_vlead >= c.slow_min_vlead and x.lead_vlead < v_ref - c.fast_margin and x.lead_alead >= c.fast_alead_min)
    # 교차검증(12-22): 레이더가 잡은 같은 차가 이어져야 하고, 우리가 그 차보다 느리게 가는 중이면(시속 5 넘게) 하지 않음
    fast = fast and x.lead_radar and x.lead_track >= 0 and x.v_ego >= x.lead_vlead - 5 * KPH
    if x.lead_track != getattr(self, 'fast_track', None):
      self.fast_t, self.fast_track = 0.0, x.lead_track
    self.fast_t = self.fast_t + x.dt if fast else 0.0

    # 복귀 진행
    if self.ret is not None and self.ret.get('phase') == 'passing':
      back = 'laneRight' if self.ret['dir'] == 'laneLeft' else 'laneLeft'
      back_ok = right_ok if back == 'laneRight' else left_ok
      closing = x.v_ego - self.ret['vlead']
      self.ret['stall'] = self.ret.get('stall', 0.0) + x.dt if closing < c.stall_closing else 0.0
      # K9(12-22): 오른쪽 출구 2km 안이면 '계속 추월'하지 않음(새 추월을 막는 거리와 같음)
      exit_near = x.exit_right and x.dist_to_turn_m < c.turn_block_m
      if x.driver_override or self.ret['wait'] > 0 or x.tunnel or (c.lever and x.blinker):
        pass                   # 깜빡이로 추월하는 방식: 깜빡이가 꺼진 뒤에 돌아옴
      elif self.ret['stall'] >= c.stall_cancel_s and self.ret['gap'] > 0 and back_ok and x.lane_change_idle and self.pending is None:
        # K9(12-19): 추월하려던 차가 같이 빨라져 못 지나가면 취소하고 원래 차로로
        self.ret.update(phase='returning', moved=False)
        self.reason = f"cancel:{back}"
        return self._emit(back)
      elif not exit_near and self.ret['gap'] < -c.return_pass_margin_m and back == 'laneRight' and x.right_lead_status and \
           0 < x.right_lead_drel < c.return_look_m and x.right_lead_vlead < x.v_ego - c.return_slow_margin:
        # K9(12-19 진욱님): 돌아갈 차로 앞에 느린 차가 또 있으면 그 차도 마저 추월(왼쪽 차로 유지)
        self.reason = 'keep_passing'
      elif self.ret['gap'] < -c.return_pass_margin_m and back_ok and x.lane_change_idle and self.pending is None:
        if x.dist_to_turn_m >= 0:  # 복귀는 분기 근처여도 허용(원래 차선으로 돌아가는 것)
          self.ret.update(phase='returning', moved=False)
          self.reason = f"return:{back}"
          return self._emit(back)

    if self._lever_overtake(x, left_ok):
      self.reason = 'slow:laneLeft'
      return self._emit('laneLeft')

    gate = self._gate(x)
    # K9(12-22): 복귀 요청이 기다리는 중이라도 앞에 서 있는 차가 있으면 그쪽이 먼저
    if self.pending is not None and self.ret is not None and self.ret['phase'] == 'returning' and not gate and self.cooldown <= 0 and \
       x.lane_change_idle and (left_ok or right_ok) and self.stop_t >= c.stop_confirm_s and \
       c.stop_ttc_min <= x.lead_drel / max(x.v_ego, 0.1) <= c.stop_ttc_max:
      self.pending = None
      self.ret.update(phase='passing', wait=c.return_retry_s, moved=False)
    if gate or self.cooldown > 0 or not x.lane_change_idle or self.pending is not None or \
       (self.ret is not None and self.ret.get('phase') == 'going'):
      self.reason = self.reason or (gate or ('cooldown' if self.cooldown > 0 else 'busy'))
      return None

    if self.stop_t >= c.stop_confirm_s:
      ttc = x.lead_drel / max(x.v_ego, 0.1)
      if ttc <= c.stop_ttc_max:
        if ttc < c.stop_ttc_min:
          self.reason = 'stopped_too_close'
          return None
        d = 'laneLeft' if left_ok else ('laneRight' if right_ok else None)
        if d is None:
          self.reason = 'stopped_no_lane'
          return None
        self.reason = f'stopped:{d}'
        return self._emit(d)

    # 추월 중(왼쪽 차로)에는 새 추월만 쉰다. 정지 차량 회피는 위에서 그대로 판단(K9 12-22)
    if self.ret is not None or self.slow_cool > 0:
      self.reason = self.reason or 'busy'
      return None

    if x.tunnel:
      self.reason = 'tunnel'
      return None
    if self.slow_t >= c.slow_confirm_s or self.fast_t >= c.fast_confirm_s:
      if not left_ok:  # 추월은 왼쪽으로만
        self.reason = 'slow_no_left'
        return None
      if x.left_lead_status and 0 < x.left_lead_drel < c.left_look_m and \
         x.left_lead_vlead < x.lead_vlead + c.left_gain_min:
        self.reason = 'slow_left_also_slow'
        return None
      self.ret = {'phase': 'going', 'dir': 'laneLeft', 'gap': x.lead_drel, 'vlead': x.lead_vlead, 't': 0.0}
      self.reason = 'slow:laneLeft'
      return self._emit('laneLeft')
    return None

  def _lever_valid(self, x: AvoidInput):
    """추월할 만한 상황인지(옆 차로가 비었는지는 빼고): 도로 종류·나들목 2km·커브·터널, 앞에 설정 속도보다 느린 차."""
    c = self.cfg
    if x.tunnel or self._gate(replace(x, blinker=False, driver_override=False)):
      return False
    return bool(x.lead_status and x.lead_prob >= c.lead_prob_min and 0 < x.lead_drel <= c.fast_dist_max and
                c.slow_min_vlead <= x.lead_vlead < x.v_cruise - c.lever_margin)

  def _lever_track(self, x: AvoidInput):
    """알림을 띄웠거나 깜빡이를 켜 두고 기다리는 동안(교차검증 12-23):
    - 느린 앞차가 사라지거나 멈춘 차가 나타나거나 도로 조건이 깨지면 0.3초 만에 추월 요청을 거둠
    - 깜빡이를 새로 켜면 그 자리에서 다시 판단
    - 한 번 켠 깜빡이로는 한 번만 옮김. 다 지나간 뒤 오른쪽 차로가 15초 넘게 없으면(합류 등) 복귀를 잊음"""
    if x.lane_change_moving or x.lane_change_done:
      self.lever_used = True
    elif not x.lever_left:
      self.lever_used = False
    edge = x.lever_left and not self.lever_prev
    self.lever_prev = x.lever_left
    ret = self.ret
    if ret is not None and ret['phase'] == 'going' and not x.lane_change_moving and not x.lane_change_done:
      self.lever_bad = 0.0 if self._lever_valid(x) else self.lever_bad + x.dt
      if edge or self.lever_bad >= 0.3 - 1e-6:
        self.ret = self.pending = None
        if not x.lever_left:
          self.slow_cool = self.cfg.refuse_cooldown_s   # 값이 흔들릴 때 알림이 몇 초마다 되풀이되지 않게(깜빡이·정지 차량 회피는 막지 않음)
        self.lever_bad = 0.0
    else:
      self.lever_bad = 0.0
    if ret is not None and ret['phase'] == 'passing':
      # 옆의 긴 화물차가 차선을 가리는 동안은 세지 않음(그 차가 있는 곳이 돌아갈 차로). 10m 넘게 앞선 뒤부터 셈
      ret['no_right'] = 0.0 if x.right_lane or ret['gap'] > -10.0 else ret.get('no_right', 0.0) + x.dt
      if ret['no_right'] > 15.0:
        self._forget()

  def _lever_overtake(self, x: AvoidInput, left_ok):
    """왼쪽 깜빡이를 켰을 때: 알림이 없었어도 앞에 느린 차가 있고 왼쪽이 비면 추월을 시작한다.
    점선 8초·옆 차 확인은 스스로 추월할 때와 같다. 옮긴 뒤 쉬는 60초와 왼쪽 차가 더 빠른지는 묻지 않는다."""
    if not (self.cfg.lever and x.lever_left and left_ok) or self.lever_used or x.driver_override or self.ret is not None or \
       self.pending is not None or not self._lever_valid(x):
      return False
    self.ret = {'phase': 'going', 'dir': 'laneLeft', 'gap': x.lead_drel, 'vlead': x.lead_vlead, 't': 0.0}
    return True

  def manual(self, dt):
    """핸들 보조가 꺼져 진욱님이 직접 운전하는 동안 부른다. 1초 넘으면 복귀 추적을 끝낸다."""
    if self.ret is not None:
      self.ret['off'] = self.ret.get('off', 0.0) + dt
      if self.ret['off'] >= self.cfg.return_touch_s - 1e-6:
        self._forget()

  def _forget(self):
    """복귀 추적을 끝낸다. 이미 낸 복귀 요청도 함께 거둔다."""
    if self.ret is not None and self.ret['phase'] == 'returning':
      self.pending = None
    self.ret = None

  def _retry_return(self):
    self.ret['tries'] = self.ret.get('tries', 1) + 1
    if self.cfg.mode < 4 or self.ret['tries'] > self.cfg.return_tries:
      self.ret = None
    else:
      self.ret.update(phase='passing', wait=self.cfg.return_retry_s, moved=False)

  def _emit(self, d):
    self.pending, self.pending_t = d, 0.0
    self.stop_t = self.slow_t = self.fast_t = 0.0
    return d if self.cfg.mode >= 2 else ('shadow:' + d)
