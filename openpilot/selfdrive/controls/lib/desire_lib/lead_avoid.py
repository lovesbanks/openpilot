"""K9 앞차 회피(차선 변경 요청) 판단부.

목적: 고속도로에서 (1) 서 있는 차, (2) 느린 앞차를 만나면 옆 차선으로 차선 변경을 '요청'한다.
실제 차선 변경 실행과 옆 차선 안전 확인은 기존 DesireHelper(차선 변경 상태기계)가 맡는다.
이 모듈은 요청 방향('laneLeft' / 'laneRight')만 돌려준다. 느린 앞차 추월 뒤에는 원래 차선 복귀를 요청한다.
서 있는 차를 피한 경우에는 복귀하지 않는다.

외부 의존성이 없어서 로그 재생 시험과 차량 코드에서 똑같이 쓸 수 있다.
모든 수치는 출발값이며 로그 재생 결과로 조정한다(실차 검증 전).
"""
from dataclasses import dataclass

KPH = 1 / 3.6


@dataclass
class AvoidConfig:
  mode: int = 1                     # 0 끔, 1 판단만 기록(그림자), 2 알림(운전자가 레버로 확인하면 기존 기능이 차선 변경)
  min_speed: float = 60 * KPH       # 이 속도 이상에서만 작동
  highway_limit_kph: int = 90       # 내비 제한속도가 이 값 이상이면 고속도로로 간주
  # 서 있는 차
  stop_vlead: float = 7 * KPH       # 앞차 속도가 이 값 미만이면 '서 있음'
  stop_confirm_s: float = 1.0       # 서 있음이 이 시간 이상 이어져야 함
  stop_ttc_max: float = 7.0         # 앞차까지 도달 시간이 이 값 이하일 때 요청 시작
  stop_ttc_min: float = 2.5         # 이보다 가까우면 차선 변경 대신 기존 제동에 맡김
  # 느린 앞차
  slow_margin: float = 20 * KPH     # 설정 속도보다 이만큼 이상 느리면 '느린 앞차'
  slow_confirm_s: float = 8.0       # 느린 상태가 이 시간 이상 이어져야 함
  slow_dist_max: float = 90.0       # 앞차가 이 거리 안에 있을 때만(실제로 막힌 상황)
  slow_min_vlead: float = 30 * KPH  # 이보다 느리면 정체로 보고 추월하지 않음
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
  return_look_m: float = 80.0         # 복귀할 차로 앞쪽 이 거리 안에 느린 차가 또 있으면 복귀하지 않고 계속 추월
  return_slow_margin: float = 5 * KPH  # 그 차가 우리보다 이만큼 이상 느리면 '또 추월할 차'
  stall_cancel_s: float = 15.0        # 추월 중 앞차와의 차이가 줄지 않는 시간이 이만큼이면 추월 취소하고 원래 차로로
  stall_closing: float = 3 * KPH      # 이 속도 차이보다 덜 빠르면 '못 따라잡는 중'
  side_block_front_m: float = 40.0    # 옆 차선 앞쪽 이 거리 안에 차가 있으면 그쪽은 막힘
  side_block_rear_m: float = 15.0     # 옆 차선 뒤쪽 이 거리 안에 차가 있으면 막힘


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


class LeadAvoidJudge:
  def __init__(self, cfg: AvoidConfig = None):
    self.cfg = cfg or AvoidConfig()
    self.stop_t = 0.0
    self.slow_t = 0.0
    self.cooldown = 0.0
    self.pending = None       # 요청 후 상태기계 반응 대기 중인 방향
    self.pending_t = 0.0
    self.ret = None           # 복귀 추적: {'dir','gap','t','vlead'}
    self.reason = ''
    self.ldash_t = 0.0
    self.rdash_t = 0.0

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
    self.reason = ''
    self.ldash_t = self.ldash_t + x.dt if x.left_dashed else 0.0
    self.rdash_t = self.rdash_t + x.dt if x.right_dashed else 0.0
    left_ok = x.left_ok and self.ldash_t >= c.dashed_confirm_s
    right_ok = x.right_ok and self.rdash_t >= c.dashed_confirm_s

    if x.lane_change_done:
      self.cooldown = c.cooldown_s
      if self.ret is not None and self.ret.get('phase') == 'going':
        self.ret['phase'] = 'passing'; self.ret['t'] = 0.0
      elif self.ret is not None and self.ret.get('phase') == 'returning':
        self.ret = None
      self.pending = None

    if self.pending is not None:
      self.pending_t += x.dt
      if not x.lane_change_idle or self.pending_t > 10.0:
        if self.pending_t > 10.0:
          self.cooldown = max(self.cooldown, self.cfg.refuse_cooldown_s)
          if self.ret is not None and self.ret.get('phase') in ('going', 'returning'):
            self.ret = None
        self.pending = None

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

    # 복귀 진행
    if self.ret is not None and self.ret.get('phase') == 'passing':
      self.ret['t'] += x.dt
      self.ret['gap'] -= (x.v_ego - self.ret['vlead']) * x.dt
      back = 'laneRight' if self.ret['dir'] == 'laneLeft' else 'laneLeft'
      back_ok = right_ok if back == 'laneRight' else left_ok
      closing = x.v_ego - self.ret['vlead']
      self.ret['stall'] = self.ret.get('stall', 0.0) + x.dt if closing < c.stall_closing else 0.0
      if self.ret['t'] > c.return_timeout_s or x.driver_override:
        self.ret = None
      elif self.ret['stall'] >= c.stall_cancel_s and self.ret['gap'] > 0 and back_ok and x.lane_change_idle and self.pending is None:
        # K9(12-19): 추월하려던 차가 같이 빨라져 못 지나가면 취소하고 원래 차로로
        self.ret['phase'] = 'returning'
        self.reason = f"cancel:{back}"
        return self._emit(back)
      elif self.ret['gap'] < -c.return_pass_margin_m and back == 'laneRight' and x.right_lead_status and \
           0 < x.right_lead_drel < c.return_look_m and x.right_lead_vlead < x.v_ego - c.return_slow_margin:
        # K9(12-19 진욱님): 돌아갈 차로 앞에 느린 차가 또 있으면 그 차도 마저 추월(왼쪽 차로 유지)
        self.reason = 'keep_passing'
      elif self.ret['gap'] < -c.return_pass_margin_m and back_ok and x.lane_change_idle and self.pending is None:
        if x.dist_to_turn_m >= 0:  # 복귀는 분기 근처여도 허용(원래 차선으로 돌아가는 것)
          self.ret['phase'] = 'returning'
          self.reason = f"return:{back}"
          return self._emit(back)

    gate = self._gate(x)
    if gate or self.cooldown > 0 or not x.lane_change_idle or self.pending is not None or \
       (self.ret is not None and self.ret.get('phase') in ('going', 'passing')):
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

    if self.slow_t >= c.slow_confirm_s:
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

  def _emit(self, d):
    self.pending, self.pending_t = d, 0.0
    self.stop_t = self.slow_t = 0.0
    return d if self.cfg.mode >= 2 else ('shadow:' + d)
