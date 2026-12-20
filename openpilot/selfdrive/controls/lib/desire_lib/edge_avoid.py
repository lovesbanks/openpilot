"""K9 길가·갓길 정차 차량 비켜가기 (차선 안에서만).

감지: 주행 모델이 차량으로 본 물체(modelV2.leadsV3) + 레이더가 멈춤 확인(radarState 목록, 지면 속도 ≈ 0)
      + 위치가 내 차선 가장자리(차선 안으로 들어왔거나 선 바깥 0.3m 이내).
      레이더만 보면 기둥·가드레일을 차로 착각하므로(000001ee 영상 확인) 세 조건을 모두 요구한다.
동작: 옆 간격이 확보되면 차선 안에서 반대쪽으로 비켜 지나간다(차선을 넘지 않음, 방향지시등 불필요).
      간격이 부족하면(차선이 막힘) 비켜가지 않고 '막힘'으로 알린다(차선 변경은 운전자가 레버로).
출력: 곡률 보정값(1/m, 왼쪽 +). 모드 1에서는 계산만 하고 0을 낸다.

근거(2026-12-17 조사·측정, 보고서 K9_EDGE_RESEARCH_20261217.md):
  - 옆 간격은 속도에 따라 넓힌다(저속 0.6m → 고속 1.0m). 간격을 못 지키면 비켜가지 않고 알린다.
  - 사람 운전자는 길가 물체가 선에서 약 0.6m 떨어지면 절반만, 1.8m 이상이면 거의 비키지 않는다 → 대상 범위 0.6m.
  - 승객이 편안한 옆 방향 가속 한도 약 0.98m/s² → 상한 0.9.
  - K9 레이더 물체는 50ms마다 갱신(최대 공백 62ms). 저속에서는 레이더의 멈춤 판별이 흔들리므로 확인 시간을 늘린다.
    레이더 값이 0.2초 넘게 그대로면(갱신 4회 누락) 새로 시작하지 않는다.

외부 의존성 없음: 차량 코드와 로그 재생에서 똑같이 쓴다. 수치는 출발값이며 실제 장면 로그로 조정 필요.
좌표: 모델 기준(x 앞 +, y 오른쪽 +). 레이더 yRel(왼쪽 +)은 호출하는 쪽에서 부호를 바꿔 넣는다.

중앙선 넘어 비켜가기(center_mode, 2026-12-17 진욱님 요청):
  도로교통법 제13조 제4항: 장애 등으로 도로 우측 부분을 통행할 수 없으면 중앙선 좌측을 통행할 수 있다(단 좌측을 확인할 수
  있고 반대 방향 교통을 방해하지 않을 것). 그래서 오른쪽 정지 차량 때문에 차로 안에서 비켜갈 수 없을 때만,
  일반도로·시속 30 이하에서, 레이더(liveTracks)가 왼쪽에 마주 오는 차를 못 본 상태가 1초 이어지면 왼쪽 선을 최대
  center_cross_max만큼 넘어 비켜간다. 물체 옆에 도달하기 전에 마주 오는 차가 보이면 비켜가기를 거두고 '막힘'으로 돌린다
  (정지는 k9_stop_obstacle이 맡음). K9 레이더는 마주 오는 차를 150~180m에서 잡았다(로그 000001ee·f0 측정).
"""
from dataclasses import dataclass
import bisect

KPH = 1 / 3.6


@dataclass
class EdgeConfig:
  mode: int = 1                  # 0 끔, 1 판단만 기록, 2 비켜가기 조향
  min_speed: float = 15 * KPH
  max_speed: float = 110 * KPH
  veh_half: float = 0.95         # 정차 차량 반폭
  ego_half: float = 0.95         # 내 차 반폭(K9 전폭 약 1.9m)
  clear_margin: float = 1.2      # 원하는 옆 간격(저속). 12-19 진욱님 "물체에서 1m는 돼야": 0.6 → 1.2(실제 이동이 목표의 약 80%라 최소 1m가 남게)
  clear_margin_hi: float = 1.4   # 원하는 옆 간격(고속) 1.0 → 1.4
  min_margin: float = 1.0        # 차로 안에서 이 간격이 안 나오면 중앙선 넘어 비켜가기(마주 오는 차 시간이 되면), 안 되면 '막힘'·대기.
  min_margin_hi: float = 1.0     # 같은 뜻(고속). 12-19 23:55 진욱님 "1m 이상 간격 못 낼 것 같으면 무조건 중앙선 넘어 피해 가"(전 0.8)
  margin_v_lo: float = 30 * KPH  # 이 속도 이하는 저속 값
  margin_v_hi: float = 80 * KPH  # 이 속도 이상은 고속 값
  edge_zone: float = 0.6         # 차선 선 바깥 이 거리 안이면 대상
  max_offset: float = 0.8        # 최대 비켜가기 폭
  lead_prob: float = 0.5
  stat_v: float = 1.0            # 지면 속도 이하이면 멈춤
  match_dx: float = 6.0          # 모델 차량 ↔ 레이더 물체 매칭 거리
  match_dy: float = 1.5
  look_min: float = 5.0
  look_t: float = 6.0            # 이 시간 안에 도달할 물체만
  look_max: float = 90.0
  confirm_s: float = 0.5         # 확인 시간(레이더 갱신 10회)
  confirm_s_low: float = 0.8     # 저속(30km/h 이하) 확인 시간(레이더 갱신 16회)
  radar_stale_s: float = 0.2     # 레이더 값이 이 시간 넘게 그대로면 새로 시작하지 않음
  obj_len: float = 4.5           # 지나갔다고 볼 거리(차 길이)
  pass_margin: float = 3.0
  offset_rate: float = 0.6       # 비켜가기 폭 변화 속도 m/s
  preview_t: float = 2.5
  kp: float = 2.5
  ki: float = 1.2                # 기본 차선 유지가 중앙으로 되돌리는 힘을 이겨 목표 위치에 도달하게 함(시뮬레이션으로 조정)
  max_lat_acc: float = 0.9       # 보정으로 생기는 횡가속 상한(편안함 한도 약 0.98 아래)
  min_lane_prob: float = 0.5
  # 중앙선 넘어 비켜가기
  center_mode: bool = False
  center_v_min: float = 0.0       # 물체 뒤에 멈춘 상태에서도 시작(천천히 출발하며 비켜감)
  center_rate: float = 1.0         # 중앙선 쪽으로 옮기는 속도 m/s(정지 차량 6m 뒤에서 출발해도 닿기 전에 비키게)
  center_v_max: float = 60 * KPH   # 12-19 진욱님: 시속 60 이하에서 작동(전 30)
  center_cross_max: float = 3.3  # 왼쪽 선을 넘는 최대 폭. 12-19 진욱님: 안전하면 중앙선을 완전히 넘어도 됨(1.2 → 3.3, 차 전체가 반대 차로로)
  center_clear_s: float = 1.0    # 마주 오는 차 없음이 이만큼 이어져야 시작
  onc_v: float = 70 * KPH        # 마주 오는 차 속도 가정(일반도로)
  onc_range: float = 160.0       # 레이더로 확인할 수 있다고 보는 거리(K9 로그: 마주 오는 차 150~180m에서 잡힘)
  center_pass_v: float = 30 * KPH  # 중앙선 넘어 지나가는 속도(carrot_serv가 이 속도로 제한). 12-19 진욱님: 시속 30(전 12)
  onc_y_min: float = 0.5         # 왼쪽(모델 좌표 음수) 이 거리부터
  onc_y_max: float = 9.0
  model_boost: float = 0.3      # 12-19 진욱님: 모델이 스스로 비켜 가면 K9이 이만큼 더 보태 비킴
  model_follow_min: float = 0.15  # 모델 경로가 물체 반대쪽으로 이만큼 넘게 치우쳐 있으면 '모델이 비키는 중'
  onc_buffer_s: float = 3.0      # 마주 오는 차가 있어도, 내가 넘어갔다 돌아오는 시간 + 이 여유보다 만나는 시간이 길면 넘어감


@dataclass
class EdgeInput:
  dt: float
  v_ego: float
  lat_active: bool
  lane_change_active: bool
  driver_steering: bool
  leads: list          # [(prob, x, y, v_ground)]  모델 차량
  radar: list          # [(dRel, y_model, v_ground)] 레이더 물체(목록 전체)
  left_line: tuple     # (xs, ys)  내 차선 왼쪽 선
  right_line: tuple    # (xs, ys)  내 차선 오른쪽 선
  lane_probs: tuple    # (왼쪽 선 확률, 오른쪽 선 확률)
  center_road_ok: bool = False   # 호출 쪽 판단: 일반도로(고속도로 아님), 왼쪽에 같은 방향 차로 없음
  oncoming: tuple = ()           # [(dRel, y_model, v_ground)] 레이더 전체 물체(마주 오는 차 확인용)
  path: tuple = None             # (xs, ys) 주행 모델이 그린 경로(오른쪽 +). 모델이 스스로 비키는지 보는 용도


def line_at(line, x):
  xs, ys = line
  if not xs or x < xs[0] or x > xs[-1]:
    return None
  i = min(max(1, bisect.bisect_left(xs, x)), len(xs) - 1)
  if xs[i] <= xs[i - 1]:
    return None
  f = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
  return ys[i - 1] + f * (ys[i] - ys[i - 1])


@dataclass
class _Target:
  side: str          # 'R' 오른쪽 물체 / 'L' 왼쪽 물체
  x: float           # 앞쪽 거리(추정)
  y: float
  seen_t: float = 0.0
  confirmed: bool = False
  offset: float = 0.0   # 원하는 차선 중심 기준 위치(오른쪽 +)
  blocked: bool = False
  prompted: bool = False
  late: bool = False    # 처음 확인했을 때 비킬 시간이 부족했음 → 비켜가기 대신 알림
  center: bool = False  # 중앙선을 넘어야 지나갈 수 있는 물체
  center_go: bool = False  # 중앙선 넘어 비켜가기를 시작함
  gap0: float = 9.9        # 비키기 전 물체와의 옆 간격(m)


class EdgeAvoider:
  def __init__(self, cfg: EdgeConfig = None):
    self.cfg = cfg or EdgeConfig()
    self.target = None
    self.offset_cmd = 0.0
    self.dk = 0.0
    self.i_term = 0.0
    self.state = 'idle'
    self.blocked_side = ''
    self._radar_sig = None
    self._radar_same_t = 0.0
    self.onc_clear_t = 0.0
    self.onc_near = None
    self.onc_ok = False
    self.model_off = None

  def margins(self, v_ego):
    """속도에 따른 (원하는 옆 간격, 최소 옆 간격)."""
    c = self.cfg
    f = min(1.0, max(0.0, (v_ego - c.margin_v_lo) / max(c.margin_v_hi - c.margin_v_lo, 0.1)))
    return c.clear_margin + f * (c.clear_margin_hi - c.clear_margin), c.min_margin + f * (c.min_margin_hi - c.min_margin)

  def reset(self):
    self.target = None
    self.state = 'idle'
    self.blocked_side = ''

  def _candidates(self, x: EdgeInput):
    c = self.cfg
    clear_margin, min_margin = self.margins(x.v_ego)
    look = min(c.look_max, max(c.look_min + 10.0, x.v_ego * c.look_t + 15.0))
    out = []
    for prob, lx, ly, lv in x.leads:
      if prob < c.lead_prob or not (c.look_min <= lx <= look) or lv > c.stat_v:
        continue
      if not any(abs(d - lx) < c.match_dx and abs(ry - ly) < c.match_dy and abs(rv) < c.stat_v for d, ry, rv in x.radar):
        continue  # 레이더로 멈춤 확인 안 됨
      yl, yr = line_at(x.left_line, lx), line_at(x.right_line, lx)
      if yl is None or yr is None or not 2.5 <= yr - yl <= 4.6:
        continue
      center = (yl + yr) / 2
      if ly >= center:   # 오른쪽 물체
        inner = ly - c.veh_half
        if inner >= yr + c.edge_zone:
          continue       # 갓길 충분히 바깥: 대상 아님
        free = inner - yl
        want = inner - clear_margin - c.ego_half        # 내 차 중심 목표(모델 좌표)
        want = max(want, yl + c.ego_half)                 # 왼쪽 선을 넘지 않음
        side = 'R'
      else:              # 왼쪽 물체(중앙분리대 쪽 정차, 일방통행 등)
        inner = ly + c.veh_half
        if inner <= yl - c.edge_zone:
          continue
        free = yr - inner
        want = inner + clear_margin + c.ego_half
        want = min(want, yr - c.ego_half)
        side = 'L'
      blocked = free < 2 * c.ego_half + min_margin
      off = want - center
      t_avail = max(0.0, lx / max(x.v_ego, 1.0) - 1.5)          # 조향 반응 여유 1.5초 제외
      reach = min(abs(off), c.offset_rate * t_avail)            # 그 시간에 비킬 수 있는 폭
      gap_now = (inner - center - c.ego_half) if side == 'R' else (center - inner - c.ego_half)
      late = gap_now + reach < min_margin                    # 시간 부족(처음 확인할 때 한 번만 판단)
      # 최대로 비켜도(시뮬레이션상 실제 이동은 목표의 약 80%) 최소 간격이 안 나오면 비켜가지 않고 알린다
      blocked = blocked or gap_now + 0.8 * min(abs(off), c.max_offset) < min_margin
      center = False
      if side == 'R':
        off = min(0.0, max(-c.max_offset, off))
        if blocked and c.center_mode and x.center_road_ok and c.center_v_min <= x.v_ego <= c.center_v_max:
          want_c = inner - clear_margin - c.ego_half
          if want_c >= yl + c.ego_half - c.center_cross_max and inner - yl + c.center_cross_max >= 2 * c.ego_half + min_margin:
            center = True                      # 중앙선을 넘으면 지나갈 수 있음
            off = want_c - (yl + yr) / 2
            blocked = False
            late = False                        # 저속이라 시간은 충분(아래에서 마주 오는 차로 판단)
      else:
        off = max(0.0, min(c.max_offset, off))
      out.append(_Target(side=side, x=lx, y=ly, offset=off, blocked=blocked, late=late, center=center, gap0=gap_now))
    return out

  def update(self, x: EdgeInput) -> float:
    """곡률 보정값(1/m, 왼쪽 +)을 돌려준다. 모드 1에서는 항상 0."""
    c = self.cfg
    self.blocked_side = ''
    if self.target is not None:
      self.target.x -= x.v_ego * x.dt     # 보이지 않아도 지나갈 때까지 추적
      if self.target.x < -(c.obj_len + c.pass_margin):
        self.target = None                 # 지나감
    # 레이더 값이 그대로 멈춰 있는지(통신 끊김·지연) 확인
    sig = tuple(round(d, 2) for d, _, _ in x.radar)
    if x.radar and sig == self._radar_sig and x.v_ego > 3.0:
      self._radar_same_t += x.dt
    else:
      self._radar_same_t = 0.0
    self._radar_sig = sig
    radar_fresh = self._radar_same_t <= c.radar_stale_s
    # 마주 오는 차: 왼쪽에서 나를 향해 오는(지면 속도 음수) 레이더 물체 중 가장 가까운 것
    onc = [(d, vg) for d, y, vg in x.oncoming if vg < -1.0 and 0 < d < 250 and -c.onc_y_max < y < -c.onc_y_min]
    self.onc_near = min(d for d, _ in onc) if onc else None
    self.onc_ok = False
    t0 = self.target
    if t0 is not None and t0.center:
      v_pass = max(min(x.v_ego, c.center_v_max), c.center_pass_v)
      t_pass = (max(t0.x, 0.0) + c.obj_len + 3.0) / v_pass    # 물체 끝을 지날 때까지
      t_back = abs(t0.offset) / max(c.center_rate, 0.1)        # 다시 내 차로로 돌아오는 시간
      t_need = t_pass + t_back + c.onc_buffer_s
      # 레이더에 아직 안 보이는 먼 차(시속 70 가정)도 그 시간 안에 못 오는지
      unseen_ok = c.onc_v * t_pass + 20.0 <= c.onc_range
      # K9(12-19 진욱님): 마주 오는 차가 보여도 만나는 시간이 넘어갔다 돌아오는 시간 + 3초보다 길면 넘어감
      seen_ok = all(d / max(v_pass - vg, 0.5) >= t_need for d, vg in onc)
      self.onc_ok = unseen_ok and seen_ok
      clear = self.onc_ok and radar_fresh
      self.onc_clear_t = self.onc_clear_t + x.dt if clear else 0.0
    else:
      self.onc_clear_t = 0.0
    centering = t0 is not None and t0.center and (t0.center_go or self.onc_clear_t > 0)
    v_lo = c.center_v_min if centering or (t0 is not None and t0.center) else c.min_speed
    gate_ok = (c.mode > 0 and x.lat_active and not x.lane_change_active and not x.driver_steering and
               v_lo <= x.v_ego <= c.max_speed and min(x.lane_probs) >= c.min_lane_prob)
    if not gate_ok:
      if x.driver_steering or x.lane_change_active or not x.lat_active or c.mode == 0:
        self.reset()
      # 차선 인식이 잠깐 약해지는 정도면(차 옆을 지날 때 흔함) 확인된 목표는 유지
      self.state = 'hold' if (self.target is not None and self.target.confirmed) else 'gate'
    else:
      cands = self._candidates(x) if radar_fresh else []
      t = self.target
      if t is not None:
        match = [k for k in cands if k.side == t.side and abs(k.x - t.x) < 8.0]
        if match:
          m = min(match, key=lambda k: abs(k.x - t.x))
          t.x, t.y, t.gap0 = m.x, m.y, m.gap0
          if not t.center_go and not t.center:
            t.blocked, t.center = m.blocked, m.center
            if t.center:
              t.late = False                           # 중앙선 쪽은 천천히 지나가므로 처음 판단한 '시간 부족'은 해당 없음
          elif t.center and not t.center_go and not m.center and not m.blocked:
            t.center, t.blocked = False, False         # 차로 안에서 지나갈 수 있게 됨
          if not t.confirmed:
            t.late = m.late
          t.offset = m.offset if abs(m.offset) > abs(t.offset) or not t.confirmed else t.offset
          t.seen_t += x.dt
        elif not t.confirmed:
          self.target = t = None
      if self.target is None and cands:
        k = min(cands, key=lambda z: z.x)
        self.target = k
      t = self.target
      if t is not None and not t.confirmed and t.seen_t >= (c.confirm_s_low if x.v_ego <= c.margin_v_lo else c.confirm_s):
        t.confirmed = True
      if t is not None and t.confirmed and t.center and not t.center_go:
        # 물체 옆에 닿기 전에는 마주 오는 차가 없음이 이어질 때만 시작. 보이면 '막힘'(정지)으로
        if self.onc_clear_t >= c.center_clear_s and x.v_ego <= c.center_v_max + 2 * KPH:
          t.center_go = True
      if t is not None and t.center_go and t.x > 2.0 and not self.onc_ok:
        t.center_go = False                  # 옆에 닿기 전에 시간이 모자라게 됨(마주 오는 차가 가까워짐): 거두고 다시 기다린다
        self.onc_clear_t = 0.0
      if t is not None and t.confirmed:
        if t.center and not t.center_go:
          self.state = 'centerwait'          # 중앙선 넘을 준비(마주 오는 차 확인 중). 정지 판단은 '막힘'과 같게 본다
        elif t.blocked or t.late:
          self.state = 'blocked'
          self.blocked_side = t.side
        else:
          self.state = 'nudge'
      else:
        self.state = 'watch' if t is not None else 'idle'

    # 목표 비켜가기 폭(천천히 변경)
    if self.target is not None and self.target.center_go and self.state == 'nudge':
      # 아직 충분히 옮기지 못했으면 'centermove'(아주 천천히), 옮겼으면 'center'(시속 12로 지나감)
      y0l_, y0r_ = line_at(x.left_line, 3.0), line_at(x.right_line, 3.0)
      pos_ = -(y0l_ + y0r_) / 2 if (y0l_ is not None and y0r_ is not None) else 0.0
      self.state = 'center' if (pos_ - self.target.offset) < 0.15 or self.target.x < -1.0 else 'centermove'
    goal = self.target.offset if (self.target is not None and self.state in ('nudge', 'hold', 'center', 'centermove') and not self.target.blocked and not self.target.late and
                                  (not self.target.center or self.target.center_go)) else 0.0
    # K9(12-19 진욱님): 모델이 스스로 물체 반대쪽으로 비켜 가면, 그 위치에서 model_boost만큼 더 비킨 곳을 목표로(K9 목표보다 더 멀면)
    self.model_off = None
    t_ = self.target
    if (t_ is not None and t_.confirmed and x.path is not None and t_.x > 1.0 and not t_.blocked and
        self.state in ('nudge', 'hold', 'center', 'centermove')):
      py = line_at(x.path, t_.x)
      yl_, yr_ = line_at(x.left_line, t_.x), line_at(x.right_line, t_.x)
      if py is not None and yl_ is not None and yr_ is not None:
        mo = py - (yl_ + yr_) / 2             # 물체 위치에서 모델 경로의 차로 중심 기준 위치(오른쪽 +)
        self.model_off = mo
        lim = c.max_offset if not t_.center_go else 99.0
        if t_.side == 'R' and mo < -c.model_follow_min:
          goal = min(goal, max(-lim if not t_.center_go else t_.offset, mo - c.model_boost))
        elif t_.side == 'L' and mo > c.model_follow_min:
          goal = max(goal, min(lim, mo + c.model_boost))
    step = (c.center_rate if (self.target is not None and self.target.center_go) else c.offset_rate) * x.dt
    self.offset_cmd += max(-step, min(step, goal - self.offset_cmd))

    # 운전자가 핸들을 잡았거나, 차선 변경 중이거나, 조향 제어가 꺼져 있으면 보정을 즉시 0으로(운전자·차선변경과 반대로 조향하지 않게)
    if x.driver_steering or x.lane_change_active or not x.lat_active or c.mode == 0:
      self.offset_cmd = 0.0
      self.i_term = 0.0
      self.dk = 0.0
      return 0.0

    # 차선 기준 내 위치 → 곡률 보정(닫힌 루프)
    self.dk = 0.0
    if abs(self.offset_cmd) <= 0.02:
      self.i_term = 0.0
    y0l, y0r = line_at(x.left_line, 3.0), line_at(x.right_line, 3.0)
    if abs(self.offset_cmd) > 0.02 and y0l is not None and y0r is not None and x.v_ego > 1.0:
      pos = -(y0l + y0r) / 2               # 차선 중심 기준 내 위치(오른쪽 +)
      err = self.offset_cmd - pos          # 오른쪽으로 더 가야 할 거리
      L = max(10.0, x.v_ego * c.preview_t)
      if goal != 0.0 and abs(err) < 0.25:   # 목표 근처에서만 적분(넘어가기 방지)
        self.i_term = max(-0.6, min(0.6, self.i_term + c.ki * err * x.dt))
      elif goal != 0.0:
        pass
      else:
        self.i_term *= max(0.0, 1.0 - x.dt / 0.7)   # 복귀할 때는 서서히 풀기
      dk = -(c.kp * err + self.i_term) * 2.0 / (L * L)     # 곡률 왼쪽 + → 오른쪽 이동은 음수
      lim = c.max_lat_acc / max(x.v_ego * x.v_ego, 1.0)
      self.dk = max(-lim, min(lim, dk))
    return self.dk if c.mode >= 2 else 0.0

  def expected_gap(self):
    """비켜 지나갈 때 예상 옆 간격(m). 실제 이동은 목표의 약 80%."""
    t = self.target
    if t is None:
      return 9.9
    return t.gap0 + 0.8 * abs(t.offset if not t.blocked else 0.0)

  def log(self):
    t = self.target
    if t is None and abs(self.offset_cmd) < 0.02:
      return ''
    where = f"{t.side}{t.x:.0f}m/{t.y:+.1f}" if t is not None else '-'
    onc = f":onc{self.onc_near:.0f}" if self.onc_near is not None else ""
    mo = f":mdl{self.model_off:+.2f}" if self.model_off is not None else ""
    if t is not None and not t.center:
      mo += f":gap{self.expected_gap():.1f}"
    return f"K9EV:{self.state}:{where}:off{self.offset_cmd:+.2f}:dk{self.dk * 1000:+.2f}{onc}{mo}"
