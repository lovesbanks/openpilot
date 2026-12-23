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
  일반도로·곧은 길·시속 60 이하에서(지나가는 속도는 50까지), 레이더(liveTracks)가 왼쪽에 마주 오는 차를 못 본 상태가 1초 이어지면 왼쪽 선을 최대
  center_cross_max만큼 넘어 비켜간다. 물체 옆에 도달하기 전에 마주 오는 차가 보이면 비켜가기를 거두고 '막힘'으로 돌린다
  (정지는 k9_stop_obstacle이 맡음). K9 레이더는 마주 오는 차를 150~180m에서 잡았다(로그 000001ee·f0 측정).
"""
from dataclasses import dataclass
import bisect
import math

KPH = 1 / 3.6


@dataclass
class EdgeConfig:
  mode: int = 1                  # 0 끔, 1 판단만 기록, 2 비켜가기 조향
  min_speed: float = 15 * KPH
  max_speed: float = 110 * KPH
  veh_half: float = 0.95         # 정차 차량 반폭
  ego_half: float = 0.95         # 내 차 반폭(K9 전폭 약 1.9m)
  clear_margin: float = 1.5      # 원하는 옆 간격(저속). 12-24 진욱님 "넉넉히": 1.2 → 1.5. 12-19 진욱님 "물체에서 1m는 돼야": 0.6 → 1.2(실제 이동이 목표의 약 80%라 최소 1m가 남게)
  clear_margin_hi: float = 1.8   # 원하는 옆 간격(고속) 1.0 → 1.4 → 1.8(12-24)
  busy_margin: float = 1.2       # 비켜 갈 쪽 옆에 차가 있을 때의 옆 간격(저속/고속)과 선에서 띄우는 폭
  busy_margin_hi: float = 1.4
  busy_keep: float = 0.15
  tight_gap: float = 0.6         # 막혔을 때도 차로 안에서 비켜 이만큼은 남으면 시속 30으로 지나가고, 안 되면 6m 앞에 섬(시속 60 이하 일반도로)
  min_margin: float = 1.0        # 차로 안에서 이 간격이 안 나오면 중앙선 넘어 비켜가기(마주 오는 차 시간이 되면), 안 되면 '막힘'·대기.
  min_margin_hi: float = 1.0     # 같은 뜻(고속). 12-19 23:55 진욱님 "1m 이상 간격 못 낼 것 같으면 무조건 중앙선 넘어 피해 가"(전 0.8)
  margin_v_lo: float = 30 * KPH  # 이 속도 이하는 저속 값
  margin_v_hi: float = 80 * KPH  # 이 속도 이상은 고속 값
  edge_zone: float = 0.6         # 차선 선 바깥 이 거리 안이면 대상
  max_offset: float = 1.0        # 최대 비켜가기 폭(차로 안. 선은 넘지 않음) 12-24: 0.8 → 1.0(넓은 차로에서 더)
  follow_max: float = 0.8        # 모델이 비키는 것을 따라갈 때의 최대 폭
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
  center_cross_max: float = 0.25  # 왼쪽 선을 넘는 최대 폭. 12-24 교차검증: 차 중심이 선에 50cm쯤 다가가면 카메라가 옆 차로를 내 차로로
                                  # 바꿔 봐서(000001e9 차로 변경 로그) 왼쪽으로 더 꺾을 수 있음 → 차 중심을 선 70cm 안쪽에 둠(3.3 → 0.25).
                                  # 이보다 더 막은 차는 '막힘'(앞에 서고 왼쪽으로 피하라고 알림)
  over_free: float = 0.5         # 선을 이만큼까지 넘는 것은 마주 오는 차 길을 막지 않는다고 봄(반대 차로 여유 0.8m 안)
  center_clear_s: float = 1.0    # 마주 오는 차 없음이 이만큼 이어져야 시작
  onc_v: float = 70 * KPH        # 마주 오는 차 속도 가정. 호출하는 쪽이 제한속도 + 10(최소 70)으로 바꿈
  onc_range: float = 160.0       # 레이더로 확인할 수 있다고 보는 거리(K9 로그: 마주 오는 차 150~180m에서 잡힘)
  center_pass_v: float = 50 * KPH  # 중앙선 넘어 지나가는 최고 속도(carrot_serv가 이 속도로 제한). 12-24 진욱님: 시속 50(전 30)
  center_slow_v: float = 35 * KPH  # 띄울 수 있는 간격이 1.2m가 안 되면 이 속도까지만
  center_acc: float = 1.0          # 느리게 출발할 때 지나가는 시간을 재는 가속(m/s²)
  center_gap: float = 13.0         # 마주 오는 차를 기다릴 때 물체와 남기는 거리(m)
  center_stop_dec: float = 2.5     # 이 감속으로 물체 앞에 설 수 있으면 마주 오는 차가 보일 때 거둠
  center_min_radius: float = 500.0 # 이보다 굽은 길은 레이더가 마주 오는 차로를 끝까지 못 보므로 넘지 않음(m)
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
  slow_road: bool = False        # 일반도로(제한속도 100 미만)
  side_busy: tuple = (False, False)  # (왼쪽, 오른쪽) 바로 옆에 차가 있음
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
  over: float = 0.0        # 중앙선 쪽 선을 넘는 폭(m)
  moved: bool = False      # 중앙선 쪽으로 충분히 옮겼음(한 번 되면 유지)
  tight: bool = None       # 막힘에서 차로 안으로 비켜 지나갈 수 있음(True)/서야 함(False). 흔들리지 않게 유지
  tight_t: float = 0.0
  lost_t: float = 0.0      # 레이더·카메라에서 안 보인 시간
  flip_t: float = 0.0      # 판단(막힘·중앙선)이 지금과 다르게 나온 시간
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
    self.cap_v = None         # 중앙선 쪽으로 비켜 가는 동안의 속도 상한(m/s)
    self.busy_t = [0.0, 0.0]  # 옆에 차가 있음을 1초 더 기억(깜빡거림 막기)
    self.lane_c = None        # 직전 차로 중심(차선 번호가 바뀌었는지 보는 용도)
    self.center_why = ''      # 중앙선을 못 넘는 까닭(기록용)

  def margins(self, v_ego, busy=False):
    """속도에 따른 (원하는 옆 간격, 최소 옆 간격). busy: 비켜 갈 쪽 옆에 차가 있음."""
    c = self.cfg
    if busy:
      f = min(1.0, max(0.0, (v_ego - c.margin_v_lo) / max(c.margin_v_hi - c.margin_v_lo, 0.1)))
      return c.busy_margin + f * (c.busy_margin_hi - c.busy_margin), c.min_margin + f * (c.min_margin_hi - c.min_margin)
    f = min(1.0, max(0.0, (v_ego - c.margin_v_lo) / max(c.margin_v_hi - c.margin_v_lo, 0.1)))
    return c.clear_margin + f * (c.clear_margin_hi - c.clear_margin), c.min_margin + f * (c.min_margin_hi - c.min_margin)

  def reset(self):
    self.target = None
    self.state = 'idle'
    self.blocked_side = ''

  def _shift_time(self, w):
    """옆으로 w(m) 옮기는 데 걸리는 시간. 폭 변화 속도와 옆 가속 상한 가운데 느린 쪽."""
    c = self.cfg
    return max(w / max(c.center_rate, 0.1), 2.0 * math.sqrt(w / c.max_lat_acc)) if w > 0.0 else 0.0

  def _pass_time(self, d, v):
    """d(m)를 지나는 시간. 느리면 center_acc로 center_pass_v까지 올린다고 봄."""
    c = self.cfg
    v, top, a = max(v, 0.0), c.center_pass_v, c.center_acc
    if v >= top:
      return d / top
    d1 = (top * top - v * v) / (2.0 * a)
    if d <= d1:
      return (math.sqrt(v * v + 2.0 * a * d) - v) / a
    return (top - v) / a + (d - d1) / top

  def _out_time(self, t, v, x, pos):
    """물체가 x(m) 앞일 때부터 다 지나 선 안으로 돌아올 때까지 (시간, 앞으로 가는 거리)."""
    c = self.cfg
    d, tail, tb = x + c.obj_len + 3.0, 5.0 + c.obj_len + 3.0, self._shift_time(max(0.0, t.over - c.over_free))
    tp = self._pass_time(d, v)
    rem = max(0.0, pos - t.offset)
    if rem > 0.15:           # 아직 덜 옮김: 옮기는 동안은 천천히 가므로 그 시간도 셈
      vs = min(self.cfg.center_pass_v, max(5.0 * KPH, max(0.0, x - 5.0) / (self._shift_time(rem) + 0.8)))
      tp = max(tp, self._shift_time(rem) + 0.8 + self._pass_time(tail, min(vs, max(v, vs * 0.7))))
    return tp + tb, d + max(v, d / max(tp, 0.1)) * tb

  def _back_dist(self, v, out):
    """옆으로 out(m) 나가 있다가 선 안으로 돌아와 물체 앞에 서는 데 필요한 거리."""
    return 5.0 + v * v / (2.0 * self.cfg.center_stop_dec) + max(v, 2.0) * (self._shift_time(out) + 0.5)

  def _unseen_ok(self, t, v, pos):
    """레이더 밖(onc_range)에서 막 나타난 차와도 부딪히지 않는지. 되돌아와 물체 앞에 설 수 있는 동안은 거두면 되므로,
    그럴 수 없게 되는 곳부터 물체를 지나 선 안으로 돌아올 때까지만 잰다."""
    c = self.cfg
    # 선을 over_free 넘는 곳까지는 마주 오는 차를 막지 않고 바로 거둘 수 있음. 거기서부터 더 나가 지나가고 돌아올 때까지를 잼
    edge = -(abs(t.offset) - t.over) - c.over_free
    rem = max(0.0, edge - t.offset)
    v = max(v, 2.5)
    need = 5.0 + v * (self._shift_time(rem) + 0.8) if rem > 0.0 else 5.0 + v * v / (2.0 * c.center_stop_dec)
    tt, dd = self._out_time(t, v, min(max(t.x, 0.0), need), min(pos, edge))
    return c.onc_v * tt + dd <= c.onc_range

  def _shift_speed(self, t, pos):
    """물체에 닿기 전에 다 옮길 수 있는 속도(m/s, 시속 5~50, 바로 앞인데 덜 비켰으면 0). pos: 차로 중심 기준 내 위치(오른쪽 +)."""
    if 0.5 < t.x < 4.0 and t.gap0 - pos < 0.5:
      return 0.0                                              # 바로 앞인데 아직 덜 비킴: 더 다가가지 않음(운전자가 이어받음)
    left = max(0.0, pos - t.offset)
    v = max(0.0, t.x - 5.0) / (self._shift_time(left) + 0.8)
    return min(self.cfg.center_pass_v, max(5.0 * KPH, v))

  def _oncoming(self, x):
    """(마주 오는 차 [(거리, 속도)], 넘어도 되는 길인지). 굽은 길에서는 왼쪽 선을 따라 휜 만큼 옮겨서 본다."""
    c = self.cfg
    xs = x.left_line[0]
    y0 = line_at(x.left_line, 3.0)
    onc, same = [], False
    for d, y, vg in x.oncoming:
      if not 0 < d < 250:
        continue
      yl = line_at(x.left_line, min(max(d, xs[0]), xs[-1])) if xs else None
      rel = y - yl if yl is not None else None               # 왼쪽 선 기준(왼쪽 -)
      if vg < -1.0 and (-c.onc_y_max < y < -c.onc_y_min or (rel is not None and -c.onc_y_max < rel < 0.5 + 0.01 * d)):
        onc.append((d, vg))
      elif vg > 2.0 and d < 60.0 and rel is not None and -5.0 < rel < -0.5:
        same = True                                           # 왼쪽 차로 차가 나와 같은 방향: 중앙선이 아님(차선 변경으로 할 일)
    far = 60.0 if x.v_ego <= c.margin_v_lo else 100.0
    ym, ye = line_at(x.left_line, far / 2), line_at(x.left_line, far)
    straight = y0 is not None and ym is not None and ye is not None and abs(ym - (y0 + ye) / 2) <= far * far / (8.0 * c.center_min_radius)
    self.center_why = '' if straight and not same else ('same' if same else 'curve')
    return onc, straight and not same

  def _candidates(self, x: EdgeInput):
    c = self.cfg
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
      busy = bool(x.side_busy[0] if ly >= center else x.side_busy[1])
      clear_margin, min_margin = self.margins(x.v_ego, busy)
      keep = c.busy_keep if busy else 0.0
      if ly >= center:   # 오른쪽 물체
        inner = ly - c.veh_half
        if inner >= yr + c.edge_zone:
          continue       # 갓길 충분히 바깥: 대상 아님
        free = inner - yl
        want = inner - clear_margin - c.ego_half        # 내 차 중심 목표(모델 좌표)
        want = max(want, yl + c.ego_half + keep)          # 왼쪽 선을 넘지 않음
        side = 'R'
      else:              # 왼쪽 물체(중앙분리대 쪽 정차, 일방통행 등)
        inner = ly + c.veh_half
        if inner <= yl - c.edge_zone:
          continue
        free = yr - inner
        want = inner + clear_margin + c.ego_half
        want = min(want, yr - c.ego_half - keep)
        side = 'L'
      blocked = free < 2 * c.ego_half + min_margin
      off = want - center
      t_avail = max(0.0, lx / max(x.v_ego, 1.0) - 1.5)          # 조향 반응 여유 1.5초 제외
      reach = min(abs(off), c.offset_rate * t_avail)            # 그 시간에 비킬 수 있는 폭
      gap_now = (inner - center - c.ego_half) if side == 'R' else (center - inner - c.ego_half)
      late = gap_now + reach < min_margin                    # 시간 부족(처음 확인할 때 한 번만 판단)
      # 최대로 비켜도(시뮬레이션상 실제 이동은 목표의 약 80%) 최소 간격이 안 나오면 비켜가지 않고 알린다
      blocked = blocked or gap_now + 0.8 * min(abs(off), c.max_offset) < min_margin
      center, over = False, 0.0
      if side == 'R':
        off = min(0.0, max(-c.max_offset, off))
        if blocked and c.center_mode and x.center_road_ok and c.center_v_min <= x.v_ego <= c.center_v_max:
          want_c = inner - clear_margin - c.ego_half
          # 많이 넘어야 하면 옆 간격을 최소(1m)까지 줄여 반대 차로로 덜 나감
          want_c = max(want_c, min(inner - min_margin - c.ego_half, yl + c.ego_half - c.center_cross_max))
          if want_c >= yl + c.ego_half - c.center_cross_max - 1e-6 and inner - yl + c.center_cross_max >= 2 * c.ego_half + min_margin:
            center = True                      # 중앙선을 넘으면 지나갈 수 있음
            off = want_c - (yl + yr) / 2
            over = max(0.0, yl - (want_c - c.ego_half))
            blocked = False
            late = False                        # 저속이라 시간은 충분(아래에서 마주 오는 차로 판단)
      else:
        off = max(0.0, min(c.max_offset, off))
      out.append(_Target(side=side, x=lx, y=ly, offset=off, blocked=blocked, late=late, center=center, gap0=gap_now, over=over))
    return out

  def update(self, x: EdgeInput) -> float:
    """곡률 보정값(1/m, 왼쪽 +)을 돌려준다. 모드 1에서는 항상 0."""
    c = self.cfg
    self.blocked_side = ''
    self.busy_t = [1.0 if b else max(0.0, q - x.dt) for b, q in zip(x.side_busy, self.busy_t)]
    x.side_busy = (self.busy_t[0] > 0.0, self.busy_t[1] > 0.0)
    if self.target is not None:
      self.target.x -= x.v_ego * x.dt     # 보이지 않아도 지나갈 때까지 추적
      if self.target.x < -(c.obj_len + c.pass_margin):
        self.target = None                 # 지나감
    t = self.target
    if t is not None and t.confirmed and t.x > 0.0 and (not t.center_go or x.v_ego < 0.5):
      # 물체가 떠났거나 잘못 본 것이면 놓아줌(서 있으면 지나갈 수 없어 저절로 안 지워짐). 레이더에 멈춘 물체가 그 자리에 있는지만 봄
      here = any(abs(d - t.x) < 4.0 and abs(ry - t.y) < 2.0 and abs(rv) < c.stat_v for d, ry, rv in x.radar)
      if not here and any(abs(d - t.x) < 6.0 and abs(ry - t.y) < 2.0 and rv > c.stat_v for d, ry, rv in x.radar):
        t.lost_t = 9.0                                  # 그 차가 출발함: 바로 놓아줌
      t.lost_t = 0.0 if here else t.lost_t + x.dt
      if t.lost_t >= 1.5:
        self.reset()
    # 레이더 값이 그대로 멈춰 있는지(통신 끊김·지연) 확인
    sig = tuple(round(d, 2) for d, _, _ in x.radar)
    if x.radar and sig == self._radar_sig and x.v_ego > 3.0:
      self._radar_same_t += x.dt
    else:
      self._radar_same_t = 0.0
    self._radar_sig = sig
    radar_fresh = self._radar_same_t <= c.radar_stale_s
    # 마주 오는 차: 왼쪽에서 나를 향해 오는(지면 속도 음수) 레이더 물체
    onc, road_open = self._oncoming(x)
    self.onc_near = min(d for d, _ in onc) if onc else None
    self.onc_ok = False
    commit = False
    y0l_, y0r_ = line_at(x.left_line, 3.0), line_at(x.right_line, 3.0)
    pos_ = -(y0l_ + y0r_) / 2 if (y0l_ is not None and y0r_ is not None) else 0.0    # 차로 중심 기준 내 위치(오른쪽 +)
    jump = False
    if y0l_ is not None and y0r_ is not None and min(x.lane_probs) >= 0.3:
      jump = self.lane_c is not None and abs(-pos_ - self.lane_c) > 1.5
      self.lane_c = -pos_
    if jump and (abs(self.offset_cmd) > 0.02 or (self.target is not None and self.target.center_go)):
      # 카메라가 옆 차로를 내 차로로 바꿔 봄: 위치 기준이 틀어졌으므로 비켜가기 보정을 바로 거둠(모델 경로만 따름)
      self.reset()
      self.offset_cmd = self.i_term = self.dk = 0.0
    t0 = self.target
    if t0 is not None and t0.center:
      t_out, d_out = self._out_time(t0, x.v_ego, max(t0.x, 0.0), pos_)   # 물체 끝을 지나 선 안으로 돌아올 때까지
      unseen_ok = self._unseen_ok(t0, x.v_ego, pos_)
      # K9(12-19 진욱님): 마주 오는 차가 보여도 만나는 시간이 넘어갔다 돌아오는 시간 + 3초보다 길면 넘어감
      spare = min(((d - d_out) / -vg - t_out for d, vg in onc), default=99.0)
      seen_ok = spare >= c.onc_buffer_s
      self.onc_ok = unseen_ok and seen_ok and road_open
      if road_open:
        self.center_why = '' if self.onc_ok else ('onc' if not seen_ok else 'far')
      # 넘어간 뒤: 물체 앞에서 내 차로로 돌아올 자리가 없는데 먼저 지나갈 수 있으면 그대로 지나감(선에 걸쳐 서는 것이 더 위험)
      out_now = max(0.0, -pos_ - (abs(t0.offset) - t0.over))
      back_ok = t0.x >= self._back_dist(x.v_ego, out_now)
      # 물체 앞에 설 수도 없으면(감속 3m/s²로도) 지나가는 것 말고는 길이 없음
      stuck = x.v_ego ** 2 / 6.0 > t0.x - 2.0
      commit = seen_ok or (not back_ok and (spare >= 0.0 or stuck))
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
      t = self.target
      if t is not None and t.confirmed and (t.blocked or t.late) and x.slow_road:
        self.state, self.blocked_side = 'blocked', t.side     # 막혀서 느려지거나 섰을 때, 차선이 잠깐 안 보일 때도 판단을 이어 감
      if t is not None and t.center and t.confirmed:
        # 중앙선 쪽으로 가는 중에 차선 인식이 약해져도 마주 오는 차 확인과 속도 제한은 계속함
        if t.center_go and t.x > 2.0 and not commit:
          t.center_go, self.onc_clear_t = False, 0.0
        if not t.center_go:
          self.state = 'centerwait'
    else:
      cands = self._candidates(x) if radar_fresh else []
      t = self.target
      if t is not None:
        match = [k for k in cands if k.side == t.side and abs(k.x - t.x) < 8.0]
        if match:
          m = min(match, key=lambda k: abs(k.x - t.x))
          t.x, t.y, t.gap0 = m.x, m.y, m.gap0
          busy = bool(x.side_busy[0] if t.side == 'R' else x.side_busy[1])
          if busy and t.confirmed and not t.blocked and not t.center:
            m.blocked = m.center = False               # 비켜 가는 중에 옆에 차가 나타남: 덜 비키되 거두지는 않음(느리게 지나감)
          same = (m.blocked, m.center) == (t.blocked, t.center)
          t.flip_t = 0.0 if same else t.flip_t + x.dt
          if not same and not t.center_go and (not t.confirmed or t.flip_t >= 0.3):
            t.blocked, t.center, t.flip_t = m.blocked, m.center, 0.0
            t.offset, t.over, same = m.offset, m.over, True
            if t.center:
              t.late = False                           # 중앙선 쪽은 천천히 지나가므로 처음 판단한 '시간 부족'은 해당 없음
          t.late = m.late if not t.confirmed else t.late and m.late
          if same and (abs(m.offset) > abs(t.offset) or not t.confirmed or (busy and not t.center)):
            t.offset, t.over = m.offset, m.over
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
        # 물체에 닿기 전에 다 옮길 수 있는 속도일 때만(빠르면 정지 판단이 먼저 줄임)
        if (self.onc_clear_t >= c.center_clear_s and x.v_ego <= c.center_v_max + 2 * KPH and
            x.v_ego <= self._shift_speed(t, pos_) + 2.0):
          t.center_go = True
      if t is not None and t.center_go and t.x > 2.0 and not commit:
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
    if self.target is not None and self.target.center_go and self.state in ('nudge', 'hold'):
      # 아직 충분히 옮기지 못했으면 'centermove'(닿기 전에 다 옮길 속도), 옮겼으면 'center'(시속 50까지)
      t = self.target
      if self.state == 'nudge' and ((pos_ - t.offset) < 0.15 or t.gap0 - pos_ >= c.min_margin - 0.1):
        t.moved = True
      self.state = 'center' if t.moved or t.x < -1.0 else 'centermove'
    self.cap_v = None
    tight = False
    if self.state == 'center':
      self.cap_v = c.center_pass_v if self.target.gap0 - self.target.offset >= 1.2 else c.center_slow_v
    elif self.state == 'blocked' and x.slow_road and x.v_ego <= c.center_v_max:
      # 차로 안에서 1m를 못 띄우고 중앙선 쪽으로도 못 감: 비킬 수 있는 만큼 비켜 천천히 지나가거나, 그것도 안 되면 앞에 섬
      t = self.target
      room = t.gap0 + 0.8 * abs(t.offset)
      if t.tight is None:
        t.tight = room >= c.tight_gap + 0.1
      t.tight_t = t.tight_t + x.dt if (room < c.tight_gap - 0.1 if t.tight else room >= c.tight_gap + 0.1) else 0.0
      if t.tight_t >= 0.3 and t.x > (10.0 if t.tight else 20.0):   # 가까워진 뒤에는 바꾸지 않음(비킬 거리가 없음)
        t.tight, t.tight_t = not t.tight, 0.0
      tight = t.tight
      if tight:
        if t.gap0 - (pos_ if t.side == 'R' else -pos_) < c.min_margin:      # 지금 간격이 1m 아래일 때만, 거리에 맞춰 천천히 30까지
          self.cap_v = math.sqrt((30.0 * KPH) ** 2 + 2.0 * 1.5 * max(t.x - 10.0, 0.0))
      elif t.x > 0.0:
        self.cap_v = math.sqrt(2.0 * 1.8 * max(t.x - 6.0, 0.0))
    elif self.state == 'centermove':
      self.cap_v = self._shift_speed(self.target, pos_)
    elif self.state == 'centerwait':
      # 기다리는 동안: 다 옮길 수 있는 속도로 다가가고, 못 넘으면 빠져나올 자리(center_gap)를 남기고 섬(6m까지 붙으면 1.5m를 띄우고 나올 수 없음)
      stop = math.sqrt(2.0 * 1.8 * max(self.target.x - c.center_gap, 0.0))
      self.cap_v = min(self._shift_speed(self.target, pos_), stop) if self.target.x > c.center_gap else 0.0
      if pos_ < -0.3 and self.target.x > 7.0:
        self.cap_v = max(self.cap_v, 8.0 * KPH)      # 거두는 중: 멈추면 옆으로 못 돌아오므로 천천히 움직이며 내 차로로
      if self.center_why == 'far':       # 지금은 빨라서 못 넘음: 넘을 수 있는 속도까지 미리 줄임
        self.cap_v = min(self.cap_v, next((k * KPH for k in range(50, 10, -2) if self._unseen_ok(self.target, k * KPH, pos_)), 50 * KPH) if pos_ > -0.3 else 50 * KPH)
    if c.mode < 2:
      self.cap_v = None               # 판단만 기록할 때는 속도도 바꾸지 않음
    goal = self.target.offset if (self.target is not None and self.state in ('nudge', 'hold', 'center', 'centermove') and not self.target.blocked and not self.target.late and
                                  (not self.target.center or self.target.center_go)) else 0.0
    if (self.target is not None and self.target.center and not self.target.center_go and self.state == 'centerwait' and pos_ < -0.3 and
        self.target.x < self._back_dist(x.v_ego, max(0.0, -pos_ - (abs(self.target.offset) - self.target.over)))):
      goal = max(self.target.offset, pos_)           # 거두다가 물체에 가까움: 물체 쪽으로 더 붙지 않고 그 자리에서 멈춤
    if tight:
      goal = self.target.offset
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
        lim = max(c.follow_max, abs(t_.offset)) if not t_.center_go else 99.0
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
    if self.cap_v is not None:
      mo += f":cap{self.cap_v * 3.6:.0f}"
    if t is not None and t.center and self.center_why:
      mo += f":{self.center_why}"
    if t is not None and not t.center:
      mo += f":gap{self.expected_gap():.1f}"
    return f"K9EV:{self.state}:{where}:off{self.offset_cmd:+.2f}:dk{self.dk * 1000:+.2f}{onc}{mo}"
