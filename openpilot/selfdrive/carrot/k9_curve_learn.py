"""K9 '내 운전 배우기': 운전자가 직접 속도를 정해 지나간 커브의 옆 방향 가속을 반경별로 모아
커브 목표 속도를 운전자 기준에 맞춘다.

- 배우는 때: 커브(반경 400m 이하가 2초 이상, 시속 30 이상)를 지나는 동안 운전자가 속도를 정한 비율이 70% 이상
  (악셀을 밟았거나 속도 제어가 꺼져 있음)이고 브레이크는 거의 밟지 않은 경우. 한 커브에서 한 개의 값(최대 옆 방향 가속).
- 쓰는 때(모드 2): 제한속도를 지키는 운전자는 완만한 커브에서 '커브 때문에'가 아니라 '제한속도 때문에' 느리게 지난다.
  그런 값으로 커브 속도를 낮추면 필요 이상 감속하므로 자료를 둘로 나눈다.
  (가) 커브가 속도를 정한 통과(제한속도의 60% 이상으로 달리다 진입보다 8% 이상 줄임, 브레이크는 거의 안 밟음) → 같은 반경대 5개 이상이면 그 중앙값 사용.
      낮추는 폭은 기존 설정의 15%까지만(속도로 약 8%), 높이는 쪽은 상한 2.15까지.
  (나) 그 밖의 통과(제한속도에 걸린 것)는 '이만큼은 편하다'는 하한 자료 → 전체 중앙값이 기존 설정보다 높을 때만 사용(높이기만).
  아무리 빨리 배워도 상한 2.15(실제 약 2.5m/s²), 하한 1.2. 자료가 모자란 반경대는 기존 설정(AutoCurveSpeedFactor) 그대로.
- 곡률은 주행 모델이 본 값(커브 속도 계산과 같은 기준)이라 따로 환산하지 않는다.

모드: 0 끔, 1 배우기만(기본), 2 배운 값 적용. 외부 의존성 없음(차량 코드와 시험에서 같이 씀)."""
import json

BINS = ((0, 60), (60, 100), (100, 150), (150, 250), (250, 400))
MIN_SAMPLES = 5
KEEP = 20
BUDGET_LO, BUDGET_HI = 1.2, 2.15
MIN_SPEED = 30 / 3.6
CURVE_ON, CURVE_OFF = 1 / 400, 1 / 500
MIN_DURATION = 2.0


def bin_index(radius):
  for i, (a, b) in enumerate(BINS):
    if a <= radius < b:
      return i
  return None


class CurveLearner:
  def __init__(self, data=""):
    self.samples = [[] for _ in BINS]
    self.bound = [[] for _ in BINS]   # 커브가 속도를 정한 통과만
    self.base = 0.0                   # 기존 설정의 옆 방향 가속(높이기 판단용). 0이면 높이기 안 함
    self.load(data)
    self._reset_event()
    self.dirty = False
    self.last = ""          # 마지막으로 배운 내용(기록용)

  def _reset_event(self):
    self.t = 0.0
    self.n = 0
    self.n_driver = 0
    self.n_brake = 0
    self.peak_k = 0.0
    self.peak_lat = 0.0
    self.sign = 0
    self.v_in = 0.0
    self.v_min = 1e9
    self.n_limit = 0
    self.limit = 0.0
    self.n_under = 0

  def load(self, data):
    try:
      raw = json.loads(data) if data else {}
      for i, key in enumerate(f"{a}-{b}" for a, b in BINS):
        vals = [float(v) for v in raw.get(key, []) if 0.2 <= float(v) <= 4.0]
        self.samples[i] = vals[-KEEP:]
        vals = [float(v) for v in raw.get("b" + key, []) if 0.2 <= float(v) <= 4.0]
        self.bound[i] = vals[-KEEP:]
    except Exception:
      self.samples = [[] for _ in BINS]
      self.bound = [[] for _ in BINS]

  def dump(self):
    out = {f"{a}-{b}": [round(v, 2) for v in s] for (a, b), s in zip(BINS, self.samples)}
    out.update({f"b{a}-{b}": [round(v, 2) for v in s] for (a, b), s in zip(BINS, self.bound) if s})
    return json.dumps(out, separators=(",", ":"))

  def update(self, dt, v_ego, curvature, driver_speed, brake, limit_kph=0.0):
    """매 주기 호출. 커브 하나가 끝나 새 값을 배웠으면 True."""
    k = abs(curvature)
    sign = 1 if curvature > 0 else -1
    in_curve = v_ego >= MIN_SPEED and k >= (CURVE_OFF if self.n else CURVE_ON) and (self.n == 0 or sign == self.sign)
    if in_curve:
      if self.n == 0:
        self.sign = sign
        self.v_in = v_ego
      self.v_min = min(self.v_min, v_ego)
      if limit_kph and limit_kph > 0:
        self.limit = float(limit_kph)
        self.n_limit += 1
        self.n_under += 1 if v_ego * 3.6 < 0.9 * limit_kph else 0
      self.n += 1
      self.t += dt
      self.n_driver += 1 if driver_speed else 0
      self.n_brake += 1 if brake else 0
      self.peak_k = max(self.peak_k, k)
      self.peak_lat = max(self.peak_lat, v_ego * v_ego * k)
      return False
    learned = False
    if self.n and self.t >= MIN_DURATION and self.peak_k > 0:
      i = bin_index(1.0 / self.peak_k)
      if (i is not None and self.n_driver >= 0.7 * self.n and self.n_brake <= 0.1 * self.n and 0.3 <= self.peak_lat <= 4.0):
        self.samples[i] = (self.samples[i] + [self.peak_lat])[-KEEP:]
        # 커브가 속도를 정한 통과: 진입보다 8% 이상 줄였고(브레이크는 거의 안 밟음), 제한속도의 60% 이상으로 달리던 중
        # (정체·신호 대기처럼 커브와 상관없이 느린 경우는 뺀다. 제한속도를 모르면 시속 50 이상일 때만)
        slowed = self.v_in > 0 and self.v_min <= 0.92 * self.v_in
        moving = (self.n_limit >= 0.7 * self.n and self.v_in * 3.6 >= 0.6 * self.limit) or (self.n_limit < 0.7 * self.n and self.v_in * 3.6 >= 50.0)
        under = False
        slowed = slowed and moving
        if slowed or under:
          self.bound[i] = (self.bound[i] + [self.peak_lat])[-KEEP:]
        self.dirty = learned = True
        self.last = f"R{1.0 / self.peak_k:.0f}:lat{self.peak_lat:.2f}:n{len(self.samples[i])}:b{len(self.bound[i])}{'*' if slowed or under else ''}"
    self._reset_event()
    return learned

  def budget(self, curvature):
    """배운 옆 방향 가속(m/s²). 자료가 모자라면 None."""
    k = abs(curvature)
    if k < 1e-6:
      return None
    i = bin_index(1.0 / k)
    if i is None:
      return None
    if len(self.bound[i]) >= MIN_SAMPLES:
      b = sorted(self.bound[i])
      # 배운 값으로 낮추는 폭은 기존 설정의 15%까지만(속도로는 약 8%). 진욱님 목표: 커브에서 과하게 줄이지 않기.
      lo = max(BUDGET_LO, 0.85 * self.base) if self.base > 0.0 else BUDGET_LO
      return min(BUDGET_HI, max(lo, b[len(b) // 2]))
    if len(self.samples[i]) >= MIN_SAMPLES and self.base > 0.0:
      a = sorted(self.samples[i])
      med = min(BUDGET_HI, a[len(a) // 2])
      return med if med > self.base else None
    return None
