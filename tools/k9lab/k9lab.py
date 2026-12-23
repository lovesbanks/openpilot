#!/usr/bin/env python3
"""K9 로그 분석 도구 모음(k9lab). 노트북 D:\\K9_LogAnalysis 에서 돌린다. 클라우드 Claude가 2026-12-18에 쓰던 분석을 한데 묶음.

사용(노트북 리눅스 작업 공간):
  bash tools/k9lab/run.sh <명령> [옵션]
명령:
  report   구간 요약(자동조향·오토크루즈 비율, 커브, 차선변경, K9 기록, 경고, 온도·CPU, 멈춘 프로세스)
  turns    교차로 회전(회전각, 속도, 목표 대비 실제 회전, 손 힘, 출력 포화) + 조향 모터 일시 정지
  atc      경로 차선변경(분기·회전)을 누가 시작했는지(시작 뒤 2.5초 최대 손 힘 150 이상이면 운전자)
  lane     차로 안 위치(직선·좌우 커브, 반경·속도별) — 설정 조합(SAD·SR·카메라 보정)별로 묶음
  marks    K9 기능이 실제로 작동한 기록(desireLog K9…)과 그때 K9 설정값
  learn    내 운전 배우기 후보(운전자가 속도를 정한 커브, 커브가 속도를 정한 통과)
  compare  콤마와 진욱님 운전 비교(기록만): 오토크루즈·자동조향 중 진욱님이 손댄 곳, 직접 운전할 때 콤마 판단과 크게 달랐던 곳 + 위치
  replay   지금 소스 코드로 로그를 다시 돌려 차선변경 판단·K9 기록·오류를 셈(--set 키=값 으로 설정 바꿔 비교)
  ts       한 구간의 시간별 값(--seg 이름 --t0 --t1)
  summary  위 결과를 모아 보여 줌(--what report|turns|atc|lane|marks|learn|compare|replay)
공통 옵션: --only 문자열(구간 이름에 포함된 것만, 쉼표로 여러 개), --budget 초(기본 150, 넘으면 멈추고 다음 실행 때 이어서), --redo(다시 계산)
결과: LOG_ANALYSIS/K9LAB/<명령>/<구간>.json (구간별 저장, 다시 돌리면 남은 것만 계산)
원본 로그는 읽기만 한다.
"""
import argparse, glob, json, math, os, sys, time, collections

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = os.environ.get('K9_BASE') or os.path.abspath(os.path.join(HERE, '..', '..'))   # D:\K9_LogAnalysis (저장소 안에서 쓸 때는 K9_BASE 지정)
LOGS = os.path.join(BASE, 'DRIVING_LOGS', 'ORIGINAL')
OUT = os.path.join(BASE, 'LOG_ANALYSIS', 'K9LAB')


def newest_src():
  cands = sorted(glob.glob(os.path.join(BASE, 'tools', 'k9lab_env', 'src_*')), key=os.path.getmtime)
  return cands[-1] if cands else None


SRC = os.environ.get('OP_ROOT') or newest_src()
if not SRC:
  sys.exit('소스가 없습니다: bash tools/k9lab/update_src.sh 먼저 실행')
os.environ['OP_ROOT'] = SRC
sys.path.insert(0, SRC)
sys.path.insert(0, os.path.join(HERE, 'stub'))
import params_stub  # noqa: E402
import zstandard  # noqa: E402
from openpilot.cereal import log  # noqa: E402


def events(path):
  data = zstandard.ZstdDecompressor().stream_reader(open(path, 'rb')).read()
  for e in log.Event.read_multiple_bytes(data, traversal_limit_in_words=2 ** 62):
    try:
      w = e.which()
    except Exception:
      continue
    yield w, e


def seg_name(p):
  return os.path.basename(p)[:-len('--rlog.zst')]


def seg_files(only=None):
  fs = glob.glob(os.path.join(LOGS, '*--rlog.zst'))
  def key(p):
    a = seg_name(p).split('--')
    return (a[0], int(a[2]) if a[2].isdigit() else 0)
  fs.sort(key=key)
  if only:
    pats = [x for x in only.split(',') if x]
    fs = [f for f in fs if any(p in seg_name(f) for p in pats)]
  return fs


def init_params(e):
  d = {}
  for en in e.initData.params.entries:
    v = en.value
    try:
      d[en.key] = v.decode() if isinstance(v, bytes) else str(v)
    except Exception:
      pass
  return d


# ---------------------------------------------------------------- report
def cmd_report(path, a):
  r = dict(seg=seg_name(path), commit='', n=0, eng=0, long=0, gas=0, brake=0, v=0.0, press=0, lc=[], curves=[], k9=collections.Counter(),
           alerts=set(), tmax=0, cpu=0, notrun=set(), mdps=0)
  cs = cc = cm = None; prev_lc = None; curve = None; t0 = None; prev_f = False
  P = {}
  for w, e in events(path):
    t = e.logMonoTime * 1e-9
    if w == 'initData':
      r['commit'] = e.initData.gitCommit[:7]; P = init_params(e)
    elif w == 'carState':
      cs = e.carState
      if cs.steerFaultTemporary and not prev_f: r['mdps'] += 1
      prev_f = cs.steerFaultTemporary
    elif w == 'carControl': cc = e.carControl
    elif w == 'carrotMan': cm = e.carrotMan
    elif w == 'selfdriveState':
      s = e.selfdriveState
      if s.alertText1 and str(s.alertStatus) != 'normal': r['alerts'].add(f'{s.alertText1}/{s.alertText2}'[:60])
    elif w == 'deviceState':
      d = e.deviceState
      r['tmax'] = max(r['tmax'], max(d.cpuTempC) if len(d.cpuTempC) else 0)
      if len(d.cpuUsagePercent): r['cpu'] = max(r['cpu'], sum(d.cpuUsagePercent) / len(d.cpuUsagePercent))
    elif w == 'managerState':
      for p in e.managerState.processes:
        if p.shouldBeRunning and not p.running: r['notrun'].add(p.name)
    elif w == 'modelV2' and cs is not None and cc is not None:
      if t0 is None: t0 = t
      m = e.modelV2; v = cs.vEgo; r['n'] += 1; r['v'] += v
      r['eng'] += cc.latActive; r['long'] += cc.longActive; r['gas'] += cs.gasPressed; r['brake'] += cs.brakePressed
      r['press'] += bool(cs.steeringPressed and cc.latActive)
      lc = str(m.meta.laneChangeState)
      if lc != prev_lc and prev_lc is not None:
        r['lc'].append(dict(t=round(t - t0, 1), s=lc, d=str(m.meta.laneChangeDirection), atc=cm.atcType if cm else '', dist=cm.xDistToTurn if cm else 0, v=round(v * 3.6)))
      prev_lc = lc
      for part in m.meta.desireLog.split(' |')[1:]:
        r['k9'][part.split(':')[0]] += 1
      if v > 8 and len(m.orientationRate.z):
        k = m.orientationRate.z[0] / v
        ll, rr = m.laneLines[1], m.laneLines[2]
        ok = m.laneLineProbs[1] > 0.5 and m.laneLineProbs[2] > 0.5
        off = -(ll.y[0] + rr.y[0]) / 2 if ok else None
        drv = cs.gasPressed or not cc.longActive
        if abs(k) > 1 / 400:
          if curve is None: curve = dict(t=round(t - t0, 1), rmin=1e9, vin=round(v * 3.6), vmin=999, ay=0, offs=[], drv=0, n=0, dirn='좌' if k > 0 else '우')
          curve['rmin'] = min(curve['rmin'], 1 / abs(k)); curve['vmin'] = min(curve['vmin'], v * 3.6); curve['ay'] = max(curve['ay'], abs(k) * v * v)
          curve['n'] += 1; curve['drv'] += drv
          if off is not None and cc.latActive: curve['offs'].append(off)
        elif curve is not None:
          if curve['n'] >= 40:
            o = curve.pop('offs')
            curve.update(rmin=round(curve['rmin']), vmin=round(curve['vmin']), ay=round(curve['ay'], 2), drv=round(curve['drv'] / curve['n'], 2),
                         off_max=round(max(o, key=abs), 2) if o else None, sec=round(curve['n'] * 0.05, 1))
            curve.pop('n'); r['curves'].append(curve)
          curve = None
  n = max(1, r['n'])
  return dict(seg=r['seg'], commit=r['commit'], min=round(n * 0.05 / 60, 1), v_avg=round(r['v'] / n * 3.6), eng=round(r['eng'] / n, 2),
              long=round(r['long'] / n, 2), gas_s=round(r['gas'] * 0.05), brake_s=round(r['brake'] * 0.05), press_s=round(r['press'] * 0.05, 1),
              lc=r['lc'], curves=r['curves'], k9=dict(r['k9']), alerts=sorted(r['alerts']), temp_max=round(r['tmax']), cpu_max=round(r['cpu']),
              not_running=sorted(r['notrun']), mdps_faults=r['mdps'],
              params={k: P.get(k) for k in ('CustomSteerMax', 'CustomSR', 'SteerActuatorDelay', 'CameraYawTrimDeg', 'K9PresetVersion')})


# ---------------------------------------------------------------- turns
def cmd_turns(path, a):
  rows = []; cs = cc = ctl = cm = lp = ao = None; P = {}; commit = ''
  faults = []; prev_f = False; hist = collections.deque(maxlen=120)
  for w, e in events(path):
    if w == 'initData': commit = e.initData.gitCommit[:7]; P = init_params(e)
    elif w == 'carState':
      cs = e.carState
      if cs.steerFaultTemporary and not prev_f and hist:
        k = 0
        for x in reversed(hist):
          if x > 0.6: k += 1
          else: break
        faults.append(dict(hi_torque_frames=k, ang=round(abs(cs.steeringAngleDeg)), v=round(cs.vEgo * 3.6)))
      prev_f = cs.steerFaultTemporary
    elif w == 'carControl': cc = e.carControl
    elif w == 'controlsState': ctl = e.controlsState
    elif w == 'carrotMan': cm = e.carrotMan
    elif w == 'livePose': lp = e.livePose
    elif w == 'carOutput':
      ao = e.carOutput; hist.append(abs(ao.actuatorsOutput.torque))
    elif w == 'modelV2' and None not in (cs, cc, ctl, lp):
      rows.append((e.logMonoTime * 1e-9, cs.vEgo, cs.steeringAngleDeg, lp.angularVelocityDevice.z, cs.steeringTorque, int(cs.steeringPressed),
                   int(cc.latActive), ctl.desiredCurvature, abs(ao.actuatorsOutput.torque) if ao else 0.0, cm.atcType if cm else ''))
  T = []; i = 0; n = len(rows)
  while i < n:
    r = rows[i]
    if r[1] < 9.0 and abs(r[3]) > 0.12:
      j = i; h = 0.0
      while j < n - 1 and (abs(rows[j][3]) > 0.05 or rows[j][1] < 1.0) and rows[j][0] - r[0] < 25:
        h += rows[j][3] * (rows[j + 1][0] - rows[j][0]); j += 1
      if abs(h) > math.radians(55):
        sg = rows[i:j + 1]; act = [x for x in sg if x[6] and x[1] > 0.5]
        tot = sum(abs(x[7]) for x in act if abs(x[7]) > 0.02)
        ach = sum(x[3] / max(x[1], 1.0) * math.copysign(1, x[7]) for x in act if abs(x[7]) > 0.02)
        T.append(dict(t=round(r[0] - rows[0][0], 1), deg=round(math.degrees(h)), dir='좌' if h > 0 else '우', dur=round(sg[-1][0] - r[0], 1),
                      vmin=round(min(x[1] for x in sg) * 3.6), vavg=round(sum(x[1] for x in sg) / len(sg) * 3.6), angmax=round(max(abs(x[2]) for x in sg)),
                      auto=round(sum(x[6] for x in sg) / len(sg), 2), hand=round(sum(x[5] for x in act) / max(1, len(act)), 2),
                      hand_max=round(max(abs(x[4]) for x in sg)), out95=round(sum(1 for x in act if x[8] > 0.95) / max(1, len(act)), 2),
                      track=round(ach / tot, 2) if tot > 0 else None, atc=max((x[9] for x in sg), key=len)))
      i = j + 1
    else:
      i += 1
  return dict(seg=seg_name(path), commit=commit, turns=T, mdps_faults=faults,
              params={k: P.get(k) for k in ('CustomSteerMax', 'CustomSR', 'K9LowSpeedPlanSteer', 'K9LowSpeedPlanGain', 'LatSuspendAngleDeg')})


# ---------------------------------------------------------------- atc
def cmd_atc(path, a):
  out = []; cs = cm = None; prev = None; ts = None; mx = 0; info = None; pre_t = None; t0 = None
  for w, e in events(path):
    t = e.logMonoTime * 1e-9
    if w == 'carState': cs = e.carState
    elif w == 'carrotMan': cm = e.carrotMan
    elif w == 'modelV2' and cs is not None and cm is not None:
      if t0 is None: t0 = t
      st = str(e.modelV2.meta.laneChangeState)
      if ts is not None:
        if t - ts < 2.5: mx = max(mx, abs(cs.steeringTorque))
        else: info['hand_max_2_5s'] = int(mx); info['who'] = '운전자' if mx >= 150 else '자동'; out.append(info); ts = None
      if st != prev:
        if st == 'preLaneChange': pre_t = t
        if st == 'laneChangeStarting' and any(x in cm.atcType for x in ('fork', 'atc', 'turn')):
          ts = t; mx = abs(cs.steeringTorque)
          info = dict(t=round(t - t0, 1), atc=cm.atcType, dist=cm.xDistToTurn, v=round(cs.vEgo * 3.6), dir=str(e.modelV2.meta.laneChangeDirection),
                      blinker=int(cs.leftBlinker) + 2 * int(cs.rightBlinker), cruise=int(cs.cruiseState.enabled),
                      wait_s=round(t - pre_t, 1) if pre_t else None, limit=cm.nRoadLimitSpeed)
        prev = st
  if ts is not None:
    info['hand_max_2_5s'] = int(mx); info['who'] = '운전자' if mx >= 150 else '자동'; out.append(info)
  return dict(seg=seg_name(path), lane_changes=out)


# ---------------------------------------------------------------- lane
def cmd_lane(path, a):
  P = {}; cs = cc = None; S = collections.defaultdict(lambda: [0, 0.0, 0.0])
  for w, e in events(path):
    if w == 'initData': P = init_params(e)
    elif w == 'carState': cs = e.carState
    elif w == 'carControl': cc = e.carControl
    elif w == 'modelV2' and cs is not None and cc is not None:
      m = e.modelV2; v = cs.vEgo
      if not cc.latActive or cs.steeringPressed or v < 11 or str(m.meta.laneChangeState) != 'off' or not len(m.orientationRate.z): continue
      yl, yr = m.laneLines[1].y[0], m.laneLines[2].y[0]; wdt = yr - yl
      if m.laneLineProbs[1] < 0.5 or m.laneLineProbs[2] < 0.5 or not 2.8 < wdt < 4.2: continue
      k = m.orientationRate.z[0] / v; off = -(yl + yr) / 2
      if abs(k) < 1 / 2500: key = '직선'
      else:
        rr = 1 / abs(k)
        band = 'R<200' if rr < 200 else 'R200~400' if rr < 400 else 'R400~800' if rr < 800 else 'R800~2500'
        key = f"{'우' if k < 0 else '좌'}커브 {band} {'시속65↑' if v >= 18 else '시속40~65'}"
      s = S[key]; s[0] += 1; s[1] += off; s[2] += off * off
  conf = f"SAD{P.get('SteerActuatorDelay')} SR{P.get('CustomSR')} YAW{P.get('CameraYawTrimDeg')}"
  return dict(seg=seg_name(path), conf=conf, stats={k: v for k, v in S.items()})


# ---------------------------------------------------------------- marks
def cmd_marks(path, a):
  c = collections.Counter(); ex = {}; P = {}; last = None; src = collections.Counter()
  for w, e in events(path):
    if w == 'initData': P = {k: v for k, v in init_params(e).items() if k.startswith('K9') and 'Data' not in k}
    elif w == 'carrotMan':
      s = e.carrotMan.desiredSource
      if s.startswith('k9'): src[s] += 1
    elif w == 'modelV2':
      dl = e.modelV2.meta.desireLog
      if ' |K9' in dl and dl != last:
        for part in dl.split(' |')[1:]:
          k = part.split(':')[0] + ':' + (part.split(':')[1] if ':' in part else '')
          c[k] += 1; ex.setdefault(k, part[:70])
      last = dl
  return dict(seg=seg_name(path), params=P, marks=dict(c), examples=ex, k9_speed_source=dict(src))


# ---------------------------------------------------------------- compare
CMP_KO = {'gas': '악셀 밟음(크루즈가 느림)', 'brake': '브레이크 밟음(크루즈가 늦음)', 'steer': '핸들 거듦', 'path': '길이 다름(직접 운전)',
          'would_brake': '콤마였으면 줄였을 곳', 'would_go': '콤마였으면 안 줄였을 곳'}


def cmd_compare(path, a):
  """한 구간에서 진욱님과 콤마가 달랐던 곳. 콤마 판단 = modelV2.action(모델이 낸 곡률·가속). 실제로 그렇게 달렸을 것이라는 뜻은 아님."""
  M = {}; out = []; t0 = None; run = {}; last_long = last_lat = -99.0; pv = None; tot = collections.Counter()

  def flag(kind, on, need, t, info):
    """on이 need초 넘게 이어지면 한 건. 끝날 때까지 같은 건으로 봄."""
    r = run.get(kind)
    if not on:
      if r and r['ok'] and t - r['last'] > 1.0: out.append(r['x']); run.pop(kind)
      elif r and not r['ok'] and t - r['last'] > 0.3: run.pop(kind)
      return
    if r is None:
      r = run[kind] = dict(t=t, last=t, ok=False, x=None)
    r['last'] = t
    if r['x'] is None: r['x'] = dict(kind=kind, t=round(t, 1), **info())
    r['x']['sec'] = round(t - r['t'], 1)
    if t - r['t'] >= need: r['ok'] = True

  for w, e in events(path):
    if w in ('carState', 'carControl', 'carrotMan', 'radarState', 'controlsState'): M[w] = getattr(e, w)
    elif w == 'modelV2' and all(k in M for k in ('carState', 'carControl', 'carrotMan', 'controlsState')):
      m, cs, cc, cm = e.modelV2, M['carState'], M['carControl'], M['carrotMan']
      tt = e.logMonoTime * 1e-9; t0 = t0 or tt; t = tt - t0
      v = cs.vEgo
      if cc.longActive: last_long = t; tot['long'] += 1
      if cc.latActive: last_lat = t; tot['lat'] += 1
      tot['all'] += 1
      calm = str(m.meta.laneChangeState) == 'off' and not cs.leftBlinker and not cs.rightBlinker
      lead = M['radarState'].leadOne if 'radarState' in M else None
      ac, k = m.action, M['controlsState'].curvature      # 둘 다 오른쪽 +
      dlat = (ac.desiredCurvature - k) * v * v

      def info():
        return dict(kph=round(v * 3.6), road=cm.szPosRoadName.split(' route=')[0], limit=cm.nRoadLimitSpeed, lat=round(cm.xPosLat, 5), lon=round(cm.xPosLon, 5),
                    want=round(cm.desiredSpeed), src=cm.desiredSource, lead=round(lead.dRel) if lead is not None and lead.status else None,
                    a_me=round(cs.aEgo, 1), a_comma=round(ac.desiredAcceleration, 1), side_diff=round(dlat, 1),
                    turn=f'{cm.atcType} {cm.xDistToTurn}m' if cm.xTurnInfo in (1, 2, 3, 4) and 0 < cm.xDistToTurn < 500 else '')

      flag('gas', cs.gasPressed and v > 3 and (t - last_long < 1.5 or 'gas' in run), 0.4, t, info)
      flag('brake', cs.brakePressed and v > 3 and (t - last_long < 1.5 or 'brake' in run), 0.2, t, info)
      flag('steer', cs.steeringPressed and cc.latActive and v > 5 and calm, 0.6, t, info)
      flag('path', not cc.latActive and t - last_lat > 3 and v > 30 / 3.6 and calm and abs(dlat) > 0.6, 0.7, t, info)
      free = t - last_long > 3 and v > 20 / 3.6
      flag('would_brake', free and ac.desiredAcceleration < -1.0 and cs.aEgo > -0.3, 0.7, t, info)
      flag('would_go', free and cs.aEgo < -1.3 and ac.desiredAcceleration > -0.4, 0.7, t, info)
  out += [r['x'] for r in run.values() if r['ok']]
  return dict(seg=seg_name(path), items=sorted(out, key=lambda x: x['t']), minutes={k: round(n / 1200, 1) for k, n in tot.items()})


def compare_lines(R):
  """사람이 읽는 목록. 같은 종류가 300m 안에서 여러 번이면 한 줄로."""
  n = collections.Counter(); mins = collections.Counter(); lines = []; seen = []
  for r in R:
    for k, x in r.get('minutes', {}).items(): mins[k] += x
    for x in r.get('items', []):
      n[x['kind']] += 1
      near = next((s for s in seen if s['kind'] == x['kind'] and abs(s['lat'] - x['lat']) < 0.0027 and abs(s['lon'] - x['lon']) < 0.0033), None) if x['lat'] else None
      if near: near['n'] += 1; continue
      seen.append(dict(x, n=1, seg=r['seg']))
  for k in CMP_KO:
    L = [s for s in seen if s['kind'] == k]
    if not L: continue
    lines.append(f'### {CMP_KO[k]} — {n[k]}번, {len(L)}곳')
    for s in sorted(L, key=lambda s: -s['n'])[:25]:
      why = {'gas': f"크루즈 목표 {s['want']}({s['src']})", 'brake': f"크루즈 목표 {s['want']}({s['src']}), 앞차 {s['lead']}m" if s['lead'] else f"크루즈 목표 {s['want']}({s['src']}), 앞차 없음"}.get(
        k, f"옆 힘 차이 {s['side_diff']}" if k in ('steer', 'path') else f"나 {s['a_me']} / 콤마 {s['a_comma']} m/s²")
      lines.append(f"- {s['seg'].split('--')[0]}-{s['seg'].split('--')[-1]} {int(s['t'])}초 {s['road'] or '길 이름 없음'} 시속 {s['kph']} {s['sec']}초 | {why}" +
                   (f" | {s['turn']}" if s['turn'] else '') + (f" | 같은 곳 {s['n']}번" if s['n'] > 1 else '') + f" | {s['lat']},{s['lon']}")
  head = f"오토크루즈 {mins['long']:.0f}분, 자동조향 {mins['lat']:.0f}분, 전체 {mins['all']:.0f}분"
  return [head] + (lines or ['다른 곳 없음'])


# ---------------------------------------------------------------- learn
def cmd_learn(path, a):
  from openpilot.selfdrive.carrot import k9_curve_learn as K
  L = K.CurveLearner(''); out = []; cs = cc = cm = None
  for w, e in events(path):
    if w == 'carState': cs = e.carState
    elif w == 'carControl': cc = e.carControl
    elif w == 'carrotMan': cm = e.carrotMan
    elif w == 'modelV2' and cs is not None and cc is not None and cs.vEgo > 1:
      m = e.modelV2
      if not len(m.orientationRate.z): continue
      k = float(m.orientationRate.z[0]) / max(float(cs.vEgo), 1.0)
      lim = float(cm.nRoadLimitSpeed) if cm is not None else 0.0
      b0 = [len(x) for x in L.bound]
      if L.update(0.05, float(cs.vEgo), k, bool(cs.gasPressed) or not cc.longActive, bool(cs.brakePressed), lim):
        out.append(dict(last=L.last, limit=lim, curve_bound=any(len(L.bound[i]) > b0[i] for i in range(len(b0)))))
  return dict(seg=seg_name(path), passes=out)


# ---------------------------------------------------------------- replay
def cmd_replay(path, a):
  for kv in (a.set or '').split(','):
    if '=' in kv:
      k, v = kv.split('=', 1)
      if k in params_stub.KEYS: params_stub.STORE[k] = v
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
  DH = None; cs = cc = cm = rs = None
  marks = collections.Counter(); ex = {}; errs = collections.Counter(); starts_r = []; starts_a = []; pr = pa = None; t0 = None
  for w, e in events(path):
    t = e.logMonoTime * 1e-9
    if w == 'initData':
      for k, v in init_params(e).items():
        if k in params_stub.KEYS and not (a.set and f'{k}=' in a.set): params_stub.STORE[k] = v
    elif w == 'carState': cs = e.carState
    elif w == 'carControl': cc = e.carControl
    elif w == 'carrotMan': cm = e.carrotMan
    elif w == 'radarState': rs = e.radarState
    elif w == 'liveTracks' and DH is not None: DH.k9_live_tracks = e.liveTracks
    elif w == 'modelV2' and None not in (cs, cc, cm, rs):
      if DH is None: DH = DesireHelper()
      if t0 is None: t0 = t
      m = e.modelV2; ds = m.meta.desireState
      try:
        DH.update(cs, m, cc.latActive, (ds[3] + ds[4]) if len(ds) > 4 else 0.0, cm, rs, indicator_valid=True, atc_valid=True)
      except Exception as x:
        errs[f'{type(x).__name__}: {str(x)[:80]}'] += 1; continue
      for part in DH.desireLog.split(' |')[1:]:
        k = part.split(':')[0] + ':' + (part.split(':')[1] if ':' in part else '')
        marks[k] += 1; ex.setdefault(k, part[:70])
      r = str(DH.lane_change_state).split('.')[-1]; ac = str(m.meta.laneChangeState)
      if r != pr and r in ('laneChangeStarting', '2'): starts_r.append(dict(t=round(t - t0, 1), atc=cm.atcType, dist=cm.xDistToTurn))
      if ac != pa and ac == 'laneChangeStarting': starts_a.append(dict(t=round(t - t0, 1), atc=cm.atcType, dist=cm.xDistToTurn))
      pr, pa = r, ac
  return dict(seg=seg_name(path), set=a.set or '', marks=dict(marks), examples=ex, errors=dict(errs), lc_replay=starts_r, lc_actual=starts_a)


# ---------------------------------------------------------------- ts
def cmd_ts(a):
  f = os.path.join(LOGS, a.seg + '--rlog.zst')
  cs = cc = ctl = lp = ao = cm = None; st = None; last = -1
  for w, e in events(f):
    t = e.logMonoTime * 1e-9
    if w == 'carState': cs = e.carState
    elif w == 'carControl': cc = e.carControl
    elif w == 'controlsState': ctl = e.controlsState
    elif w == 'livePose': lp = e.livePose
    elif w == 'carOutput': ao = e.carOutput
    elif w == 'carrotMan': cm = e.carrotMan
    elif w == 'modelV2' and None not in (cs, cc, ctl, lp):
      if st is None: st = t
      tt = t - st
      if a.t0 <= tt <= a.t1 and tt - last >= a.step:
        last = tt
        print(f"{tt:6.1f}s 시속{cs.vEgo * 3.6:5.1f} 핸들{cs.steeringAngleDeg:6.0f} 목표k{ctl.desiredCurvature:+.3f} 실제k{lp.angularVelocityDevice.z / max(cs.vEgo, .5):+.3f} "
              f"출력{(ao.actuatorsOutput.torque if ao else 0):+.2f} 손{cs.steeringTorque:5.0f} 자동{int(cc.latActive)} 모터정지{int(cs.steerFaultTemporary)} "
              f"{cm.atcType if cm else ''} {cm.xDistToTurn if cm else ''} {str(e.modelV2.meta.laneChangeState)} |{e.modelV2.meta.desireLog[:60]}")


# ---------------------------------------------------------------- summary
def cmd_summary(a):
  d = os.path.join(OUT, a.what)
  R = [json.load(open(p, encoding='utf-8')) for p in sorted(glob.glob(os.path.join(d, '*.json')))]
  if a.only:
    R = [r for r in R if any(p in r.get('seg', '') for p in a.only.split(','))]
  bad = [r for r in R if 'error' in r]
  print(f'{a.what}: 구간 {len(R)}개 (결과 폴더 {d})' + (f' — 읽기 실패 {len(bad)}개: ' + ', '.join(r['seg'] for r in bad) if bad else ''))
  a.what = a.what.split('_')[0]
  if a.what != 'report': R = [r for r in R if 'error' not in r]
  if a.what == 'report':
    for r in R:
      if 'error' in r: print(r['seg'], '오류', r['error']); continue
      print(f"{r['seg']} {r['commit']} {r['min']}분 시속{r['v_avg']} 자동조향{r['eng']} 오토크루즈{r['long']} 온도{r['temp_max']} CPU{r['cpu_max']} "
            f"모터정지{r['mdps_faults']} 멈춤{r['not_running']} 커브{len(r['curves'])} K9{r['k9']} 경고{r['alerts'][:2]}")
  elif a.what == 'turns':
    for r in R:
      for t in r.get('turns', []):
        print(f"{r['seg']} {t['dir']}{abs(t['deg'])}° 시속{t['vmin']}/{t['vavg']} 핸들{t['angmax']} 자동{t['auto']} 손{t['hand']} 추종{t['track']} 포화{t['out95']} | SM{r['params'].get('CustomSteerMax')}")
    by = collections.defaultdict(lambda: [0, 0])
    for r in R:
      sm = r['params'].get('CustomSteerMax'); by[sm][0] += 1; by[sm][1] += len(r.get('mdps_faults', []))
    for sm, (n, f) in sorted(by.items(), key=lambda x: str(x[0])): print(f'CustomSteerMax {sm}: 구간 {n}, 조향 모터 일시 정지 {f}회')
  elif a.what == 'atc':
    for r in R:
      for x in r.get('lane_changes', []):
        print(f"{r['seg']} {x['atc']} {x['dist']}m 시속{x['v']} {x['who']}(손 {x['hand_max_2_5s']}) 대기{x['wait_s']}s 깜빡이{x['blinker']} 크루즈{x['cruise']}")
  elif a.what == 'lane':
    agg = collections.defaultdict(lambda: collections.defaultdict(lambda: [0, 0.0, 0.0]))
    for r in R:
      for k, (n, s, s2) in r['stats'].items():
        g = agg[r['conf']][k]; g[0] += n; g[1] += s; g[2] += s2
    for conf, ks in agg.items():
      print('==', conf)
      for k in sorted(ks):
        n, s, s2 = ks[k]
        if n < 200: continue
        mean = s / n; sd = math.sqrt(max(0.0, s2 / n - mean * mean))
        inside = mean * (1 if k.startswith('우') else -1) if '커브' in k else mean
        print(f"  {k:24s} {n / 20 / 60:5.1f}분 {'안쪽으로' if '커브' in k else '오른쪽으로'} {inside * 100:+4.0f}cm 흔들림 {sd * 100:3.0f}cm")
  elif a.what == 'marks':
    tot = collections.Counter(); ex = {}; segs = collections.Counter()
    for r in R:
      for k, v in r['marks'].items(): tot[k] += v; segs[k] += 1; ex.setdefault(k, r['examples'][k])
    for k, v in tot.most_common(): print(f'{k:24s} {v:6d}회 {segs[k]:4d}구간  예) {ex[k]}')
    src = collections.Counter()
    for r in R: src.update(r.get('k9_speed_source', {}))
    print('K9가 속도를 정한 프레임:', dict(src) or '없음')
  elif a.what == 'learn':
    ps = [p for r in R for p in r['passes']]
    print(f'운전자가 속도를 정한 커브 {len(ps)}건, 그중 커브가 속도를 정한 통과 {sum(p["curve_bound"] for p in ps)}건')
    for r in R:
      for p in r['passes']:
        if p['curve_bound']: print(' ', r['seg'], p['last'], '제한', p['limit'])
  elif a.what == 'compare':
    print('\n'.join(compare_lines(R)))
  elif a.what == 'replay':
    tot = collections.Counter(); err = collections.Counter(); lr = la = 0
    for r in R: tot.update(r['marks']); err.update(r['errors']); lr += len(r['lc_replay']); la += len(r['lc_actual'])
    print('설정 바꾼 것:', sorted({r['set'] for r in R}))
    print(f'차선변경 시작 재생 {lr} / 실제 {la}, 오류 {sum(err.values())}', err.most_common(3))
    for k, v in tot.most_common(15): print(f'  {k:24s} {v}')


CMDS = dict(report=cmd_report, turns=cmd_turns, atc=cmd_atc, lane=cmd_lane, marks=cmd_marks, learn=cmd_learn, compare=cmd_compare, replay=cmd_replay)


def main():
  ap = argparse.ArgumentParser(description='K9 로그 분석 도구 모음')
  ap.add_argument('cmd', choices=list(CMDS) + ['ts', 'summary'])
  ap.add_argument('--only'); ap.add_argument('--budget', type=float, default=150); ap.add_argument('--redo', action='store_true')
  ap.add_argument('--set', help='replay: 설정 바꾸기 예) K9ExitEarly=1,K9AtcLeftAuto=0')
  ap.add_argument('--tag', default='', help='replay: 결과 폴더 이름 뒤에 붙임(비교용)')
  ap.add_argument('--seg'); ap.add_argument('--t0', type=float, default=0); ap.add_argument('--t1', type=float, default=60); ap.add_argument('--step', type=float, default=0.3)
  ap.add_argument('--what', default='report')
  a = ap.parse_args()
  if a.cmd == 'ts': return cmd_ts(a)
  if a.cmd == 'summary': return cmd_summary(a)
  name = a.cmd + (('_' + a.tag) if a.tag else '')
  d = os.path.join(OUT, name); os.makedirs(d, exist_ok=True)
  files = seg_files(a.only); start = time.monotonic(); done = 0
  todo = [f for f in files if a.redo or not os.path.exists(os.path.join(d, seg_name(f) + '.json'))]
  for f in todo:
    if time.monotonic() - start > a.budget:
      break
    try:
      res = CMDS[a.cmd](f, a)
    except Exception as x:
      res = dict(seg=seg_name(f), error=f'{type(x).__name__}: {str(x)[:120]}')
    with open(os.path.join(d, seg_name(f) + '.json'), 'w', encoding='utf-8') as fp:
      json.dump(res, fp, ensure_ascii=False)
    done += 1
  left = len(todo) - done
  print(f'{a.cmd}: 이번에 {done}구간 처리, 남은 구간 {left}' + (' → 같은 명령을 다시 실행하면 이어서 함' if left else ' → 완료'))
  print(f'결과: {d}  (요약: bash tools/k9lab/run.sh summary --what {name})')


if __name__ == '__main__':
  main()
