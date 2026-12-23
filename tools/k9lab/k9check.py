#!/usr/bin/env python3
"""K9 주행 후 자동 점검표 (2026-12-19).

사용: bash tools/k9lab/run.sh check [--only 주행번호(예 000001fe)]   (빼면 가장 최근 주행)
     클라우드: bash /home/claude/K9_Cloud/k9.sh check

새로 넣은 기능이 실제 주행에서 어떻게 동작했는지 한 장으로 정리한다.
  - 소프트웨어 판(커밋)·설정 묶음 번호·주요 설정값, 차선 중앙 학습 보정(켜짐·보정량·빠른 복귀),
    직선 차로 중앙 치우침·흔들림, 커브 안쪽 붙기, 커브에서 운전자 악셀 끼어들기(차가 감속 중일 때),
    커브 탈출 뒤 악셀 끼어들기, 90도 회전(핸들 최대각·추종), 조향 모터 일시 정지, 자동조향 끊김,
    차선변경, 나들목 기억·커브 학습 자료 수, 온도·CPU·멈춘 프로그램.
결과: LOG_ANALYSIS/K9LAB/check/<주행번호>.md (+ .json). 원본 로그는 읽기만 한다.
판정 기준은 '이전 주행과 비교할 숫자'를 주는 것이고, 좋고 나쁨을 단정하지 않는다.
"""
import argparse, collections, json, math, os, sys
sys.argv_saved = list(sys.argv)
sys.argv = [sys.argv[0], 'summary']
import k9lab as K  # noqa: E402
sys.argv = sys.argv_saved

KEYS = ('K9PresetVersion', 'CustomSteerMax', 'CustomSR', 'LaneCenterBlend', 'LaneRecenterAssist', 'K9NoOutwardCorr',
        'K9CurveLearnMode', 'K9ExitMemMode', 'K9ExitEarly', 'K9AtcLeftAuto', 'AutoCurveSpeedFactor')


def _g(o, a, d=None):
  try:
    return getattr(o, a)
  except Exception:
    return d


def seg_pass(path):
  """구간 하나를 한 번 읽어 점검용 숫자를 모은다."""
  r = collections.Counter(); P = {}; commit = ''
  lists = collections.defaultdict(list)
  cs = cc = lp = None; prev_lat = False; prev_f = False; prev_lc = None
  curve = None; exit_watch = 0.0; t_last = None
  noo_start_t = None; noo_lc_watch = 0.0; oc_go_t = -99.0
  for w, e in K.events(path):
    t = e.logMonoTime * 1e-9
    if w == 'initData':
      commit = e.initData.gitCommit[:7]; P = K.init_params(e)
    elif w == 'carState':
      cs = e.carState
      if cs.steerFaultTemporary and not prev_f: r['mdps'] += 1
      prev_f = cs.steerFaultTemporary
    elif w == 'carControl': cc = e.carControl
    elif w == 'lateralPlan': lp = e.lateralPlan
    elif w == 'deviceState':
      d = e.deviceState
      if len(d.cpuTempC): r['tmax'] = max(r['tmax'], int(max(d.cpuTempC)))
      if len(d.cpuUsagePercent): r['cpu'] = max(r['cpu'], int(sum(d.cpuUsagePercent) / len(d.cpuUsagePercent)))
    elif w == 'managerState':
      for p in e.managerState.processes:
        if p.shouldBeRunning and not p.running: lists['notrun'].append(p.name)
    elif w == 'modelV2' and cs is not None and cc is not None:
      dt = 0.05 if t_last is None else min(0.2, max(0.0, t - t_last)); t_last = t
      m = e.modelV2; v = cs.vEgo; r['n'] += 1
      lat = bool(cc.latActive); r['lat'] += lat; r['long'] += bool(cc.longActive)
      if lat and cs.steeringPressed: r['press'] += 1
      if prev_lat and not lat and v > 30 / 3.6 and not cs.steeringPressed and not cs.brakePressed: r['drop'] += 1
      prev_lat = lat
      lc = str(m.meta.laneChangeState)
      # NOO(분기 전 미리 차로 옮기기): desireLog의 K9NOO:<L|R>:<남은거리>:<사유>
      for part in str(_g(m.meta, 'desireLog', '') or '').split(' |')[1:]:
        if part.startswith('K9OC:'):   # 80 국도 추월 판단 기록(차선 색): 상태별 주기 수, GO = 켜져 있었다면 추월했을 순간
          f = part.split(':')
          r['oc_' + f[1]] += 1
          if 'GO' in f and t - oc_go_t > 5.0: r['oc_go'] += 1; lists['oc_go_t'].append(round(t, 1))
          if 'GO' in f: oc_go_t = t
        if part.startswith('K9NOO:'):
          f = part.split(':')
          if len(f) >= 4:
            r['noo_' + f[3]] += 1
            if f[3] == 'START':
              lists['noo_start_m'].append(int(f[2]) if f[2].isdigit() else -1); noo_lc_watch = 3.0; noo_start_t = t
      if noo_lc_watch > 0:
        noo_lc_watch -= dt
        if lc == 'laneChangeStarting': r['noo_lc'] += 1; noo_lc_watch = 0.0
      if noo_start_t is not None and t - noo_start_t < 12.0 and lc != 'off' and cs.steeringPressed: r['noo_hand'] += 1; noo_start_t = None
      if prev_lc is not None and lc != prev_lc and lc == 'laneChangeStarting': r['lc'] += 1
      prev_lc = lc
      # 차선 중앙 학습 보정(새 소프트웨어에만 있는 값)
      if lp is not None and _g(lp, 'laneCenterBlendEnabled', False):
        r['lcb_on'] += 1
        kb = float(_g(lp, 'laneCenterBlendCurvature', 0.0) or 0.0)
        if abs(kb) > 1e-6:
          r['lcb_act'] += 1; lists['lcb_lat'].append(abs(kb) * v * v); lists['lcb_off'].append(float(_g(lp, 'laneCenterBlendOffset', 0.0)))
        if _g(lp, 'laneRecenterActive', False): r['rec_act'] += 1
      # 차로 중앙에서 떨어진 거리(+왼쪽)
      ok = len(m.laneLineProbs) > 2 and m.laneLineProbs[1] > 0.7 and m.laneLineProbs[2] > 0.7
      off = -(m.laneLines[1].y[0] + m.laneLines[2].y[0]) / 2 if ok else None
      k = m.orientationRate.z[0] / max(v, 1.0) if len(m.orientationRate.z) else 0.0
      if off is not None and lat and v > 60 / 3.6 and abs(k) < 1 / 1500 and lc == 'off':
        lists['straight_off'].append(off)
      # 커브
      if v > 30 / 3.6 and abs(k) > 1 / 400:
        if curve is None: curve = dict(n=0, sign=1 if k > 0 else -1, inside=[], gas_brake=False, op=0)
        curve['n'] += 1; curve['op'] += bool(cc.longActive and not cs.gasPressed)
        if off is not None and lat: curve['inside'].append(off * curve['sign'])
        if cs.gasPressed and float(cc.actuators.accel) < -0.3: curve['gas_brake'] = True
      elif curve is not None:
        if curve['n'] * 0.05 >= 2.0:
          r['curves'] += 1
          if curve['inside']: lists['curve_inside'].append(sum(curve['inside']) / len(curve['inside']))
          if curve['gas_brake']: r['curve_gas_vs_brake'] += 1
          if curve['op'] >= 0.9 * curve['n']: r['curve_op'] += 1; exit_watch = 15.0
        curve = None
      if exit_watch > 0:
        exit_watch -= dt
        if cs.gasPressed: r['exit_gas'] += 1; exit_watch = 0.0
  return dict(seg=K.seg_name(path), commit=commit, params={k: P.get(k) for k in KEYS},
              exitmem=P.get('K9ExitMemData'), curvelearn=P.get('K9CurveLearnData'), c=dict(r), l={k: v for k, v in lists.items()})


def _count_exit(raw):
  try:
    return len(json.loads(raw)) if raw else 0
  except Exception:
    return None


def _count_curve(raw):
  try:
    d = json.loads(raw) if raw else {}
    return {k: len(v) for k, v in d.items() if k.startswith('b')}
  except Exception:
    return None


def _med(x):
  x = sorted(x)
  return x[len(x) // 2] if x else None


def build(route, segs, turns):
  C = collections.Counter(); L = collections.defaultdict(list); first = segs[0]; last = segs[-1]
  for s in segs:
    C.update(s['c'])
    for k, v in s['l'].items(): L[k] += v
  n = max(1, C['n']); mins = n * 0.05 / 60
  so = L['straight_off']
  sd = math.sqrt(sum((x - sum(so) / len(so)) ** 2 for x in so) / len(so)) if so else None
  T = [t for x in turns for t in x.get('turns', [])]
  T90 = [t for t in T if abs(t['deg']) >= 70]
  out = {
    '주행': route, '구간 수': len(segs), '시간(분)': round(mins, 1), '소프트웨어': sorted({s['commit'] for s in segs}),
    '설정': first['params'],
    '자동조향 비율': round(C['lat'] / n, 2), '속도 자동 비율': round(C['long'] / n, 2),
    '핸들 손 개입(초)': round(C['press'] * 0.05), '자동조향 끊김(시속30+, 손·브레이크 없이)': C['drop'],
    '조향 모터 일시 정지': C['mdps'], '차선변경 시작': C['lc'],
    '차선 중앙 보정 켜짐 비율': round(C['lcb_on'] / n, 2), '보정 작동 비율': round(C['lcb_act'] / n, 2),
    '보정 옆가속 평균/최대(m/s²)': (round(sum(L['lcb_lat']) / len(L['lcb_lat']), 3), round(max(L['lcb_lat']), 3)) if L['lcb_lat'] else None,
    '학습한 치우침 중앙값(m)': round(_med(L['lcb_off']), 3) if L['lcb_off'] else None,
    '빠른 복귀 작동 비율': round(C['rec_act'] / n, 3),
    '직선 차로중앙 치우침(cm, +왼쪽)': round(sum(so) / len(so) * 100, 1) if so else None,
    '직선 좌우 흔들림(cm)': round(sd * 100, 1) if sd is not None else None,
    '커브 수': C['curves'], '커브 안쪽 붙기 중앙값(cm, +안쪽)': round(_med(L['curve_inside']) * 100, 1) if L['curve_inside'] else None,
    '커브에서 차가 감속 중 악셀 끼어듦': C['curve_gas_vs_brake'],
    '자동 속도로 지난 커브': C['curve_op'], '그 뒤 15초 안 악셀': C['exit_gas'],
    '70도 이상 회전': len(T90),
    '회전 핸들 최대각 중앙(도)': _med([t['angmax'] for t in T90]), '회전 추종 중앙(1=목표만큼)': _med([t['track'] for t in T90 if t['track'] is not None]),
    '회전 중 손 개입 비율 중앙': _med([t['hand'] for t in T90]),
    'NOO 시작(회)·시작 거리(m)': (C['noo_START'], sorted(L['noo_start_m'], reverse=True)[:10]),
    'NOO 시작 뒤 3초 안 실제 차선변경': C['noo_lc'], 'NOO 차선변경 중 운전자 핸들 개입': C['noo_hand'],
    'NOO 판단 프레임(사유별)': {k[4:]: v for k, v in sorted(C.items()) if k.startswith('noo_') and k[4:].isupper()},
    '80 국도 추월 후보(기록만, 회)·시각(초)': (C['oc_go'], L['oc_go_t'][:10]),
    '80 국도 차선 색 판단 시간(초)': {k[3:]: round(v * 0.05, 1) for k, v in sorted(C.items()) if k.startswith('oc_') and k != 'oc_go'},
    '나들목 기억 수(시작→끝)': (_count_exit(first['exitmem']), _count_exit(last['exitmem'])),
    '커브 학습 자료(시작→끝)': (_count_curve(first['curvelearn']), _count_curve(last['curvelearn'])),
    '최고 온도': max(s['c'].get('tmax', 0) for s in segs), '최고 CPU(%)': max(s['c'].get('cpu', 0) for s in segs),
    '멈춘 프로그램': sorted(set(L['notrun'])),
  }
  return out


def to_md(o):
  lines = [f"# K9 주행 점검표 {o['주행']}", '', '| 항목 | 값 |', '|---|---|']
  for k, v in o.items():
    if k == '주행': continue
    if isinstance(v, dict): v = ', '.join(f'{a}={b}' for a, b in v.items() if b is not None)
    lines.append(f'| {k} | {v} |')
  lines += ['', '- 숫자는 이전 주행과 비교용. 지난 로그 재생 결과가 아니라 실제 주행 기록에서 잰 값.',
            '- 커브 안쪽 붙기: 차로 중앙에서 커브 안쪽으로 치우친 거리. 차선 중앙 보정이 잘 되면 0에 가까워져야 함.',
            '- NOO 사유: GO 예고, START 시작, COOL 다음 차로 대기, NEAR 분기 150m 안, LC 차선변경 중, HAND 운전자 핸들·깜빡이, SOLID 실선, NOLINE 옆 차로 바깥 줄 못 봄, NOLANE 옆 차로 없음, BSD 후측방, SIDE 옆 물체, FRONT 옆 차로 앞 간격 부족.',
            '- 80 국도 차선 색: OK 추월해도 되는 도로로 인정, W 세는 중(12초), X 교차로 앞, Y 노란 선, S 실선, N 못 읽음, V 느림, L 차로 변경, O 마주 오는 차.',
            '- 감속 중 악셀 끼어듦: 차가 커브에서 감속하려 할 때 운전자가 악셀을 밟은 커브 수(커브 감속이 과하다는 신호).']
  return '\n'.join(lines)


def main():
  ap = argparse.ArgumentParser(description='K9 주행 후 자동 점검표')
  ap.add_argument('cmd', nargs='?', default='check'); ap.add_argument('--only')
  a = ap.parse_args()
  files = K.seg_files(None)
  routes = sorted({K.seg_name(f).split('--')[0] for f in files})
  if not routes:
    print('로그 없음'); return
  route = a.only or routes[-1]
  fs = [f for f in files if K.seg_name(f).startswith(route)]
  segs, turns, cmp = [], [], []
  for f in fs:
    try:
      segs.append(seg_pass(f)); turns.append(K.cmd_turns(f, a))
    except Exception as x:
      print('읽기 실패', K.seg_name(f), type(x).__name__, str(x)[:80])
    try:
      cmp.append(K.cmd_compare(f, a))
    except Exception as x:
      print('운전 비교 실패', K.seg_name(f), type(x).__name__, str(x)[:80])
  if not segs:
    print('읽은 구간 없음'); return
  o = build(route, segs, turns)
  d = os.path.join(K.OUT, 'check'); os.makedirs(d, exist_ok=True)
  json.dump(o, open(os.path.join(d, route + '.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1, default=str)
  md = to_md(o) + '\n\n## 콤마와 내 운전 비교\n' + '\n'.join(K.compare_lines(cmp))
  open(os.path.join(d, route + '.md'), 'w', encoding='utf-8').write(md)
  print(md); print(f'\n저장: {d}/{route}.md')


if __name__ == '__main__':
  main()
