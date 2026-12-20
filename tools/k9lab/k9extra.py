#!/usr/bin/env python3
"""k9lab 추가 명령 (2026-12-18). run.sh 가 table·anomaly·frame·optimize 일 때 이 파일을 부른다.
  table    구간을 시간표로 정리(20Hz, 속도·가속·조향각·조향속도·손힘·자동조향·목표/실제 곡률·횡가속·GPS·IMU·모터정지)
           → LOG_ANALYSIS/K9LAB/table/<구간>.parquet  (pandas·polars·duckdb 로 바로 읽힘)
  anomaly  이상 동작 자동 찾기(급조향, 급감속·급가속, 큰 횡가속, 조향 모터 일시 정지, 주행 중 자동조향 끊김)
           → LOG_ANALYSIS/K9LAB/anomaly/anomalies_<날짜>.csv
  frame    영상과 로그 시각 맞춰 한 장면 뽑기(--seg 구간 --t 초) → LOG_ANALYSIS/K9LAB/frames/  (qcamera 영상 + 그때 차량 상태 글)
  can      CAN 신호 해독(opendbc hyundai_kia_generic DBC): 메시지별 주기·누락, 고른 신호 시간표 (--msgs MDPS12,SAS11,…)
           → LOG_ANALYSIS/K9LAB/can/<구간>.parquet + 주기 표
  plot     그래프 그림(PlotJuggler 대신, 화면 없는 곳용): table 신호 여러 개를 시간축으로 (--seg 구간 --sig v_kph,steer_deg,hand --t0 --t1)
           → LOG_ANALYSIS/K9LAB/plots/*.png
  stats    주행별 통계 비교(자동조향 비율, 속도, 횡가속, 급감속, 손 힘, 조향 모터 정지)
  optimize Optuna로 설정 후보 찾기(로그 재생 점수). --space "K9ForkLateCut=10:40,K9ExitEarly=0:2" --only 구간들 --study 이름
           → PARAMETER_OPTIMIZATION/optuna/<이름>.db (이어서 계속), 결과 CANDIDATES/<이름>_<날짜>.json. 차에 자동 적용 안 함.
원본 로그는 읽기만 한다.
"""
import argparse, csv, datetime, json, os, subprocess, sys, time
sys.argv_saved = list(sys.argv)
sys.argv = [sys.argv[0], 'summary']          # k9lab 를 모듈로 불러오기만(실행 안 함)
import k9lab as K  # noqa: E402
sys.argv = sys.argv_saved

TAB = os.path.join(K.OUT, 'table')


def build_table(f):
  import polars as pl
  rows = []; cs = cc = ctl = lp = gps = acc = None; st = None
  for w, e in K.events(f):
    if w == 'carState': cs = e.carState
    elif w == 'carControl': cc = e.carControl
    elif w == 'controlsState': ctl = e.controlsState
    elif w == 'livePose': lp = e.livePose
    elif w == 'gpsLocation': gps = e.gpsLocation
    elif w == 'accelerometer': acc = e.accelerometer
    elif w == 'modelV2' and None not in (cs, cc, ctl, lp):
      t = e.logMonoTime * 1e-9
      if st is None: st = t
      v = cs.vEgo; yaw = lp.angularVelocityDevice.z
      av = list(acc.acceleration.v) if acc is not None and len(acc.acceleration.v) >= 3 else [None] * 3
      rows.append(dict(t=round(t - st, 3), mono=e.logMonoTime, v_kph=v * 3.6, a=cs.aEgo, steer_deg=cs.steeringAngleDeg,
                       steer_rate=cs.steeringRateDeg, hand=cs.steeringTorque, eps=cs.steeringTorqueEps,
                       lat_active=bool(cc.latActive), long_active=bool(cc.longActive), gas=bool(cs.gasPressed), brake=bool(cs.brakePressed),
                       mdps_pause=bool(cs.steerFaultTemporary), k_des=ctl.desiredCurvature, k_act=yaw / max(v, 0.5), lat_acc=v * yaw,
                       lat=gps.latitude if gps else None, lon=gps.longitude if gps else None, gps_kph=gps.speed * 3.6 if gps else None,
                       imu_x=av[0], imu_y=av[1], imu_z=av[2], yaw_rate=yaw))
  df = pl.DataFrame(rows, infer_schema_length=None)
  os.makedirs(TAB, exist_ok=True)
  out = os.path.join(TAB, K.seg_name(f) + '.parquet')
  df.write_parquet(out)
  return out, len(rows)


def cmd_table(a):
  start = time.monotonic(); done = 0
  files = [f for f in K.seg_files(a.only) if a.redo or not os.path.exists(os.path.join(TAB, K.seg_name(f) + '.parquet'))]
  for f in files:
    if time.monotonic() - start > a.budget: break
    try: build_table(f)
    except Exception as x: print('실패', K.seg_name(f), type(x).__name__, str(x)[:100])
    done += 1
  print(f'table: 이번에 {done}구간, 남은 {len(files) - done}' + (' → 다시 실행하면 이어서' if len(files) > done else ' → 완료'), '|', TAB)


RULES = [  # (이름, 조건 설명) — 기준값은 보수적으로, 바꾸려면 여기만 고침
  ('급조향', 'lat_active and |steer_rate|>=300 and v>=20'),
  ('급감속', 'a<=-3.0'),
  ('급가속', 'a>=2.5'),
  ('큰횡가속', '|lat_acc|>=3.0'),
  ('조향모터정지', 'mdps_pause 시작'),
  ('자동조향끊김', 'lat_active True→False, v>=30, 운전자 브레이크 아님'),
]


def cmd_anomaly(a):
  import polars as pl
  fs = sorted(x for x in os.listdir(TAB) if x.endswith('.parquet')) if os.path.isdir(TAB) else []
  if a.only: fs = [x for x in fs if any(p in x for p in a.only.split(','))]
  if not fs: return print('먼저 table 명령을 돌리세요')
  out = []; cnt = {}
  for fn in fs:
    df = pl.read_parquet(os.path.join(TAB, fn)).to_dicts(); seg = fn[:-8]; last = {}
    prev = None
    for r in df:
      hits = []
      if r['lat_active'] and abs(r['steer_rate']) >= 300 and r['v_kph'] >= 20: hits.append('급조향')
      if r['a'] <= -3.0: hits.append('급감속')
      if r['a'] >= 2.5: hits.append('급가속')
      if abs(r['lat_acc']) >= 3.0: hits.append('큰횡가속')
      if prev is not None:
        if r['mdps_pause'] and not prev['mdps_pause']: hits.append('조향모터정지')
        if prev['lat_active'] and not r['lat_active'] and r['v_kph'] >= 30 and not r['brake']: hits.append('자동조향끊김')
      for h in hits:
        if r['t'] - last.get(h, -99) < 3: continue     # 3초 안 같은 종류는 한 번만
        last[h] = r['t']; cnt[h] = cnt.get(h, 0) + 1
        out.append(dict(구간=seg, 초=round(r['t'], 1), 종류=h, 시속=round(r['v_kph']), 가속=round(r['a'], 2), 핸들=round(r['steer_deg']),
                        조향속도=round(r['steer_rate']), 손힘=round(r['hand']), 횡가속=round(r['lat_acc'], 2), 자동조향=int(r['lat_active'])))
      prev = r
  d = os.path.join(K.OUT, 'anomaly'); os.makedirs(d, exist_ok=True)
  p = os.path.join(d, f'anomalies_{datetime.date.today():%Y%m%d}.csv')
  with open(p, 'w', newline='', encoding='utf-8-sig') as fp:
    w = csv.DictWriter(fp, fieldnames=list(out[0].keys()) if out else ['구간']); w.writeheader(); w.writerows(out)
  print(f'구간 {len(fs)}개에서 이상 {len(out)}건:', ', '.join(f'{k} {v}' for k, v in sorted(cnt.items(), key=lambda x: -x[1])))
  print('저장:', p)


def cmd_frame(a):
  f = os.path.join(K.LOGS, a.seg + '--rlog.zst'); vid = os.path.join(K.LOGS, a.seg + '--qcamera.ts')
  if not os.path.exists(vid): return print('영상 없음:', vid)
  st = None; enc = []; cs = None; ctl = None; cc = None; pick = None
  for w, e in K.events(f):
    if w == 'qRoadEncodeIdx': enc.append((e.logMonoTime, e.qRoadEncodeIdx.segmentId))
    elif w == 'carState': cs = e.carState
    elif w == 'controlsState': ctl = e.controlsState
    elif w == 'carControl': cc = e.carControl
    elif w == 'modelV2' and cs is not None and ctl is not None and cc is not None:
      t = e.logMonoTime * 1e-9
      if st is None: st = t
      if pick is None and t - st >= a.t:
        pick = (e.logMonoTime, f"{a.seg} {t - st:.1f}s 시속{cs.vEgo * 3.6:.0f} 핸들{cs.steeringAngleDeg:.0f} 손{cs.steeringTorque:.0f} "
                                f"자동조향{int(cc.latActive)} 목표곡률{ctl.desiredCurvature:+.4f}")
  if pick is None or not enc: return print('그 시각을 찾지 못함')
  mono, txt = pick
  idx = min(enc, key=lambda x: abs(x[0] - mono))[1]       # 로그 시각과 가장 가까운 영상 프레임 번호(정확 맞춤)
  d = os.path.join(K.OUT, 'frames'); os.makedirs(d, exist_ok=True)
  base = os.path.join(d, f'{a.seg}_{a.t:.1f}s')
  r = subprocess.run(['ffmpeg', '-v', 'error', '-y', '-i', vid, '-vf', f'select=eq(n\\,{idx})', '-vframes', '1', base + '.jpg'], capture_output=True, text=True)
  if r.returncode: return print('ffmpeg 실패', r.stderr[:200])
  open(base + '.txt', 'w', encoding='utf-8').write(txt + f' 영상프레임{idx}\n')
  print(txt, f'영상프레임 {idx}'); print('저장:', base + '.jpg')


CAN_DEF = 'MDPS12,SAS11,CLU11,WHL_SPD11,ESP12,TCS13,SCC11,SCC12,EMS12,LKAS11'


def cmd_can(a):
  import polars as pl
  sys.path.insert(0, os.path.join(K.SRC, 'opendbc_repo'))
  from opendbc.can.dbc import DBC
  from opendbc.can.parser import get_raw_value
  dbc = DBC('hyundai_kia_generic')
  want = {dbc.name_to_msg[m].address: dbc.name_to_msg[m] for m in (a.msgs or CAN_DEF).split(',') if m in dbc.name_to_msg}
  d = os.path.join(K.OUT, 'can'); os.makedirs(d, exist_ok=True)
  for f in K.seg_files(a.only):
    rows = {}; cnt = {}; st = None; t_first = {}; t_last = {}
    for w, e in K.events(f):
      if w != 'can': continue
      t = e.logMonoTime * 1e-9
      if st is None: st = t
      for c in e.can:
        key = (c.src, c.address); cnt[key] = cnt.get(key, 0) + 1
        t_first.setdefault(key, t); t_last[key] = t
        m = want.get(c.address)
        if m is None or c.src != 0: continue
        dat = bytes(c.dat); r = rows.setdefault(m.name, [])
        rec = {'t': round(t - st, 3)}
        for sn, sg in m.sigs.items():
          v = get_raw_value(dat, sg)
          if sg.is_signed: v -= ((v >> (sg.size - 1)) & 1) * (1 << sg.size)
          rec[sn] = v * sg.factor + sg.offset
        r.append(rec)
    seg = K.seg_name(f)
    for name, r in rows.items():
      pl.DataFrame(r).write_parquet(os.path.join(d, f'{seg}__{name}.parquet'))
    dur = max(1e-3, max(t_last.values()) - min(t_first.values())) if t_last else 1
    print(f'{seg}: 해독한 메시지', ', '.join(f'{n} {len(r)}개' for n, r in rows.items()))
    hz = sorted(((k, v / dur) for k, v in cnt.items() if k[1] in want), key=lambda x: x[0])
    print('   주기(Hz):', ', '.join(f'{want[k[1]].name}@버스{k[0]} {h:.0f}' for k, h in hz))
    miss = [m.name for ad, m in want.items() if (0, ad) not in cnt]
    if miss: print('   버스0에 없음:', ', '.join(miss))
  print('저장:', d)


def cmd_plot(a):
  import polars as pl, matplotlib
  matplotlib.use('Agg'); import matplotlib.pyplot as plt
  p = os.path.join(TAB, a.seg + '.parquet')
  if not os.path.exists(p): return print('먼저 table --only', a.seg)
  df = pl.read_parquet(p).filter((pl.col('t') >= a.t0) & (pl.col('t') <= a.t1))
  sigs = (a.sig or 'v_kph,steer_deg,hand,k_des,k_act').split(',')
  groups = [[s for s in sigs if s.startswith('k_')]] + [[s] for s in sigs if not s.startswith('k_')]
  groups = [g for g in groups if g]
  fig, axs = plt.subplots(len(groups), 1, figsize=(10, 1.8 * len(groups)), sharex=True, squeeze=False)
  for ax, g in zip(axs[:, 0], groups):
    for s in g: ax.plot(df['t'], df[s], label=s, lw=1)
    act = df['lat_active'].to_list(); tt = df['t'].to_list()
    for i in range(1, len(tt)):
      if not act[i]: ax.axvspan(tt[i - 1], tt[i], color='0.85', lw=0)
    ax.legend(loc='upper right', fontsize=7); ax.grid(alpha=.3)
  axs[-1, 0].set_xlabel('seconds (gray = steering assist off)')
  fig.suptitle(f'{a.seg}  {a.t0:.0f}-{a.t1:.0f}s', fontsize=9); fig.tight_layout()
  d = os.path.join(K.OUT, 'plots'); os.makedirs(d, exist_ok=True)
  out = os.path.join(d, f'{a.seg}_{a.t0:.0f}-{a.t1:.0f}.png'); fig.savefig(out, dpi=110); print('저장:', out)


def cmd_stats(a):
  """주행(경로)별 통계 비교: 자동조향 비율, 평균·최고 속도, 큰 횡가속·급감속 수, 조향 모터 정지 수, 손 힘."""
  import duckdb
  q = f"""select split_part(filename_base, '--', 1) as 주행, count(distinct filename_base) as 구간, round(count(*)/20/60,1) as 분,
    round(100*avg(lat_active::int),1) as 자동조향pct, round(avg(v_kph),0) as 평균시속, round(max(v_kph),0) as 최고시속,
    round(quantile_cont(abs(lat_acc),0.99),2) as 횡가속99, sum((a<=-3.0)::int) as 급감속점, round(avg(abs(hand)),0) as 손힘평균,
    sum(mdps_pause::int) as 모터정지점
    from (select *, regexp_replace(filename, '^.*/', '') as filename_base from read_parquet('{TAB}/*.parquet', filename=true))
    group by 1 order by 1"""
  df = duckdb.sql(q).df()
  d = os.path.join(K.OUT, 'stats'); os.makedirs(d, exist_ok=True)
  p = os.path.join(d, f'route_stats_{datetime.date.today():%Y%m%d}.csv'); df.to_csv(p, index=False, encoding='utf-8-sig')
  print(df.to_string(index=False)); print('저장:', p)


def cmd_optimize(a):
  import optuna
  space = {}
  for item in (a.space or '').split(','):
    if not item: continue
    k, rng = item.split('='); lo, hi = rng.split(':'); space[k.strip()] = (float(lo), float(hi))
  if not space or not a.only: return print('예) optimize --space "K9ForkLateCut=10:40" --only 000001fc--1107431486--39 --study forkcut')
  known = json.load(open(os.path.join(K.SRC, 'openpilot', 'selfdrive', 'carrot_settings.json'), encoding='utf-8'))
  names = {}
  def walk(o):
    if isinstance(o, dict):
      if 'name' in o and 'min' in o: names[o['name']] = (o['min'], o['max'])
      for v in o.values(): walk(v)
    elif isinstance(o, list):
      for v in o: walk(v)
  walk(known)
  for k, (lo, hi) in space.items():
    if k not in names: return print(f'{k}: 소스 설정에 없는 이름 → 최적화 안 함')
    if lo < names[k][0] or hi > names[k][1]: return print(f'{k}: 범위 {lo}~{hi} 가 허용 범위 {names[k]} 밖')
  files = K.seg_files(a.only)
  base = os.path.join(K.BASE, 'PARAMETER_OPTIMIZATION'); os.makedirs(os.path.join(base, 'optuna'), exist_ok=True); os.makedirs(os.path.join(base, 'CANDIDATES'), exist_ok=True)
  storage = 'sqlite:///' + os.path.join(base, 'optuna', a.study + '.db').replace('\\', '/')
  study = optuna.create_study(study_name=a.study, storage=storage, direction='minimize', load_if_exists=True)

  def score(res):
    # 재생 점수(작을수록 좋음): 프로그램 오류 1건 100점 + 실제 차선변경과 시작 시각 차이(초) + 실제에 없는 변경 1건 20점
    s = 100 * sum(res.get('errors', {}).values())
    act = [x['t'] for x in res.get('lc_actual', [])]; rep = [x['t'] for x in res.get('lc_replay', [])]
    for t in act: s += min([abs(t - r) for r in rep] or [30])
    s += 20 * max(0, len(rep) - len(act))
    return s

  def objective(trial):
    sets = ','.join(f"{k}={int(round(trial.suggest_float(k, lo, hi, step=1)))}" for k, (lo, hi) in space.items())
    tot = 0
    for f in files:
      ns = argparse.Namespace(set=sets, tag='opt'); tot += score(K.CMDS['replay'](f, ns))
    return tot

  start = time.monotonic(); n = 0
  while time.monotonic() - start < a.budget and n < a.trials:
    study.optimize(objective, n_trials=1); n += 1
  b = study.best_trial
  res = dict(study=a.study, 날짜=str(datetime.datetime.now())[:16], 구간=[K.seg_name(f) for f in files], 범위=space,
             최적후보={k: int(round(v)) for k, v in b.params.items()}, 점수=b.value, 시도수=len(study.trials),
             주의='로그 재생 기준 후보. 실차 검증 전 차에 넣지 않음(조향·제동 값은 진욱님 승인)')
  p = os.path.join(base, 'CANDIDATES', f'{a.study}_{datetime.datetime.now():%Y%m%d_%H%M}.json')
  json.dump(res, open(p, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
  print(f'이번 {n}회, 누적 {len(study.trials)}회. 최적 후보 {res["최적후보"]} 점수 {b.value:.1f}'); print('저장:', p)


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument('cmd', choices=['table', 'anomaly', 'frame', 'optimize', 'can', 'plot', 'stats'])
  ap.add_argument('--only'); ap.add_argument('--budget', type=float, default=150); ap.add_argument('--redo', action='store_true')
  ap.add_argument('--seg'); ap.add_argument('--t', type=float, default=0)
  ap.add_argument('--space'); ap.add_argument('--study', default='k9'); ap.add_argument('--trials', type=int, default=50)
  ap.add_argument('--msgs'); ap.add_argument('--sig'); ap.add_argument('--t0', type=float, default=0); ap.add_argument('--t1', type=float, default=60)
  a = ap.parse_args()
  dict(table=cmd_table, anomaly=cmd_anomaly, frame=cmd_frame, optimize=cmd_optimize, can=cmd_can, plot=cmd_plot, stats=cmd_stats)[a.cmd](a)


if __name__ == '__main__':
  main()
