#!/usr/bin/env python3
"""K9 B-CAN 녹화 파일에서 레버/램프 신호를 찾는다. 읽기만 한다.
사용: python3 bcan_find.py k9_bcan_....txt"""
import re
import sys
from collections import defaultdict

TRIM = 1500  # ms, 안내가 바뀐 뒤 사람이 움직이는 시간


def load(path):
  steps, frames, tail = [], [], ''
  for line in open(path, encoding='utf-8'):
    p = line.rstrip('\n').split('\t')
    if p[0] == '#step':
      steps.append([int(p[1]), None, p[2]])
      if len(steps) > 1:
        steps[-2][1] = int(p[1])
    elif p[0] == '#end':
      steps[-1][1] = int(p[1])
    elif not p[0].startswith('#') and len(p) == 2:
      parts = (tail + p[1]).split('|')
      tail = parts[-1]
      for f in parts[:-1]:
        m = re.fullmatch(r't([0-9A-F]{3})([0-8])([0-9A-F]*)', f)
        if m and len(m[3]) == 2*int(m[2]):
          frames.append((int(p[0]), int(m[1], 16), bytes.fromhex(m[3])))
  if steps and steps[-1][1] is None:
    steps[-1][1] = frames[-1][0] if frames else steps[-1][0]
  return steps, frames


def main(path):
  steps, frames = load(path)
  print(f'신호 {len(frames)}개, 종류 {len({f[1] for f in frames})}가지, 단계 {len(steps)}개')
  # bits[id][bit] -> 단계별 [켜진 수, 전체]
  bits = defaultdict(lambda: defaultdict(lambda: [0, 0]))
  times, k = defaultdict(list), 0
  for t, a, d in frames:
    times[a].append(t)
    while k < len(steps)-1 and t >= steps[k][1]:
      k += 1
    if not steps or not (steps[k][0]+TRIM <= t < steps[k][1]):
      continue
    for i in range(len(d)*8):
      c = bits[(a, i)][k]
      c[0] += d[i//8] >> (i % 8) & 1
      c[1] += 1
  labels = [s[2] for s in steps]
  rows = []
  for (a, i), per in bits.items():
    r = {k: c[0]/c[1] for k, c in per.items() if c[1]}
    idle = [r[k] for k in r if labels[k] == 'idle']
    if not idle or max(idle)-min(idle) > .02:
      continue
    base = sum(idle)/len(idle)
    if .02 < base < .98:
      continue
    on = {}
    for name in ('left', 'right', 'hazard'):
      v = [abs(r[k]-base) for k in r if labels[k] == name]
      on[name] = min(v) if v else 0.
      on[name+'x'] = max(v) if v else 0.
    for side, other in (('left', 'right'), ('right', 'left')):
      if on[side] > .2 and on[other+'x'] < .02:
        kind = '레버로 보임' if on[side] > .95 and on['hazardx'] < .02 else '램프 상태로 보임'
        rows.append((kind, side, a, i, on[side], on['hazard']))
  if not rows:
    print('좌우를 구별하는 신호를 못 찾음')
  for kind, side, a, i, v, h in sorted(rows):
    ts = times[a]
    gap = sorted(b-c for b, c in zip(ts[1:], ts))[len(ts)//2-1] if len(ts) > 2 else 0
    print(f'{kind}: {"왼쪽" if side == "left" else "오른쪽"} 0x{a:03X} 바이트 {i//8} 비트 {i%8}'
          f' (단계 중 {v:.0%}, 비상등 때 {h:.0%}, 약 {gap}ms 간격, 모두 {len(ts)}개)')
  for a, name in ((0x3C1, '레버'), (0x413, '램프')):
    print(f'아이오닉5 {name} 번호 0x{a:03X}: {"있음" if a in times else "없음"}')


if __name__ == '__main__':
  main(sys.argv[1])
