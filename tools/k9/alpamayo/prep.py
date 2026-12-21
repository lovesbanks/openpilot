"""K9 로그 → 알파마요 1.5 입력 묶음 만들기 (그래픽카드 없이 실행).

각 '장면'(t0)마다: 도로 카메라 4장(t0-0.3~t0, 0.1초 간격), 내 차 지난 1.6초 궤적(16점), 실제로 간 앞 6.4초 궤적(64점, 비교용),
오픈파일럿 모델이 계획한 경로(비교용), 티맵 안내 문장을 저장한다. 원본 로그는 읽기만 한다.
쓰는 법: python3 prep.py --out DIR SEG1 SEG2 ...   (SEG = 000001fa--0e661253e4--22, rlog.zst·qcamera.ts가 LOGS에 있어야 함)
장면 고르기: 회전(요레이트 큼), 분기·진출 안내 1km 안, 차선 변경 중, 그리고 30초마다 평범한 장면 하나.
"""
import argparse, json, math, os, subprocess, sys
import numpy as np

LOGS = os.environ.get("K9_LOGS", "/home/claude/K9_Cloud/DRIVING_LOGS/ORIGINAL")


def read_log(seg):
  import zstandard
  from openpilot.cereal import log
  data = zstandard.ZstdDecompressor().stream_reader(open(os.path.join(LOGS, f"{seg}--rlog.zst"), "rb")).read()
  frames, pose, nav, plan, lc = [], [], [], [], []
  for e in log.Event.read_multiple_bytes(data):
    w = e.which()
    t = e.logMonoTime * 1e-9
    if w == "qRoadEncodeIdx":
      frames.append((e.qRoadEncodeIdx.segmentId, e.qRoadEncodeIdx.timestampEof * 1e-9))   # 찍힌 시각(logMonoTime과 같은 시계)
    elif w == "livePose":
      p = e.livePose
      pose.append((t, float(p.velocityDevice.x), -float(p.angularVelocityDevice.z)))   # 앞 속도(m/s), 요레이트(왼쪽 +)
    elif w == "carrotMan":
      c = e.carrotMan
      nav.append((t, str(c.atcType), float(c.xDistToTurn), int(c.xTurnInfo), int(c.nRoadLimitSpeed)))
    elif w == "modelV2":
      m = e.modelV2
      if len(m.position.x) > 0:
        plan.append((t, list(m.position.t), list(m.position.x), [-y for y in m.position.y]))   # 왼쪽 +로
    elif w == "carState":
      lc.append((t, bool(e.carState.leftBlinker or e.carState.rightBlinker)))
  return frames, np.array(pose), nav, plan, lc


def integrate(pose, t_from, t_to, dt=0.1):
  """livePose 속도·요레이트를 적분해 (t_from 기준 x앞,y왼쪽,yaw) 점들을 dt 간격으로."""
  ts = np.arange(t_from, t_to + 1e-6, dt)
  v = np.interp(ts, pose[:, 0], pose[:, 1])
  r = np.interp(ts, pose[:, 0], pose[:, 2])
  x = y = yaw = 0.0
  out = []
  for i in range(len(ts)):
    if i:
      yaw += r[i - 1] * dt
      x += v[i - 1] * dt * math.cos(yaw)
      y += v[i - 1] * dt * math.sin(yaw)
    out.append((x, y, yaw))
  return np.array(out)


def to_local(pts, ref):
  """pts(x,y,yaw)를 ref 자세 기준 좌표로."""
  c, s = math.cos(-ref[2]), math.sin(-ref[2])
  dx, dy = pts[:, 0] - ref[0], pts[:, 1] - ref[1]
  return np.stack([c * dx - s * dy, s * dx + c * dy, pts[:, 2] - ref[2]], 1)


def nav_text(n):
  """티맵/당근 안내를 알파마요가 배운 형식(영어 짧은 문장)으로. xTurnInfo로 판단: 1 좌회전, 2 우회전, 3 왼쪽 분기, 4 오른쪽 분기(진출).
  ('atc left/right'는 시내 회전이 가까워질 때도 붙으므로 글자로 판단하지 않음 — 교차검증.) 고속도로 분기는 학습 예시에 없을 수 있음."""
  _, atc, dist, info, _ = n
  d = int(round(dist))
  if dist <= 0:
    return None
  return {1: f"Turn left in {d}m", 2: f"Turn right in {d}m", 3: f"Keep left at the fork in {d}m",
          4: f"Keep right to take the exit in {d}m"}.get(info)


def pick_times(pose, nav, lc, t_lo, t_hi):
  out = {}
  for t, v, r in pose[::10]:
    if t_lo <= t <= t_hi and v > 2 and abs(r) > 0.15:
      out.setdefault(round(t), "turn")
  for n in nav[::10]:
    if t_lo <= n[0] <= t_hi and 0 < n[2] < 1000 and n[3] in (3, 4):
      out.setdefault(round(n[0]), "fork")
    elif t_lo <= n[0] <= t_hi and 0 < n[2] < 200 and n[3] in (1, 2):
      out.setdefault(round(n[0]), "turn_nav")
  for t, b in lc[::50]:
    if t_lo <= t <= t_hi and b:
      out.setdefault(round(t), "blinker")
  t = t_lo
  while t <= t_hi:
    out.setdefault(round(t), "plain")
    t += 30
  keep, last = {}, -99
  for t in sorted(out):          # 같은 종류가 몰리면 4초 간격으로 줄임
    if t - last >= 4:
      keep[t] = out[t]
      last = t
  return keep


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--out", required=True)
  ap.add_argument("segs", nargs="+")
  a = ap.parse_args()
  os.makedirs(a.out, exist_ok=True)
  index = []
  for seg in a.segs:
    vid = os.path.join(LOGS, f"{seg}--qcamera.ts")
    if not os.path.exists(vid):
      print("영상 없음:", seg)
      continue
    try:
      frames, pose, nav, plan, lc = read_log(seg)
    except Exception as ex:   # 깨진 로그는 건너뜀
      print("로그 읽기 실패:", seg, type(ex).__name__)
      continue
    if len(frames) < 100 or len(pose) < 100:
      print("자료 부족:", seg)
      continue
    fidx = np.array([f[0] for f in frames])
    ftim = np.array([f[1] for f in frames])
    t_lo, t_hi = ftim[0] + 2.0, ftim[-1] - 6.6
    for t0, kind in pick_times(pose, nav, lc, t_lo, t_hi).items():
      name = f"{seg}_{int(t0 - ftim[0]):03d}"
      d = os.path.join(a.out, name)
      os.makedirs(d, exist_ok=True)
      want = [t0 - 0.3, t0 - 0.2, t0 - 0.1, t0]
      ids = [int(fidx[np.argmin(abs(ftim - w))]) for w in want]
      for k, i in enumerate(ids):
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", vid, "-vf", f"select=eq(n\\,{i})", "-vframes", "1",
                        os.path.join(d, f"f{k}.jpg")], check=True)
      track = integrate(pose, t0 - 1.5, t0 + 6.4)
      local = to_local(track, track[15])
      n = min(nav, key=lambda z: abs(z[0] - t0)) if nav else None
      p = min(plan, key=lambda z: abs(z[0] - t0)) if plan else None
      meta = {
        "seg": seg, "t_in_seg": round(t0 - ftim[0], 2), "kind": kind,
        "ego_history_xyyaw": local[:16].round(3).tolist(),      # t0-1.5 ~ t0
        "ego_future_xyyaw": local[16:80].round(3).tolist(),     # t0+0.1 ~ t0+6.4 (실제로 간 길)
        "speed_mps": round(float(np.interp(t0, pose[:, 0], pose[:, 1])), 2),
        "nav_text": nav_text(n) if n else None,
        "nav_raw": list(n[1:]) if n else None,
        "op_plan_t_x_y": [p[1], p[2], p[3]] if p else None,     # 오픈파일럿 모델 계획(왼쪽 +)
      }
      json.dump(meta, open(os.path.join(d, "meta.json"), "w"))
      index.append({"name": name, "kind": kind, "nav": meta["nav_text"]})
      print(name, kind, meta["nav_text"] or "")
  json.dump(index, open(os.path.join(a.out, "index.json"), "w"), ensure_ascii=False, indent=1)
  print("장면", len(index))


if __name__ == "__main__":
  sys.exit(main())
