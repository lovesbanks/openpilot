"""run_gpu.py 결과를 실제로 간 길·오픈파일럿 계획과 비교(그래픽카드 없이). python3 compare.py IN_DIR [cam]"""
import json, os, sys
import numpy as np


def ade(a, b):
  n = min(len(a), len(b))
  return float(np.linalg.norm(np.array(a)[:n, :2] - np.array(b)[:n, :2], axis=1).mean())


def main():
  d = sys.argv[1]
  cam = sys.argv[2] if len(sys.argv) > 2 else "6"
  res = json.load(open(os.path.join(d, f"results_cam{cam}.json")))
  rows = []
  for name, r in res.items():
    m = json.load(open(os.path.join(d, name, "meta.json")))
    gt = np.array(m["ego_future_xyyaw"])[:, :2]
    row = {"scene": name, "kind": r["kind"], "nav": r["nav"]}
    for tag in ("nav", "nonav"):
      if f"traj_{tag}" in r:
        row[f"alpa_{tag}_minADE"] = round(min(ade(s, gt) for s in r[f"traj_{tag}"]), 2)
    p = m.get("op_plan_t_x_y")
    if p:
      t = np.array(p[0])
      ts = np.arange(1, 65) * 0.1
      op = np.stack([np.interp(ts, t, p[1]), np.interp(ts, t, p[2])], 1)
      row["openpilot_ADE"] = round(ade(op, gt), 2)
    for k in ("q_lanes", "q_exit_lane", "q_lines", "q_hazard"):
      row[k] = r.get(k, "")
    rows.append(row)
  json.dump(rows, open(os.path.join(d, f"compare_cam{cam}.json"), "w"), ensure_ascii=False, indent=1)
  for row in rows:
    print(row["scene"], row["kind"], row.get("alpa_nav_minADE"), row.get("alpa_nonav_minADE"), row.get("openpilot_ADE"), "|", row["q_lanes"][:60])


if __name__ == "__main__":
  main()
