"""그래픽카드(24GB 이상) 서버에서 실행: prep.py가 만든 장면마다 알파마요 1.5로
(1) 주행 판단 설명(CoC)과 6.4초 궤적(티맵 안내 넣은 것·뺀 것), (2) 장면 질문 답을 results.json에 저장.
쓰는 법: python run_gpu.py IN_DIR [--cam 6] [--limit N]
카메라 번호: 콤마 도로 카메라는 가로 약 40도라 '전방 망원(6)'이 가장 비슷함. 1(전방 광각 120도)로도 비교해 볼 것.
이 결과는 분석용이다. 차에 넣는 것이 아니다."""
import argparse, json, math, os, time
import numpy as np
import torch
from PIL import Image

from alpamayo1_5 import helper
from alpamayo1_5.models.alpamayo1_5 import Alpamayo1_5

QUESTIONS = {
  "lanes": "How many lanes are there in the ego vehicle's direction of travel, and which lane (counting from the left, starting at 1) is the ego vehicle in?",
  "exit_lane": "Is the lane to the right of the ego vehicle (or the ego lane, if it is the rightmost) an exit-only or lane-drop lane that will leave the main road ahead?",
  "lines": "Are the lane markings on the left and right of the ego lane solid or dashed?",
  "hazard": "Is there anything ahead that the ego vehicle should slow down or change lanes for? Answer briefly.",
}


def load_scene(d, cam):
  meta = json.load(open(os.path.join(d, "meta.json")))
  imgs = [np.array(Image.open(os.path.join(d, f"f{k}.jpg")).convert("RGB")) for k in range(4)]
  frames = torch.from_numpy(np.stack(imgs)).permute(0, 3, 1, 2)          # (4,3,H,W) uint8
  h = np.array(meta["ego_history_xyyaw"], dtype=np.float32)               # (16,3) x앞 y왼쪽 yaw
  xyz = np.stack([h[:, 0], h[:, 1], np.zeros(len(h), np.float32)], 1)
  rot = np.stack([np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]], np.float32) for a in h[:, 2]])
  return meta, frames, torch.tensor([cam]), torch.from_numpy(xyz)[None, None], torch.from_numpy(rot)[None, None]


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("indir")
  ap.add_argument("--cam", type=int, default=6)
  ap.add_argument("--limit", type=int, default=0)
  ap.add_argument("--samples", type=int, default=0, help="궤적 표본 수. 0이면 그래픽카드 메모리 40GB 이상 4개, 아니면 1개")
  a = ap.parse_args()
  if not a.samples:
    a.samples = 4 if torch.cuda.get_device_properties(0).total_memory >= 40e9 else 1
  model = Alpamayo1_5.from_pretrained("nvidia/Alpamayo-1.5-10B", dtype=torch.bfloat16, attn_implementation=os.environ.get("ATTN", "sdpa")).to("cuda").eval()
  proc = helper.get_processor(model.tokenizer)
  out_path = os.path.join(a.indir, f"results_cam{a.cam}.json")
  results = json.load(open(out_path)) if os.path.exists(out_path) else {}
  names = [x["name"] for x in json.load(open(os.path.join(a.indir, "index.json")))]
  if a.limit:
    names = names[:a.limit]
  for name in names:
    if name in results:
      continue
    t = time.time()
    meta, frames, cams, hxyz, hrot = load_scene(os.path.join(a.indir, name), a.cam)
    r = {"kind": meta["kind"], "nav": meta["nav_text"]}
    for tag, nav in (("nav", meta["nav_text"]), ("nonav", None)):
      if tag == "nav" and not nav:
        continue
      msg = helper.create_message(frames, camera_indices=cams, nav_text=nav, use_nav_prompt=True)
      inp = proc.apply_chat_template(msg, tokenize=True, add_generation_prompt=False, continue_final_message=True,
                                     return_dict=True, return_tensors="pt")
      mi = helper.to_device({"tokenized_data": inp, "ego_history_xyz": hxyz, "ego_history_rot": hrot}, "cuda")
      torch.cuda.manual_seed_all(42)
      with torch.autocast("cuda", dtype=torch.bfloat16):
        xyz, _, extra = model.sample_trajectories_from_data_with_vlm_rollout(
          data=mi, top_p=0.98, temperature=0.6, num_traj_samples=a.samples, max_generation_length=256, return_extra=True)
      r[f"traj_{tag}"] = xyz.float().cpu().numpy()[0, 0, :, :, :2].round(2).tolist()   # (samples,64,2)
      r[f"cot_{tag}"] = [str(c) for c in np.array(extra["cot"]).reshape(-1)][:a.samples]
    for qk, q in QUESTIONS.items():
      msg = helper.create_vqa_message(frames, question=q, camera_indices=cams)
      inp = proc.apply_chat_template(msg, tokenize=True, add_generation_prompt=False, continue_final_message=True,
                                     return_dict=True, return_tensors="pt")
      with torch.autocast("cuda", dtype=torch.bfloat16):
        ex = model.generate_text(data=helper.to_device({"tokenized_data": inp}, "cuda"), top_p=0.98, temperature=0.6,
                                 num_samples=1, max_generation_length=256)
      r[f"q_{qk}"] = str(np.array(ex["answer"]).reshape(-1)[0])
    r["sec"] = round(time.time() - t, 1)
    results[name] = r
    json.dump(results, open(out_path + ".tmp", "w"), ensure_ascii=False, indent=1)   # 장면마다 저장(중간에 끊겨도 이어서)
    os.replace(out_path + ".tmp", out_path)
    print(name, r["sec"], "s", r.get("q_lanes", "")[:80])
  print("끝:", out_path)


if __name__ == "__main__":
  main()
