#!/usr/bin/env python3
"""K9 소스 전체 정적 검증. 사용: python3 k9_verify.py <소스 폴더>
1) 모든 파이썬 파일 문법  2) 설정 키 일치(코드·설정 화면·묶음 ↔ params_keys.h)  3) 설정 화면 값 범위  4) 로그 형식(capnp) 불러오기"""
import sys, os, re, json, py_compile, glob
root = sys.argv[1]; bad = 0
def rel(p): return os.path.relpath(p, root)
# 1) 문법
files = [p for d in ("openpilot", "opendbc_repo/opendbc", "tools/k9") for p in glob.glob(os.path.join(root, d, "**/*.py"), recursive=True)]
err = []
for p in files:
  try: compile(open(p, encoding="utf-8", errors="replace").read(), p, "exec")
  except Exception as e: err.append((rel(p), str(e)[:120]))
print(f"[1] 파이썬 문법: {len(files)}개 파일, 오류 {len(err)}"); [print("   ", e) for e in err[:10]]; bad += len(err)
# 2) 설정 키
keys_txt = open(os.path.join(root, "openpilot/common/params_keys.h"), encoding="utf-8").read()
keys = {}
for m in re.finditer(r'\{"(\w+)",\s*\{([^{}]*)\}\s*\}', keys_txt):
  parts = [x.strip() for x in m.group(2).split(",")]
  typ = next((x for x in parts if x in ("STRING", "BOOL", "INT", "FLOAT", "TIME", "JSON", "BYTES")), "STRING")
  dm = re.search(r'"((?:[^"\\]|\\.)*)"\s*$', m.group(2).strip())
  keys[m.group(1)] = (typ, dm.group(1) if dm else None)
dup = [k for k in set(re.findall(r'\{"(\w+)",\s*\{', keys_txt)) if len(re.findall(r'\{"%s",\s*\{' % k, keys_txt)) > 1]
print(f"[2] 설정 키 {len(keys)}개, 중복 정의 {len(dup)} {dup[:5]}"); bad += len(dup)
use = re.compile(r'\b(?:params|Params\(\)|self\.params|p)\.(get|get_int|get_bool|get_float|put|put_int|put_bool|put_float|put_nonblocking|put_int_nonblocking|put_bool_nonblocking|remove)\(\s*"(\w+)"')
missing, wrong = {}, {}
for p in files:
  if "/tests/" in p or "/test/" in p or os.path.basename(p).startswith("test_"): continue
  try: src = open(p, encoding="utf-8").read()
  except Exception: continue
  for fn, k in use.findall(src):
    if k not in keys: missing.setdefault(k, set()).add(rel(p))
    elif fn in ("get_int", "put_int", "put_int_nonblocking") and keys[k][0] not in ("INT", "FLOAT", "BOOL", "STRING"): wrong.setdefault(k, set()).add(rel(p))
k9_missing = {k: v for k, v in missing.items() if k.startswith("K9") or any("k9" in f.lower() or "desire_helper" in f or "hyundai/carcontroller" in f or "controlsd" in f for f in v)}
print(f"    코드가 읽고 쓰는데 정의가 없는 키: 전체 {len(missing)}개, 그중 K9 관련 파일 {len(k9_missing)}개")
for k, v in sorted(k9_missing.items())[:15]: print("     ", k, sorted(v)[:2])
bad += len(k9_missing)
# 3) 설정 화면
J = json.load(open(os.path.join(root, "openpilot/selfdrive/carrot_settings.json"), encoding="utf-8"))
items = []
def walk(x):
  if isinstance(x, dict):
    if "name" in x and "min" in x and "max" in x: items.append(x)
    for v in x.values(): walk(v)
  elif isinstance(x, list):
    for v in x: walk(v)
walk(J)
names = [i["name"] for i in items]
nokey = sorted({n for n in names if n not in keys}); dups = sorted({n for n in names if names.count(n) > 1})
rng = [(i["name"], i["min"], i.get("default"), i["max"]) for i in items if not (i["min"] <= i.get("default", i["min"]) <= i["max"])]
mism = []
for i in items:
  n = i["name"]
  if n.startswith(("K9", "Lat", "SteerRatioHigh", "Ccnc")) and n in keys and keys[n][1] not in (None, "") and keys[n][0] in ("INT", "FLOAT"):
    try:
      if float(keys[n][1]) != float(i.get("default")): mism.append((n, keys[n][1], i.get("default")))
    except Exception: pass
print(f"[3] 설정 화면 항목 {len(items)}개: 정의 없는 키 {len(nokey)} {nokey[:5]}, 이름 중복 {len(dups)} {dups[:5]}, 기본값이 범위 밖 {len(rng)} {rng[:5]}")
print(f"    K9 항목 중 화면 기본값 ≠ 키 기본값: {len(mism)} {mism[:8]}")
bad += len(nokey) + len(dups) + len(rng) + len(mism)
sys.path.insert(0, root)
try:
  src = open(os.path.join(root, "openpilot/selfdrive/carrot/k9_presets.py"), encoding="utf-8").read()
  ns = {}; exec(compile(src, "k9_presets", "exec"), ns)
  P = ns["PRESETS"]; pk = sorted({k for _, v in P for k in v if k not in keys and not k.endswith("Seed")})
  nums = [n for n, _ in P]
  item = {i["name"]: i for i in items}
  out = [(n, k, v) for n, d in P for k, v in d.items() if k in item and isinstance(v, (int, float)) and not item[k]["min"] <= v <= item[k]["max"]]
  final = {}
  for n, d in P: final.update(d)
  print(f"[3b] 설정 묶음 {len(P)}개(마지막 {nums[-1]}), 번호 순서 {'정상' if nums == sorted(nums) and len(set(nums)) == len(nums) else '이상'}, 정의 없는 키 {pk}, 범위 밖 값 {out[:5]}")
  bad += len(pk) + len(out) + (0 if nums == sorted(nums) else 1)
  json.dump(final, open("/tmp/k9_final_presets.json", "w"), ensure_ascii=False, indent=1)
except Exception as e:
  print("[3b] 설정 묶음 불러오기 실패", e); bad += 1
# 4) 로그 형식
try:
  os.environ.setdefault("OP_ROOT", root); sys.path[:0] = ["/tmp/noo/stub", root]
  import params_stub  # noqa
  from openpilot.cereal import log
  txt = open(os.path.join(root, "openpilot/cereal/log.capnp")).read()
  body = txt[txt.index("struct Event {"):]
  n = [int(x) for x in re.findall(r"^\s{4}\w+ @(\d+)\s*:", body, re.M)]
  fields = list(log.Event.schema.union_fields)
  print(f"[4] 로그 형식 불러오기 정상, Event 종류 {len(fields)}개, 번호 중복 {len(n) - len(set(n))}")
  bad += (len(n) - len(set(n)))
except Exception as e:
  print("[4] 로그 형식 불러오기 실패:", str(e)[:200]); bad += 1
print("결과:", "이상 없음" if bad == 0 else f"확인할 것 {bad}건")
