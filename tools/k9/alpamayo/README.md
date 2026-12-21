# 알파마요 1.5로 K9 로그 분석 (시험)

차에 넣는 것이 아니라 **로그 분석용**이다. 알파마요(엔비디아, 100억 매개변수)는 콤마 3X에서 못 돌린다.

1. 장면 만들기(그래픽카드 필요 없음, 클라우드·노트북): `python3 prep.py --out scenes 000001fa--0e661253e4--22 ...`
   - 도로 카메라 영상(qcamera.ts)이 있는 구간만 된다. 결과 폴더는 깃허브에 올리지 않는다(영상 사진이 들어 있음).
2. 그래픽카드 서버(24GB 이상, 예: RunPod RTX A6000 48GB)에서:
   ```
   git clone --depth 1 https://github.com/NVlabs/alpamayo1.5 && cd alpamayo1.5
   pip install uv && uv venv a && . a/bin/activate && uv sync --active --no-install-package flash-attn
   hf auth login      # 진욱님 허깅페이스 토큰(모델 사용 동의 먼저)
   python /workspace/run_gpu.py /workspace/scenes --cam 6
   ```
   기본은 flash-attn 없이(sdpa) 돈다. flash-attn을 설치했으면 `ATTN=flash_attention_2`로 실행하면 조금 빠르다.
3. 결과(results_cam6.json)를 받아 `python3 compare.py scenes 6` → 실제 간 길과 알파마요·오픈파일럿 계획 차이, 차로 수·출구 차로·실선 여부 답.
