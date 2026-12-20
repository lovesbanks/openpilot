# k9lab — K9 주행로그 분석 도구 (노트북 D:\K9_LogAnalysis)

실행: 노트북 리눅스 작업 공간(또는 Git Bash/WSL)에서 `bash tools/k9lab/run.sh <명령> [옵션]`
한 번에 최대 150초(--budget)만 돌고 멈춤 → 같은 명령을 다시 치면 남은 구간부터 이어서 함. 결과: LOG_ANALYSIS/K9LAB/<명령>/

| 명령 | 하는 일 |
|---|---|
| report | 구간 요약(자동조향·오토크루즈 비율, 커브, 차선변경, K9 기록, 경고, 온도·CPU) |
| turns | 교차로 회전: 회전각·속도·목표 대비 실제 회전·손 힘·조향 모터 일시 정지 |
| atc | 경로 차선변경(분기·회전)을 누가 시작했는지 |
| lane | 차로 안 위치(직선·좌우 커브, 반경·속도별, SAD·SR 조합별) |
| marks | K9 기능이 실제 작동한 기록 |
| learn | 내 운전 배우기 후보 커브 |
| replay | 지금 소스 코드로 로그 다시 돌리기 (`--set 키=값` `--tag 이름`으로 설정 바꿔 비교) |
| ts | 한 구간 시간별 값 (`--seg 구간 --t0 50 --t1 56`) |
| summary | 결과 모아 보기 (`--what replay_이름`) |
| table | 구간을 20Hz 시간표(parquet)로: 속도·가속·조향각·조향속도·손힘·곡률·횡가속·GPS·IMU → PlotJuggler·pandas·polars·duckdb로 바로 열림 |
| anomaly | 이상 동작 자동 찾기(급조향·급감속·급가속·큰 횡가속·조향 모터 정지·자동조향 끊김) → CSV |
| frame | 영상과 로그 시각 정확히 맞춰 한 장면 뽑기 (`--seg 구간 --t 52`) → jpg + 그때 상태 글 |
| can | CAN 신호 해독(opendbc DBC): 메시지별 주기·누락 + 신호 시간표 (`--msgs MDPS12,SAS11`) |
| plot | 그래프 그림(PlotJuggler 대신): `--seg 구간 --sig v_kph,steer_deg,hand --t0 44 --t1 60` → png |
| stats | 주행별 통계 비교(자동조향 비율·속도·횡가속·급감속·손 힘·조향 모터 정지) |
| optimize | Optuna 설정 후보 찾기 (`--space "K9ForkLateCut=10:40" --only 구간 --study 이름`) → PARAMETER_OPTIMIZATION/ (차에 자동 적용 안 함) |

공통: `--only 구간이름조각,…` `--budget 초` `--redo`
새 소스로 바꾸기: `bash tools/k9lab/update_src.sh k9-1.0.0` (새 폴더 src_<커밋>, 기존 것 안 지움)

## 설치된 것 (tools/k9lab_env, 2026-12-18)
파이썬 3.12(uv) 독립 환경 venv: pycapnp, zstandard, numpy, pandas, polars, pyarrow, scipy, scikit-learn, matplotlib, plotly, duckdb, optuna, pytest(+cov, timeout), coverage, mypy, ruff, pyzmq, av 등.
openpilot 공식 LogReader·FrameReader(소스 사본 안 tools/lib) 동작 확인. 기존 tools/venv(3.10, k9_analyzer.py)는 그대로 둠.

## 지키는 것
원본 로그(DRIVING_LOGS/ORIGINAL) 읽기만 · GPS·영상 결과는 노트북에만 · 최적화 결과는 '재생 기준 후보'(실차 검증 전 차에 넣지 않음)

## 클라우드에서 쓰기
`bash /home/claude/K9_Cloud/k9.sh sync|update|<명령>` (K9_BASE=/home/claude/K9_Cloud, 소스=저장소 k9-1.0.0)

## check — 주행 후 자동 점검표 (2026-12-19)
`bash tools/k9lab/run.sh check` (가장 최근 주행) 또는 `--only 000001fe`. 클라우드는 `bash /home/claude/K9_Cloud/k9.sh check`.
새로 넣은 기능(차선 중앙 보정, 회전, 커브 감속·탈출, 조향 모터 정지 등)을 주행 한 번 단위로 한 장에 정리 → `LOG_ANALYSIS/K9LAB/check/<주행>.md`.
