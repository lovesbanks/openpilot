# K9 작업 규칙 (클로드 코드가 시작할 때 먼저 읽는 파일)

이 저장소(lovesbank/openpilot)의 `k9-scarab`(주 브랜치)·`k9-1.0.0`·`k9` 브랜치는 진욱님 차 전용 CarrotPilot이다.
클라우드(claude.ai)의 Claude와 노트북의 클로드 코드가 같이 작업한다. 이 파일과 `K9_CHANGES.md`가 둘 사이의 공통 기록이다.

## 0. 최상위 지침서
모든 K9 작업은 `tools/k9/K9_FULL_DEV_SYSTEM_SPEC.md`(통합 개발환경 전체 구축 지시서, 2026-12-18 진욱님)를 항상 따른다. 이 파일과 충돌하면 진욱님 최신 지시가 우선.

## 1. 차와 환경
- 차: 기아 더 K9 2019, **CAN 방식(CAN-FD 아님)**. 장치: 콤마 3X. 판다 안전 코드(panda safety)는 손대지 않는다.
- 브랜치
  - **`k9-scarab`: 주 브랜치(진욱님 2026-12-21 지정).** G4iwnl g4-1.0.0(Scarab, openpilot 1.0)을 바탕으로 K9 기능만 얹은 것. 원본과 기록이 이어져 있어 원본 새 커밋은 `git merge`로 합친다(강제 푸시·rebase 금지). 앞으로 K9 변경은 여기에 먼저 넣는다.
  - `k9-1.0.0`: 12-21까지의 주 브랜치(k9-scarab과 같은 내용에서 출발). 예비용.
  - `k9`: 기존 모델(G4iwnl g4-2026 0a9e239 기반) + 같은 K9 변경. 예비용.
  - K9 변경은 `k9-scarab`에 넣는다. `k9-1.0.0`·`k9`에도 넣을지는 진욱님께 묻는다(모델 관련 `K9LowSpeed*`는 Scarab 브랜치에만).
- 주행 로그: 비공개 저장소 lovesbank/K9-Claude-Development 릴리스 "drivelogs" → 노트북 `D:\K9_LogAnalysis\DRIVING_LOGS\ORIGINAL`(자동 저장 프로그램이 10분마다 옮기고, `ANALYZED.txt`에 적힌 것은 깃허브에서 지움). 분류표 `LOG_INDEX.csv`.
- 콤마 3X에 과부하가 걸리지 않게 한다(새 계산은 가볍게, 실패해도 주행 프로세스를 멈추지 않게 try로 감쌈).

## 2. 진욱님 규칙 (반드시)
- 보고는 한국어 존댓말, 결론부터, 쉬운 말로(진욱님은 개발자가 아님). 결정이 필요하면 선택지로 묻는다.
- 진욱님 승인 없이 기존 프로그램을 지우거나 설정을 바꾸지 않는다. 진욱님이 차·웹에서 직접 바꾼 값은 로그(initData)에서 읽어 기억하고 되돌리지 않는다.
- **조향·제동 값은 진욱님 확인 후에만 바꾼다**(지시가 분명할 때 제외). 검증 안 된 조향·제동 설정을 "최적값"이라 하지 않는다.
- 로그·영상·GPS·개인정보·인증 정보를 공개 저장소에 올리지 않는다. 당근·G4 개발자 서버로 로그가 가지 않게 한다(`selfdrive/carrot/k9_privacy.py`).
- 진욱님은 제한속도를 지키는 운전자다. 속도 제안은 제한속도 이하.
- 실행하지 않은 시험을 통과했다고, 실차에서 보지 않은 것을 "된다"고 말하지 않는다. 로그 재생 결과와 실차 결과를 구분한다.
- 원본 로그는 수정하지 않는다.
- 예외(12-20 진욱님 허락): 기능에 필요한 지점 좌표(나들목 기억·차로 옮긴 곳 기억 같은 첫 자료)는 집 근처를 포함해 공개 브랜치에 올려도 된다. 단 용량이 거의 늘지 않는 작은 글자 자료일 때만. 원본 로그·영상·주행 경로 전체(GPS 궤적)는 여전히 올리지 않는다.
- **절대 규칙(12-20): 깃허브에 지워도 용량이 남는 방식(일반 커밋·브랜치)으로 로그·영상·분석 결과 묶음 같은 자료를 올리지 않는다.** 자료는 릴리스에만(지우면 용량이 비워짐): 로그 `drivelogs`(받은편지함)→`logarchive-NN`(보관), 분석 결과 `analysis-results`. 클라우드는 릴리스에 직접 못 올리므로 노트북 `D:\K9_LogAnalysis\ANALYSIS_UPLOAD`에 넣으면 노트북 프로그램(`tools/k9/laptop_sync`)이 올린다. 저장소에는 소스 코드·작은 문서만 커밋한다.

## 3. 작업 순서 (두 Claude가 충돌하지 않게)
1. 시작 전 `git pull`(두 브랜치 모두). `K9_CHANGES.md` 끝부분을 읽어 최근 변경을 확인.
2. **한 번에 한쪽만 같은 브랜치에 올린다.** 큰 작업은 `k9-wip-<날짜>` 같은 별도 브랜치에서 하고 끝나면 합친다. ChatGPT(Codex)는 `k9-gpt` 브랜치만 쓴다.
3. 강제 푸시(force push)·rebase 금지. 기록을 보존한다.
4. 바꾼 뒤: 관련 시험 실행 → `K9_CHANGES.md`에 날짜·무엇·왜·근거(로그 구간 이름, 수치)·확인한 것/못 한 것을 한 단락으로 추가 → 커밋 → 푸시.
5. **올리기 전 반드시 `bash tools/k9/check.sh`** — 문법·이름 오류(ruff)·설정 JSON·K9 시험을 한 번에 검사하고, "통과"가 나와야 푸시한다. 처음 한 번 `pip install ruff pytest`. 시험을 못 돌린 환경이면 못 돌렸다고 적는다. 푸시를 막는 자동 검사로 쓰려면 `printf "#!/bin/sh\nbash tools/k9/check.sh\n" > .git/hooks/pre-push && chmod +x .git/hooks/pre-push`.
6. **항상 교차검증(진욱님 2026-12-21)** — K9 개발·수정을 하면 대화 내용을 모르는 별도 AI(서브에이전트 등)에게 코드·설정 연결·안전 문제를 다시 보게 하고, 찾은 문제와 고친 것을 보고한다. 교차검증을 못 했으면 못 했다고 적는다.

## 4. 설정값을 차에 넣는 방법 (JSON 없이)
- `openpilot/selfdrive/carrot/k9_presets.py`의 `PRESETS`에 다음 번호 묶음을 추가한다. 차가 부팅할 때 `K9PresetVersion`보다 큰 묶음만 한 번씩 적용하고, 그 뒤 진욱님이 메뉴에서 바꾼 값은 덮어쓰지 않는다.
- 값은 `carrot_settings.json`의 min~max 안이어야 한다(시험이 검사).
- 새 설정을 만들면 `openpilot/common/params_keys.h`, `openpilot/selfdrive/carrot_settings.json`(그룹 목록 포함), `carrot/server/tests/test_settings_schema.py`의 K9 항목 수를 함께 고친다.
- 현재 마지막 묶음: 21 (2026-12-21).

## 5. K9 항목과 검증 상태 (2026-12-18 교차검증, 로그 429구간)
| 항목 | 지금 값 | 실차 로그 확인 |
|---|---|---|
| CustomSteerMax | 409 | 450에서 조향 모터 일시 정지 30회 → 409(0회)로 되돌림 |
| SteerActuatorDelay / CustomSR | 20 / 133 | 커브 안쪽 붙음 줄어듦(표본 적음) |
| CameraYawTrimDeg | -10 | 직선 오른쪽 치우침 약간 줄어듦 |
| K9AtcForkStartDist / K9AtcTurnStartDist | 700 / 700 | 698m·699m에서 시작 확인 |
| AutoTurnControlHighwaySpeed / K9HighwayRampMin | 70 / 68 | 분기 앞 감속 확인 |
| K9LowSpeedTurnMin / PlanSteer / PlanGain | 10 / 15 / 100 | 저속 회전 추종 0.8~1.1 확인 |
| K9NooMode | 2 | 작동, 오토크루즈 꺼지면 대기(설계) |
| K9ExitEarly | 0 | 진욱님 선택: 분기 안내 때 미리 차선변경 요청(원본 동작) |
| K9ExitMemMode | 2 | 학습·통과 확인. 기억한 나들목 앞 감속은 실차 미확인 |
| K9LeadAvoidMode | 2 | 판단 확인, 알림 단계는 실차 미확인 |
| K9CurveLearnMode | 2 | 반경대별 5건이 차야 적용 |
| K9ExitHugMode / K9ForkLateCut / K9AtcLeftAuto | 2 / 20 / 1 | 재생만, 실차 미확인 |
| K9ForkCancelHold | 5 | 실차 미확인 |
| K9EdgeAvoidMode / K9CenterPassMode | 2 / 2 | **한 번도 작동한 적 없음. 12-18 조향 방향 오류 수정. 첫 작동 로그에서 방향부터 확인** |
| K9StopObstacleMode / K9AtcGapMode | 2 / 2 | 해당 장면 없어 미확인 |
| LatSuspendAngleDeg | 300 | 진욱님 선택: 유지(회전 때 손 떼고 시험) |

## 6. 알아 둘 것
- 이 모델의 `modelV2.action.desiredCurvature`는 **오른쪽이 +**다(로그로 확인). K9 모듈 안에서 왼쪽 +로 계산한 값은 `desire_helper.py`에서 부호를 뒤집어 넣는다.
- 순정 내비 신호는 이 K9에 없다(VehicleNavi* 설정은 효과 없음). 경로는 티맵/당근 내비 → 공통 ATC(AutoTurnControl*) 설정이 적용된다.
- K9 카메라 차선 정보(`leftLaneLine`/`rightLaneLine`)는 0 점선·1 실선만 있고 색은 없다.
- 시험은 모듈 안쪽만 본다. 차 제어로 이어지는 부분(부호·단위)은 실제 로그로 확인해야 한다.
- 상세 기록: `K9_CHANGES.md`. 원본 당근 저장소의 작업 기록은 `AGENTS.md`(손대지 않음).

## 7. 개발·분석 시스템 (2026-12-18, k9-devsys)
- 전문 에이전트: `.claude/agents/` (k9-architect · k9-log-analyst · k9-dynamics · k9-developer · k9-reviewer · k9-optimizer · k9-validator · k9-integrator). 지시서의 14개 역할을 겹치는 것끼리 8개로 합침.
- Hooks: `.claude/settings.json` + `tools/k9/hooks/` (위험 명령 차단, 커밋 전 비밀정보·로그 검사, push 전 check.sh, 수정 직후 문법 확인). git push·merge·rebase는 항상 진욱님 승인.
- 로그 분석: `tools/k9lab/` (노트북 D:\K9_LogAnalysis\tools\k9lab 와 같은 코드, 저장소에서 쓰면 `K9_BASE=D:/K9_LogAnalysis`). 사용법 tools/k9lab/README.md.
- 노트북 윈도우 설치·조사: tools/k9/WINDOWS_SETUP.md
