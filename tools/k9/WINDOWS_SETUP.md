# 노트북 윈도우 설치 안내 (노트북 클로드 코드가 실행)

클라우드 Claude는 노트북 윈도우 프로그램을 직접 볼 수 없어서, 아래는 노트북 클로드 코드가 진욱님 노트북에서 실행한다.
원칙: **먼저 조사 → 이미 있으면 설치 안 함 → ECC 2.2.3·기존 설정 삭제·변경 금지 → 결과를 claude/dev_system_plan_20261218.md(프로젝트 문서)에 기록**

## 1. 조사 (설치 전 반드시)
```powershell
winver; systeminfo | findstr /C:"OS" /C:"Memory"; Get-PSDrive C,D
python --version; py --list; git --version; gh --version; uv --version; code --version; wsl -l -v; docker --version
claude --version; claude plugin list; claude mcp list
dir $env:USERPROFILE\.claude; dir $env:USERPROFILE\.claude\agents; dir $env:USERPROFILE\.claude\skills
type $env:USERPROFILE\.claude\settings.json   # 기존 Hooks(ECC) 확인 — 고치지 말 것
```
ECC 2.2.3에 같은 역할의 에이전트·Hooks가 있으면 그것을 쓰고, 이 저장소의 .claude/ 는 K9 전용 내용만 더한다(이름이 겹치면 저장소 쪽 이름을 k9- 로 유지).

## 2. 설치 (없을 때만)
| 프로그램 | 명령 | 이유 |
|---|---|---|
| uv | `winget install --id=astral-sh.uv -e` | 파이썬 독립 환경. 지금 노트북의 한글(hwpx) MCP가 'uv 없음'으로 실패 중 → 같이 해결 |
| GitHub CLI | `winget install --id GitHub.cli -e` 후 `gh auth login` | 브랜치·PR·이슈 |
| PlotJuggler 4.2 이상 | GitHub Releases의 `PlotJuggler-<버전>-Windows-x64.exe` (관리자 권한 불필요) | 그래프. k9lab `table`이 만든 parquet 파일을 바로 엶 |
| PlotJuggler 클로드 플러그인 | `claude plugin marketplace add PlotJuggler/plotjuggler-agent` → `claude plugin install plotjuggler@plotjuggler` | 공식 문서상 윈도우는 '미검증'. 안 되면 브라우저 모드(app.plotjuggler.io + python3) |
| VS Code 확장(코드가 있을 때만) | `code --install-extension ms-python.python ms-python.vscode-pylance charliermarsh.ruff eamodio.gitlens GitHub.vscode-pull-request-github ms-toolsai.jupyter` | C/C++·CMake 확장은 K9 변경이 파이썬뿐이라 생략 |

설치하지 않는 것(이유): Aider·Continue·OpenHands(클로드 코드와 기능 중복·추가 비용), Docker·WSL2(지금은 필요 없음 — 분석은 D:\K9_LogAnalysis 의 k9lab_env가 함), Cabana·C++ Replay(빌드 무거움, CAN은 k9_analyzer/opendbc로 해독), Filesystem·Git·Sequential Thinking MCP(클로드 코드 기본 기능과 중복). GitHub MCP는 gh로 충분하면 생략.

## 3. 이 저장소에 들어 있는 클로드 코드 설정 (k9-devsys 브랜치)
- `.claude/agents/` 8개: k9-architect, k9-log-analyst(로그+CAN+GPS·IMU), k9-dynamics(동역학+커브+램프), k9-developer(작업 트리에서만 수정), k9-reviewer(검토+보안), k9-optimizer(Optuna), k9-validator(재생+회귀), k9-integrator
- `.claude/settings.json` Hooks: 시작 시 상태 알림 · 위험 명령 차단(강제 push, reset --hard, 원본 로그 삭제, 비밀 파일) · 커밋 전 토큰·로그 파일 검사 · push 전 check.sh 자동 실행 · 파이썬 수정 직후 문법 확인 · 요약 전 보존 항목 · git push/merge/rebase는 항상 승인 요청
- 윈도우에서 Hooks는 Git Bash로 돈다(Git for Windows 필요, jq 불필요).

## 4. 확인
`bash tools/k9/check.sh` 통과, `claude` 실행 시 "[K9] 브랜치:" 줄이 보이면 Hooks 정상.
