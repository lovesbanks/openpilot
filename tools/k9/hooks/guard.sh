#!/usr/bin/env bash
# PreToolUse(Bash) 안전장치. 막으면 exit 2 + 이유(stderr). jq 없이 동작(윈도우 Git Bash 대비).
in=$(cat)
cmd=$(printf '%s' "$in" | tr '\n' ' ' | sed -n 's/.*"command"[[:space:]]*:[[:space:]]*"\(\([^"\\]\|\\.\)*\)".*/\1/p')
block() { echo "K9 안전장치: $1" >&2; exit 2; }
case "$cmd" in
  *"push"*"--force"*|*"push"*" -f"*|*"push"*"+"*) block "강제 push 금지";;
  *"reset --hard"*|*"clean -fd"*|*"clean -xfd"*) block "작업 내용을 지우는 git 명령 금지 — 진욱님 승인 필요";;
  *"rm "*"DRIVING_LOGS"*|*"rm "*"ORIGINAL"*|*"del "*"DRIVING_LOGS"*) block "원본 주행로그 삭제 금지";;
  *"branch -D"*|*"branch -d"*"k9"*|*"push"*":k9"*|*"push"*"--delete"*) block "브랜치 삭제 금지";;
  *".env"*|*"credentials"*|*"id_rsa"*|*"gh auth token"*) block "비밀정보 파일·토큰 접근 금지";;
esac
case "$cmd" in
  *"git commit"*)
    if git diff --cached -U0 2>/dev/null | grep -E '^\+' | grep -Eq 'ghp_[A-Za-z0-9]{20}|github_pat_|sk-ant-|BEGIN [A-Z ]*PRIVATE KEY|AKIA[0-9A-Z]{16}'; then
      block "올릴 내용에 토큰·키로 보이는 글자가 있음"; fi
    if git diff --cached --name-only 2>/dev/null | grep -Eiq '(rlog|qlog)(\.zst|\.bz2)?$|\.hevc$|qcamera\.ts$|params_backup.*\.json$'; then
      block "주행로그·영상·설정 백업은 공개 저장소에 올리지 않음"; fi;;
  *"git push"*)
    root=$(git rev-parse --show-toplevel 2>/dev/null) || exit 0
    if ! bash "$root/tools/k9/check.sh" >/tmp/k9_check.log 2>&1; then
      tail -20 /tmp/k9_check.log >&2; block "tools/k9/check.sh 실패 — 고친 뒤 push"; fi;;
esac
exit 0
