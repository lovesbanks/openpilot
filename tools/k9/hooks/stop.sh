#!/usr/bin/env bash
# Stop: 끝낼 때 남은 일 알림(막지 않음)
cd "$(git rev-parse --show-toplevel 2>/dev/null || pwd)"
n=$(git status --short 2>/dev/null | grep -v '^??' | wc -l)
[ "$n" -gt 0 ] && echo "[K9] 아직 커밋 안 한 변경 $n개 — 보고서에 '미완료'로 적을 것" >&2
exit 0
