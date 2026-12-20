#!/usr/bin/env bash
# PreCompact: 대화 요약에 반드시 남길 것(표준출력이 요약 지시로 쓰임)
cd "$(git rev-parse --show-toplevel 2>/dev/null || pwd)"
echo "요약에 꼭 남길 것: 작업 브랜치 $(git branch --show-current), 마지막 커밋 $(git log -1 --format=%h), 안 올린 파일 목록, 마지막 check.sh 결과, 진욱님이 승인한 값과 아직 승인 안 된 값, 로그 분석 수치(구간 이름 포함), 다음 할 일."
git status --short | head -20
