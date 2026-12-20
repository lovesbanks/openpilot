#!/usr/bin/env bash
# PostToolUse(Edit|Write): 고친 파이썬 파일 문법 즉시 확인. 오류면 exit 2로 Claude에게 알림
in=$(cat)
f=$(printf '%s' "$in" | tr '\n' ' ' | sed -n 's/.*"file_path"[[:space:]]*:[[:space:]]*"\([^"]*\)".*/\1/p')
case "$f" in
  *.py) PY=$(command -v python3 || command -v python || command -v py)
        [ -n "$PY" ] || exit 0
        out=$("$PY" -m py_compile "$f" 2>&1) || { echo "문법 오류: $out" >&2; exit 2; } ;;
  *carrot_settings.json) PY=$(command -v python3 || command -v python || command -v py)
        "$PY" -c "import json,sys;json.load(open(sys.argv[1],encoding='utf-8'))" "$f" 2>/dev/null || { echo "carrot_settings.json 형식 오류" >&2; exit 2; } ;;
esac
exit 0
