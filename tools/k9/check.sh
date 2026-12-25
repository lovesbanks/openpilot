#!/usr/bin/env bash
# K9 올리기 전 검사 (클라우드 Claude·노트북 클로드 코드 공통). 사용: bash tools/k9/check.sh
# 1) K9 파일 문법  2) 이름 오류·명백한 버그(ruff F821·F811·E9·PLE·B006)  3) 설정 JSON  4) K9 시험
set -u
cd "$(git rev-parse --show-toplevel)"
fail=0
K9_FILES=$(ls openpilot/selfdrive/carrot/k9_*.py openpilot/selfdrive/controls/lib/desire_lib/exit_hug.py \
  openpilot/selfdrive/controls/lib/desire_lib/edge_avoid.py openpilot/selfdrive/controls/lib/desire_lib/lead_avoid.py \
  openpilot/selfdrive/controls/lib/desire_helper.py openpilot/selfdrive/carrot/carrot_serv.py openpilot/selfdrive/carrot/carrot_man.py \
  openpilot/selfdrive/modeld/modeld.py openpilot/selfdrive/carrot/tests/test_k9_*.py openpilot/selfdrive/controls/tests/test_k9_*.py 2>/dev/null)

echo "[1/4] 문법"
python3 -m py_compile $K9_FILES || fail=1

echo "[2/4] 이름 오류·명백한 버그"
if command -v ruff >/dev/null; then
  ruff check --isolated --select F821,F811,F823,E9,PLE,B006 --output-format concise $K9_FILES | grep -v "carrot_serv.py:.*F811 Redefinition of unused \`datetime\`" | grep -E "\.py:" && fail=1
else
  echo "  ruff 없음 → pip install ruff 후 다시 실행" ; fail=1
fi

echo "[3/4] 설정 JSON"
python3 -c "import json;json.load(open('openpilot/selfdrive/carrot_settings.json',encoding='utf-8'))" || fail=1

echo "[4/4] K9 시험"
TESTS="$(ls openpilot/selfdrive/carrot/tests/test_k9_*.py openpilot/selfdrive/controls/tests/test_k9_*.py openpilot/selfdrive/selfdrived/tests/test_k9_*.py 2>/dev/null) \
  openpilot/selfdrive/controls/tests/test_atc_dashed_lane.py openpilot/selfdrive/carrot/server/tests/test_settings_schema.py"
if [ -n "${K9_TEST_RUNNER:-}" ]; then
  $K9_TEST_RUNNER $TESTS -q || fail=1
elif python3 -c "import pytest" 2>/dev/null; then
  python3 -m pytest $TESTS -q || fail=1
else
  echo "  pytest 없음 → 시험은 못 돌림(보고서에 '못 돌림'이라고 적을 것)"; fail=1
fi

[ $fail -eq 0 ] && echo "통과" || { echo "실패 — 올리지 말 것"; exit 1; }
