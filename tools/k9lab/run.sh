#!/usr/bin/env bash
# k9lab 실행기. 사용: bash tools/k9lab/run.sh <명령> [옵션]
# 명령: report turns atc lane marks learn replay ts summary (k9lab.py) / table anomaly frame optimize (k9extra.py) / check (k9check.py, 주행 후 점검표)
HERE="$(cd "$(dirname "$0")" && pwd)"
ENV="$HERE/../k9lab_env"
case "$1" in
  table|anomaly|frame|optimize|can|plot|stats) exec "$ENV/venv/bin/python" "$HERE/k9extra.py" "$@";;
  check) shift; exec "$ENV/venv/bin/python" "$HERE/k9check.py" check "$@";;
  *) exec "$ENV/venv/bin/python" "$HERE/k9lab.py" "$@";;
esac
