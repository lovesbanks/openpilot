#!/usr/bin/env bash
# 깃허브 lovesbank/openpilot 의 최신 소스(기본 k9-1.0.0)를 받아 tools/k9lab_env/src_<커밋> 에 새로 풀어 둔다.
# 이미 있는 커밋이면 아무것도 하지 않는다(기존 폴더를 지우거나 덮어쓰지 않음). 사용: bash tools/k9lab/update_src.sh [브랜치]
set -e
BR="${1:-k9-1.0.0}"
HERE="$(cd "$(dirname "$0")" && pwd)"
ENV="$HERE/../k9lab_env"
WORK="$HOME/opsrc_$BR"
if [ -d "$WORK/.git" ]; then
  git -C "$WORK" fetch -q --depth 1 origin "$BR" && git -C "$WORK" reset -q --soft FETCH_HEAD
else
  git clone -q --depth 1 -b "$BR" --filter=blob:limit=2m --no-checkout https://github.com/lovesbank/openpilot "$WORK"
fi
C=$(git -C "$WORK" rev-parse --short FETCH_HEAD 2>/dev/null || git -C "$WORK" rev-parse --short HEAD)
DEST="$ENV/src_$C"
if [ -d "$DEST/openpilot" ]; then echo "이미 최신: $DEST"; exit 0; fi
mkdir -p "$DEST"
git -C "$WORK" archive --format=tar "$C" openpilot/common openpilot/cereal openpilot/selfdrive openpilot/system openpilot/tools/lib \
  opendbc_repo/opendbc msgq_repo/msgq CLAUDE.md K9_CHANGES.md tools/k9 > "$HOME/k9src.tar"
tar -xf "$HOME/k9src.tar" -C "$DEST" --exclude='*.onnx' --exclude='*.pkl' --exclude='*.thneed' --exclude='*.dlc' --exclude='*.png' --exclude='*.wav' --exclude='*.ttf'
echo "새 소스: $DEST (분석은 가장 최근 src_* 를 씀)"
