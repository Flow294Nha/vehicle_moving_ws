#!/usr/bin/env bash
# 把整个仓库同步到 Jetson（排除构建产物）。
# 需要 rsync + ssh。Windows 上用 Git Bash / WSL；纯 PowerShell 用 sync_to_jetson.ps1
#
# 环境变量：
#   JETSON_HOST  默认 jetson@192.168.1.50
#   JETSON_DEST  默认 ~/robot_ws
set -euo pipefail

JETSON="${JETSON_HOST:-jetson@192.168.1.50}"
DEST="${JETSON_DEST:-~/robot_ws}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo ">>> $HERE  ->  $JETSON:$DEST"

ssh "$JETSON" "mkdir -p $DEST"

rsync -az --delete --info=progress2 \
  --exclude 'build/' \
  --exclude 'install/' \
  --exclude 'log/' \
  --exclude '.git/' \
  --exclude '__pycache__/' \
  --exclude '*.pyc' \
  --exclude '.pytest_cache/' \
  --exclude '.venv/' \
  --exclude 'local/' \
  "$HERE/" "$JETSON:$DEST/"

echo ">>> 完成。接着跑：bash scripts/remote_build.sh"
