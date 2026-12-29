#!/usr/bin/env bash
# Deploy nero_control from workstation to pi-nero cleanly.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
TARGET="${1:-pi-nero}"

echo "=== Syncing nero_control source & config to ${TARGET}:/home/robolab/nero_control/ ==="
rsync -az --delete \
  --exclude '.venv/' \
  --exclude '.git/' \
  --exclude 'assets/' \
  --exclude '__pycache__/' \
  --exclude '.pytest_cache/' \
  --exclude 'rest_pose*.json' \
  "$ROOT/" "${TARGET}:/home/robolab/nero_control/"

echo "=== Installing package into pi-nero .venv via uv (TUNA mirror) ==="
ssh "$TARGET" 'export PATH="$HOME/.local/bin:$PATH"; cd /home/robolab/nero_control && uv pip install --python .venv/bin/python --index-url https://pypi.tuna.tsinghua.edu.cn/simple -e .'

echo "=== Restarting nero-control.service ==="
ssh "${TARGET}-root" 'cp /home/robolab/nero_control/deploy/nero-control.service /etc/systemd/system/ && systemctl daemon-reload && systemctl enable --now nero-control.service && systemctl restart nero-control.service && sleep 2 && systemctl is-active nero-control.service'
