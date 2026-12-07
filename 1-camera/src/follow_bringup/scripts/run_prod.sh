#!/usr/bin/env bash
# 生产模式启动（无 Web）
set -euo pipefail
ROOT="${FOLLOW_WS_ROOT:-/home/sunrise/doc/1-camera}"
cd "$ROOT"
export FOLLOW_WS_ROOT="$ROOT"
source /opt/tros/humble/setup.bash
source "$ROOT/install/setup.bash"
exec ros2 launch follow_bringup follow_system.launch.py "$@"
