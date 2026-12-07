#!/usr/bin/env bash
# 测试模式启动（Web :8000）
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
# scripts 安装后路径不同；优先环境变量
ROOT="${FOLLOW_WS_ROOT:-/home/sunrise/doc/1-camera}"
cd "$ROOT"
export FOLLOW_WS_ROOT="$ROOT"
source /opt/tros/humble/setup.bash
source "$ROOT/install/setup.bash"
mkdir -p "$ROOT/bags"
exec ros2 launch follow_bringup follow_system_test.launch.py "$@"
