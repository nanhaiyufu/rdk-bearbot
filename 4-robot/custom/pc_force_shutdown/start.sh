#!/bin/bash
# Dev-PC: listen robot BMS shutdown intent → force poweroff this machine.
# Under systemd (INVOCATION_ID set): run foreground, no pid file / nohup.
set -eo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
LOG_DIR="${LOG_DIR:-$ROOT/logs}"
PID_FILE="$LOG_DIR/pc_force_shutdown_guard.pid"
REPO_ROOT="$(cd "$ROOT/../.." && pwd)"
SDK_SETUP="${SDK_SETUP:-$REPO_ROOT/q1-sdk-v1.1.8.0/install/setup.bash}"
UNDER_SYSTEMD=0
if [[ -n "${INVOCATION_ID:-}" ]]; then
  UNDER_SYSTEMD=1
fi

mkdir -p "$LOG_DIR"

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [[ -f "$SDK_SETUP" ]]; then
  # shellcheck disable=SC1090
  source "$SDK_SETUP"
else
  echo "[start] WARN: SDK setup not found: $SDK_SETUP" >&2
fi
set -u

export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
# aimdk_msgs hook sets FASTRTPS/FASTDDS profiles (interfaceWhiteList includes 10.1.1.99).

DAEMON=0
EXTRA_ARGS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --daemon|-d) DAEMON=1 ;;
    *) EXTRA_ARGS+=("$1") ;;
  esac
  shift
done

if [[ "$UNDER_SYSTEMD" -eq 1 ]]; then
  # systemd owns lifecycle; never nohup / pid-file.
  DAEMON=0
fi

if [[ "$UNDER_SYSTEMD" -eq 0 && -f "$PID_FILE" ]]; then
  old_pid="$(cat "$PID_FILE" 2>/dev/null || true)"
  if [[ -n "${old_pid}" ]] && kill -0 "$old_pid" 2>/dev/null; then
    echo "[start] already running pid=$old_pid"
    exit 0
  fi
  rm -f "$PID_FILE"
fi

echo "[start] SDK_SETUP=$SDK_SETUP"
echo "[start] FASTRTPS_DEFAULT_PROFILES_FILE=${FASTRTPS_DEFAULT_PROFILES_FILE:-<unset>}"
echo "[start] args=${EXTRA_ARGS[*]:-<none>}"
echo "[start] under_systemd=$UNDER_SYSTEMD"

if [[ "$DAEMON" -eq 1 ]]; then
  TS="$(date '+%Y%m%d_%H%M%S')"
  LOG_FILE="$LOG_DIR/guard_${TS}.log"
  echo "[start] log=$LOG_FILE"
  nohup python3 -u "$ROOT/pc_force_shutdown_guard.py" "${EXTRA_ARGS[@]}" >>"$LOG_FILE" 2>&1 &
  echo $! >"$PID_FILE"
  echo "[start] daemon pid=$(cat "$PID_FILE")"
else
  exec python3 -u "$ROOT/pc_force_shutdown_guard.py" "${EXTRA_ARGS[@]}"
fi
