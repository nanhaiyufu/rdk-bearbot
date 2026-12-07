#!/bin/bash
# Stop PC force-shutdown guard (does NOT power off the PC).
set -eo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
LOG_DIR="${LOG_DIR:-$ROOT/logs}"
PID_FILE="$LOG_DIR/pc_force_shutdown_guard.pid"
UNIT=pc_force_shutdown.service

# Prefer stopping the systemd unit when it owns the process.
if systemctl is-active --quiet "$UNIT" 2>/dev/null; then
  sudo -n systemctl stop "$UNIT"
  echo "[stop] stopped systemd unit $UNIT"
  rm -f "$PID_FILE"
  exit 0
fi

if [[ ! -f "$PID_FILE" ]]; then
  pkill -f "$ROOT/pc_force_shutdown_guard.py" 2>/dev/null || true
  echo "[stop] no pid file; tried pkill"
  exit 0
fi

pid="$(cat "$PID_FILE")"
if kill -0 "$pid" 2>/dev/null; then
  kill -TERM "$pid" || true
  for _ in 1 2 3 4 5; do
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.4
  done
  if kill -0 "$pid" 2>/dev/null; then
    kill -KILL "$pid" || true
  fi
  echo "[stop] stopped pid=$pid"
else
  echo "[stop] stale pid=$pid"
fi
rm -f "$PID_FILE"
