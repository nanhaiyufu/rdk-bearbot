#!/bin/bash
# Stop background shutdown_xt30_guard (sends SIGTERM → also cuts XT30).
set -eo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
LOG_DIR="${LOG_DIR:-$ROOT/logs}"
PID_FILE="$LOG_DIR/shutdown_xt30_guard.pid"

if [[ ! -f "$PID_FILE" ]]; then
  # Fallback: kill by node script name
  pkill -f "$ROOT/shutdown_xt30_guard.py" 2>/dev/null || true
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
