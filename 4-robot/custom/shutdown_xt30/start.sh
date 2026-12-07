#!/bin/bash
# Start BMS shutdown-intent → XT30 OFF guard on motion-control board.
set -eo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
LOG_DIR="${LOG_DIR:-$ROOT/logs}"
PID_FILE="$LOG_DIR/shutdown_xt30_guard.pid"
SDK_SETUP="${SDK_SETUP:-/home/run/q1-sdk-v1.1.8.0/install/setup.bash}"
DDS_XML_STANDARD="/robot/software/entry/cfg/standard/ros_dds_configuration.xml"
DDS_XML_DEVELOP="/robot/software/entry/cfg/develop/ros_dds_configuration.xml"

mkdir -p "$LOG_DIR"

# Prefer robot running-mode DDS profile so we join the same domain graph.
if [[ -n "${RUNNING_MODE:-}" && -f "/robot/software/entry/cfg/${RUNNING_MODE}/ros_dds_configuration.xml" ]]; then
  DDS_XML="/robot/software/entry/cfg/${RUNNING_MODE}/ros_dds_configuration.xml"
elif [[ -f "$DDS_XML_STANDARD" ]]; then
  # Infer from a live process if possible
  _pid="$(pgrep -n mc_app_main 2>/dev/null || true)"
  if [[ -n "$_pid" ]]; then
    _mode="$(tr '\0' '\n' < "/proc/$_pid/environ" 2>/dev/null | awk -F= '/^RUNNING_MODE=/{print $2; exit}')"
    if [[ -n "$_mode" && -f "/robot/software/entry/cfg/${_mode}/ros_dds_configuration.xml" ]]; then
      DDS_XML="/robot/software/entry/cfg/${_mode}/ros_dds_configuration.xml"
    else
      DDS_XML="$DDS_XML_STANDARD"
    fi
  else
    DDS_XML="$DDS_XML_STANDARD"
  fi
elif [[ -f "$DDS_XML_DEVELOP" ]]; then
  DDS_XML="$DDS_XML_DEVELOP"
else
  DDS_XML=""
fi

# ROS/ament setup scripts reference optional unset vars; don't use nounset around them.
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

if [[ -n "$DDS_XML" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$DDS_XML"
  export FASTDDS_DEFAULT_PROFILES_FILE="$DDS_XML"
fi
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"

DAEMON=0
if [[ "${1:-}" == "--daemon" || "${1:-}" == "-d" ]]; then
  DAEMON=1
fi

if [[ -f "$PID_FILE" ]]; then
  old_pid="$(cat "$PID_FILE" 2>/dev/null || true)"
  if [[ -n "${old_pid}" ]] && kill -0 "$old_pid" 2>/dev/null; then
    echo "[start] already running pid=$old_pid"
    exit 0
  fi
  rm -f "$PID_FILE"
fi

TS="$(date '+%Y%m%d_%H%M%S')"
LOG_FILE="$LOG_DIR/guard_${TS}.log"

echo "[start] DDS_XML=${DDS_XML:-<unset>}"
echo "[start] log=$LOG_FILE"

if [[ "$DAEMON" -eq 1 ]]; then
  nohup python3 -u "$ROOT/shutdown_xt30_guard.py" >>"$LOG_FILE" 2>&1 &
  echo $! >"$PID_FILE"
  echo "[start] daemon pid=$(cat "$PID_FILE")"
else
  exec python3 -u "$ROOT/shutdown_xt30_guard.py"
fi
