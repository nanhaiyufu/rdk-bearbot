#!/bin/bash
# Dev-PC: send text to robot TTS via PlayTts service.
set -eo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$ROOT/../.." && pwd)"
SDK_SETUP="${SDK_SETUP:-$REPO_ROOT/q1-sdk-v1.1.8.0/install/setup.bash}"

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

if [[ $# -eq 0 ]]; then
  echo "No initial text. Type a line and press Enter to speak it."
fi

date

exec python3 -u "$ROOT/play_tts.py" "$@"
date
