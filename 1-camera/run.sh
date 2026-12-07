#!/bin/bash
# Start GS130W video capture on RDK X5.
#
#   ./run.sh                 capture only (follow pipeline, no web server)
#   ./run.sh --preview       also host the TROS preview (page :8000, video websocket :8080)
#
# Extra arguments are forwarded to ros2 launch, for example:
#   ./run.sh --preview mipi_rotation:=270.0
#
# Output rotation defaults to 90 degrees: 180 degrees from the 270-degree
# landscape mount, so the preview is upside down relative to that view.

set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

PREVIEW=0
LAUNCH_ARGS=()

usage() {
  cat <<EOF
Usage: $(basename "$0") [--preview | --no-preview] [ros2 launch args...]

Start GS130W video capture. Camera enable pins GPIO353 (MIPI host0, next
to the Ethernet jack) and GPIO351 (MIPI host2) are turned on first.

  --preview      Host the websocket preview at http://<board>:8000
                 (the video stream itself is on port 8080)
  --no-preview   Capture only (default)

Override the default 90-degree rotation with mipi_rotation:=0.0|90.0|180.0|270.0
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --preview) PREVIEW=1; shift ;;
    --no-preview) PREVIEW=0; shift ;;
    -h|--help) usage; exit 0 ;;
    --) shift; LAUNCH_ARGS+=("$@"); break ;;
    -*) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
    *) LAUNCH_ARGS+=("$1"); shift ;;
  esac
done

if pgrep -f 'ros2 launch follow_bringup follow_system' >/dev/null; then
  echo "capture is already running (ros2 launch follow_bringup follow_system*). Stop it before starting another." >&2
  exit 1
fi

enable_cam_gpio() {
  local gpio="$1"
  local path="/sys/class/gpio/gpio${gpio}"
  if [[ ! -d "$path" ]]; then
    echo "$gpio" | sudo tee /sys/class/gpio/export >/dev/null
  fi
  echo out | sudo tee "${path}/direction" >/dev/null
  echo 0 | sudo tee "${path}/value" >/dev/null
  sleep 0.1
  echo 1 | sudo tee "${path}/value" >/dev/null
  echo "gpio${gpio}=$(cat "${path}/value")"
}

enable_cam_gpio 353
enable_cam_gpio 351

for setup in \
  /opt/tros/humble/setup.bash \
  "${ROOT}/third_party/mipi_cam_ws/install/setup.bash" \
  "${ROOT}/install/setup.bash"
do
  if [[ ! -f "$setup" ]]; then
    echo "missing ${setup}" >&2
    exit 1
  fi
  # shellcheck disable=SC1090
  source "$setup"
done
export FOLLOW_WS_ROOT="$ROOT"

has_rotation=0
for arg in "${LAUNCH_ARGS[@]}"; do
  if [[ "$arg" == mipi_rotation:=* ]]; then
    has_rotation=1
  fi
done
if [[ "$has_rotation" -eq 0 ]]; then
  LAUNCH_ARGS+=(mipi_rotation:=90.0)
fi

if [[ "$PREVIEW" -eq 1 ]]; then
  echo "Web preview (page :8000, video websocket :8080):"
  hostname -I | awk '{for (i = 1; i <= NF; i++) if ($i !~ /:/) print "  http://" $i ":8000/"}'
  exec ros2 launch follow_bringup follow_system_test.launch.py "${LAUNCH_ARGS[@]}"
fi

echo "Starting capture without websocket preview."
exec ros2 launch follow_bringup follow_system.launch.py "${LAUNCH_ARGS[@]}"
