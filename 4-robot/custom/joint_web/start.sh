#!/bin/bash
set -eo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
export Q1_SDK_ROOT="${Q1_SDK_ROOT:-/home/sunrise/doc/4-robot/q1-sdk-v1.1.8.0}"
set +u
source /opt/ros/humble/setup.bash
source "$Q1_SDK_ROOT/install/setup.bash"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_LOCALHOST_ONLY=0
set -u
exec python3 -u "$ROOT/joint_web.py" "$@"