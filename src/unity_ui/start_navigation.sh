#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -n "${LIMO_WS_SETUP:-}" && -f "$LIMO_WS_SETUP" ]]; then
  source "$LIMO_WS_SETUP"
fi
UNITY_SETUP="${UNITY_WS_SETUP:-$SCRIPT_DIR/../../install/setup.bash}"
if [[ ! -f "$UNITY_SETUP" ]]; then
  echo "먼저 프로젝트를 빌드하거나 UNITY_WS_SETUP을 지정하세요." >&2
  exit 1
fi
source "$UNITY_SETUP"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
exec ros2 launch unity_navigation limo_navigation.launch.py "$@"
