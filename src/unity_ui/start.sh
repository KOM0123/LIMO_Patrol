#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
UNITY_SETUP="${UNITY_WS_SETUP:-$SCRIPT_DIR/../../install/setup.bash}"
if [[ -n "${LIMO_WS_SETUP:-}" && -f "$LIMO_WS_SETUP" ]]; then
  source "$LIMO_WS_SETUP"
fi
if [[ ! -f "$UNITY_SETUP" ]]; then
  echo "먼저 프로젝트를 빌드하거나 UNITY_WS_SETUP을 지정하세요." >&2
  exit 1
fi
source "$UNITY_SETUP"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY=0
export LIMO_ROBOT_IP="${LIMO_ROBOT_IP:-192.168.210.200}"
export DASHBOARD_BIND_HOST="${DASHBOARD_BIND_HOST:-127.0.0.1}"
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec /usr/bin/python3 "$SCRIPT_DIR/server.py"
