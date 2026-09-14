#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
if [[ -n "${LIMO_WS_SETUP:-}" && -f "$LIMO_WS_SETUP" ]]; then
  source "$LIMO_WS_SETUP"
elif [[ -f /home/pbh/limo_ws/install/setup.bash ]]; then
  source /home/pbh/limo_ws/install/setup.bash
elif [[ -f "$HOME/wego_ws/install/setup.bash" ]]; then
  source "$HOME/wego_ws/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY=0
export LIMO_ROBOT_IP="${LIMO_ROBOT_IP:-192.168.210.200}"
export DASHBOARD_BIND_HOST="${DASHBOARD_BIND_HOST:-0.0.0.0}"
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec /usr/bin/python3 "$SCRIPT_DIR/server.py"
