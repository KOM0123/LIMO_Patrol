#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
if [[ -n "${LIMO_WS_SETUP:-}" && -f "$LIMO_WS_SETUP" ]]; then
  source "$LIMO_WS_SETUP"
elif [[ -f /home/pbh/limo_ws/install/setup.bash ]]; then
  source /home/pbh/limo_ws/install/setup.bash
elif [[ -f "$HOME/wego_ws/install/setup.bash" ]]; then
  source "$HOME/wego_ws/install/setup.bash"
else
  echo "LIMO workspace를 찾지 못했습니다. LIMO_WS_SETUP을 지정하세요." >&2
  exit 1
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY=0
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec ros2 launch "$SCRIPT_DIR/unity_ui_standalone.launch.py"
