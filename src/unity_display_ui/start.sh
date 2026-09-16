#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /home/pbh/limo_ws/install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY=0
export LIMO_ROBOT_IP="${LIMO_ROBOT_IP:-192.168.210.200}"
export REAR_DISPLAY_BIND_HOST="${REAR_DISPLAY_BIND_HOST:-0.0.0.0}"
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec /usr/bin/python3 "$SCRIPT_DIR/server.py"
