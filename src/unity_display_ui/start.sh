#!/usr/bin/env bash
# 동일 작업공간의 ROS 환경을 불러오고 후면 화면을 실행한다.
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
export REAR_DISPLAY_BIND_HOST="${REAR_DISPLAY_BIND_HOST:-127.0.0.1}"
exec /usr/bin/python3 "$SCRIPT_DIR/server.py"
