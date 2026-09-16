#!/usr/bin/env bash
# Install only on the LIMO robot, after downloading cpu_temperature.py.
set -euo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CPU_TEMPERATURE_SOURCE="${CPU_TEMPERATURE_SOURCE:-$SCRIPT_DIR/cpu_temperature.py}"
if [ "$EUID" -ne 0 ]; then
  echo 'Run this installer with sudo.' >&2
  exit 1
fi
if ! id wego >/dev/null 2>&1 || [ ! -f "$CPU_TEMPERATURE_SOURCE" ] || [ ! -f /opt/ros/humble/setup.bash ]; then
  echo 'Run this installer on the LIMO robot beside cpu_temperature.py.' >&2
  exit 1
fi
install -d -m 755 /opt/limo-cpu-temperature
install -m 644 "$CPU_TEMPERATURE_SOURCE" /opt/limo-cpu-temperature/cpu_temperature.py
cat > /etc/systemd/system/limo-cpu-temperature.service <<'UNIT'
[Unit]
Description=LIMO Jetson CPU temperature ROS2 publisher
Wants=network-online.target
After=network-online.target
StartLimitIntervalSec=0

[Service]
Type=simple
User=wego
WorkingDirectory=/opt/limo-cpu-temperature
Environment=ROS_DOMAIN_ID=0
Environment=ROS_LOCALHOST_ONLY=0
Environment=PYTHONUNBUFFERED=1
Environment=PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
ExecStart=/bin/bash -c 'source /opt/ros/humble/setup.bash && exec /usr/bin/python3 /opt/limo-cpu-temperature/cpu_temperature.py'
Restart=always
RestartSec=5
KillSignal=SIGINT
TimeoutStopSec=10

[Install]
WantedBy=multi-user.target
UNIT
systemctl daemon-reload
systemctl enable limo-cpu-temperature.service
systemctl restart limo-cpu-temperature.service
systemctl --no-pager --full status limo-cpu-temperature.service
