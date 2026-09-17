// 화면 배터리 값은 전압 기반 추정이며 자동 복귀의 백분율 입력으로 사용하지 않는다.
let bridgeReady = false;
let desired = { linear: 0, angular: 0 };
let sending = false;
let generation = 0;
let robotIsMoving = false;
let missionState = 'UNKNOWN';
const AUTO_MISSION_STATES = ['PATROLLING', 'INSPECTING', 'RETURNING'];
const robotSignal = document.querySelector('#robotSignal');
function renderMissionState() {
  if (AUTO_MISSION_STATES.includes(missionState)) {
    robotSignal.textContent = 'AUTO PATROL';
    return;
  }
  const moving = robotIsMoving || Boolean(desired.linear || desired.angular);
  robotSignal.textContent = moving ? 'MISSION CONTROL' : 'ROBOT WAITING';
}
function resetDrive() {
  generation++;
  desired = { linear: 0, angular: 0 };
  stopAll(bridgeReady ? '수동 제어 대기 중' : '로봇 연결 대기 중');
}
async function sendDrive() {
  if (sending) return;
  sending = true;
  const version = generation;
  try {
    const response = await fetch('/api/command', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(desired),
      signal: AbortSignal.timeout(300),
    });
    if (!response.ok) throw new Error('명령 전송 실패');
  } catch (error) {
    bridgeReady = false;
    desired = { linear: 0, angular: 0 };
    renderMissionState();
    clearDriveInputs();
    driveStatus.textContent = '명령 전송 실패 · 정지';
  } finally {
    sending = false;
    if (version !== generation) sendDrive();
  }
}
window.addEventListener('limo-command', ({ detail }) => {
  desired = { linear: 0, angular: 0 };
  if (detail.active && bridgeReady) {
    const velocity = Math.min(0.5, detail.speed);
    const [forward, turn] = driveVectors[detail.direction] || [0, 0];
    desired.linear = forward * velocity;
    desired.angular = turn * 0.5;
  }
  if (detail.active && !bridgeReady) {
    clearDriveInputs();
    driveStatus.textContent = '로봇 연결 후 제어할 수 있습니다';
    return;
  }
  renderMissionState();
  generation++;
  sendDrive();
});
window.addEventListener('limo-mission-selection', async ({ detail }) => {
  desired = { linear: 0, angular: 0 };
  generation++;
  sendDrive();
  missionApply.disabled = true;
  missionSelectionState.textContent = 'Nav2 전송 중';
  missionSelectionState.classList.remove('applied');
  try {
    const response = await fetch('/api/mission', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ trajectory_id: detail.trajectory_id }),
      signal: AbortSignal.timeout(3500),
    });
    const payload = await response.json().catch(() => ({}));
    if (!response.ok) throw new Error(payload.error || '미션 전송 실패');
    missionState = payload.mission?.state || missionState;
    missionSelectionState.textContent = formatMissionSelection();
    missionSelectionState.classList.add('applied');
    notify('주행 미션 시작', formatMissionSelection());
    addLog(`${formatMissionSelection()} Nav2 전송 완료`, 'SUCCESS');
    renderMissionState();
  } catch (error) {
    missionSelectionState.textContent = '설정 실패';
    notify('주행 미션 실패', error.message);
    addLog(`주행 미션 실패 · ${error.message}`, 'ERROR');
    renderMissionState();
  } finally {
    missionApply.disabled = !trajectorySelect.value;
  }
});
window.addEventListener('limo-mission-cancel', async () => {
  try {
    const response = await fetch('/api/mission/cancel', {
      method: 'POST',
      signal: AbortSignal.timeout(2500),
    });
    if (!response.ok) throw new Error('미션 취소 실패');
    missionState = 'READY';
    renderMissionState();
  } catch (error) {
    addLog(error.message, 'ERROR');
  }
});
setInterval(() => {
  if (desired.linear || desired.angular) sendDrive();
}, 100);
function estimateBatteryPercent(voltage) {
  if (!Number.isFinite(voltage) || voltage <= 0) return null;
  const percent = Math.max(0, Math.min(100, ((voltage - 10.5) / (12.6 - 10.5)) * 100));
  return Math.round(percent / 5) * 5;
}
function renderRobotStats(status) {
  if (status?.safety) {
    emergencyOn = Boolean(status.safety.fresh && status.safety.latched);
    emergency.classList.toggle('engaged', emergencyOn);
    emergency.querySelector('b').textContent = status.safety.fresh
      ? status.safety.latched
        ? '비상 정지 해제'
        : '비상 정지'
      : '안전 상태 확인 중';
  }
  const telemetry = status?.telemetry;
  missionState = status?.mission?.state || 'UNKNOWN';
  const speedOK = telemetry?.odom_connected && Number.isFinite(telemetry?.speed_mps);
  robotIsMoving = Boolean(speedOK && telemetry.speed_mps > 0.01);
  renderMissionState();
  currentSpeed.textContent = speedOK ? telemetry.speed_mps.toFixed(2) : '--';
  document.querySelector('#currentSpeedStatus').textContent = speedOK
    ? '로봇 오도메트리 기준'
    : '속도 수신 없음';
  const distance = document.querySelector('#travelDistance');
  const distanceState = document.querySelector('#distanceStatus');
  const lidar = document.querySelector('#lidarState');
  const lidarRate = document.querySelector('#lidarRate');
  distance.textContent = Number.isFinite(telemetry?.distance_m)
    ? telemetry.distance_m.toFixed(1)
    : '--';
  distanceState.textContent = telemetry?.odom_connected ? '이번 실행 누적' : '오도메트리 수신 없음';
  lidar.textContent = telemetry?.lidar_connected ? '연결됨' : '미연결';
  lidar.classList.toggle('good', Boolean(telemetry?.lidar_connected));
  lidarRate.textContent = telemetry?.lidar_connected
    ? Number.isFinite(telemetry.lidar_hz)
      ? `${telemetry.lidar_hz.toFixed(1)} Hz`
      : '수신 중'
    : '스캔 수신 없음';
  const obstacleState = document.querySelector('#obstacleState');
  const obstacleDetail = document.querySelector('#obstacleDetail');
  const obstacleKnown = telemetry?.lidar_connected && typeof telemetry?.obstacle_near === 'boolean';
  const obstacleOn = obstacleKnown && telemetry.obstacle_near;
  obstacleState.textContent = obstacleKnown ? (obstacleOn ? 'ON' : 'OFF') : '대기';
  obstacleState.classList.toggle('on', obstacleOn);
  obstacleState.classList.toggle('off', obstacleKnown && !obstacleOn);
  obstacleDetail.textContent = !obstacleKnown
    ? 'LiDAR 수신 대기'
    : obstacleOn
      ? `30cm 이내 감지 · ${Math.round(telemetry.nearest_obstacle_m * 100)}cm`
      : '30cm 이내 장애물 없음';
  const battery = status?.battery;
  const network = status?.network;
  const voltage = document.querySelector('#batteryPercent');
  const batteryState = document.querySelector('#batteryStatus');
  const latency = document.querySelector('#networkLatency');
  const networkState = document.querySelector('#networkStatus');
  const batteryOK = battery?.connected && Number.isFinite(battery.voltage);
  const networkOK = network?.reachable && Number.isFinite(network.rtt_ms);
  const estimate = batteryOK ? estimateBatteryPercent(battery.voltage) : null;
  voltage.value = estimate !== null ? `약 ${estimate}` : '--';
  batteryState.textContent = batteryOK
    ? `${battery.voltage.toFixed(1)} V · 전압 기반 추정`
    : '상태 수신 없음';
  batteryState.classList.toggle('connected', Boolean(batteryOK));
  latency.value = networkOK ? network.rtt_ms.toFixed(1) : '--';
  networkState.textContent = networkOK ? '로봇 응답 정상' : '로봇 응답 없음';
  networkState.classList.toggle('connected', Boolean(networkOK));
  networkState.title = network?.host || '';
  applyManualEnabled(Boolean(status?.manual_enabled));
}
const manualToggleButton = document.querySelector('#manualToggle');
const manualToggleLabel = document.querySelector('#manualToggleLabel');
const drivePanelElement = document.querySelector('#drivePanel');
let manualEnabled = false;
let manualToggleBusy = false;
function applyManualEnabled(enabled) {
  manualEnabled = enabled;
  manualToggleButton.classList.toggle('on', enabled);
  manualToggleButton.setAttribute('aria-pressed', String(enabled));
  manualToggleLabel.textContent = enabled ? 'ON' : 'OFF';
  drivePanelElement.classList.toggle('manual-off', !enabled);
  if (!enabled && (desired.linear || desired.angular)) resetDrive();
}
manualToggleButton.addEventListener('click', async () => {
  if (manualToggleBusy) return;
  manualToggleBusy = true;
  manualToggleButton.disabled = true;
  const next = !manualEnabled;
  try {
    const response = await fetch(next ? '/api/drive/enable' : '/api/drive/disable', {
      method: 'POST',
      signal: AbortSignal.timeout(2000),
    });
    const payload = await response.json().catch(() => ({}));
    if (!response.ok) throw new Error(payload.error || '수동 제어 전환 실패');
    applyManualEnabled(Boolean(payload.manual_enabled));
    addLog(
      payload.manual_enabled ? '수동 제어 ON' : '수동 제어 OFF',
      payload.manual_enabled ? 'WARN' : 'SUCCESS',
    );
  } catch (error) {
    addLog(error.message, 'ERROR');
  } finally {
    manualToggleBusy = false;
    manualToggleButton.disabled = false;
  }
});
async function checkBridge() {
  try {
    const response = await fetch('/api/status', { signal: AbortSignal.timeout(1000) });
    if (!response.ok) throw new Error('bridge unavailable');
    const status = await response.json();
    renderRobotStats(status);
    window.dispatchEvent(new CustomEvent('limo-status', { detail: status }));
    bridgeReady = status.subscribers > 0;
  } catch {
    bridgeReady = false;
    renderRobotStats(null);
  }
  document.querySelector('#robotConnection').textContent = bridgeReady
    ? 'ROS 제어 경로 연결됨'
    : '로봇 연결 대기';
  if (!bridgeReady && (desired.linear || desired.angular)) resetDrive();
}
window.addEventListener('blur', resetDrive);
document.addEventListener('visibilitychange', () => {
  if (document.hidden) resetDrive();
});
window.addEventListener('pagehide', resetDrive);
checkBridge();
setInterval(checkBridge, 250);
