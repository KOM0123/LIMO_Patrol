const logOutput = document.querySelector('#logOutput');
const toast = document.querySelector('#toast');
const robotState = document.querySelector('#robotState');
const headerState = document.querySelector('#headerState');
const fullscreenButton = document.querySelector('#fullscreenButton');
let lastConnectionSummary = '';
const MAX_VISIBLE_LOGS = 10;

function updateClock() {
  document.querySelector('#clock').textContent = new Intl.DateTimeFormat('ko-KR', {
    hour: '2-digit',
    minute: '2-digit',
    hour12: false,
  }).format(new Date());
}

function addLog(message, level = 'INFO', persist = true, savedTime = '') {
  const line = document.createElement('div');
  const time = savedTime
    ? savedTime.slice(-8)
    : new Intl.DateTimeFormat('ko-KR', {
        hour: '2-digit',
        minute: '2-digit',
        second: '2-digit',
        hour12: false,
      }).format(new Date());
  line.className = `log-line ${level.toLowerCase()}`;
  const timeLabel = document.createElement('span');
  timeLabel.className = 'log-time';
  timeLabel.textContent = time;
  const levelLabel = document.createElement('span');
  levelLabel.className = 'log-level';
  levelLabel.textContent = level;
  const messageLabel = document.createElement('span');
  messageLabel.className = 'log-message';
  messageLabel.textContent = message;
  line.append(timeLabel, levelLabel, messageLabel);
  logOutput.prepend(line);
  while (logOutput.children.length > MAX_VISIBLE_LOGS) logOutput.lastElementChild.remove();
  if (persist)
    fetch('/api/logs', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ message, level }),
    }).catch(() => {});
}

async function loadLogHistory() {
  try {
    const response = await fetch('/api/logs', { cache: 'no-store' });
    if (!response.ok) return;
    const { entries = [] } = await response.json();
    logOutput.replaceChildren();
    entries.forEach((entry) => addLog(entry.message, entry.level, false, entry.time));
  } catch (error) {}
}

function notify(message) {
  toast.querySelector('span').textContent = message;
  toast.classList.add('show');
  clearTimeout(notify.timer);
  notify.timer = setTimeout(() => toast.classList.remove('show'), 1800);
}

fullscreenButton.addEventListener('click', async () => {
  try {
    if (document.fullscreenElement) await document.exitFullscreen();
    else await document.documentElement.requestFullscreen();
  } catch (error) {
    notify('전체화면 전환에 실패했습니다. F11 키를 사용해주세요.');
    addLog('전체화면 전환 실패', 'WARN');
  }
});
document.addEventListener('fullscreenchange', () => {
  const active = Boolean(document.fullscreenElement);
  fullscreenButton.setAttribute('aria-pressed', String(active));
  fullscreenButton.querySelector('.fullscreen-copy b').textContent = active ? 'EXIT' : 'FULL';
  fullscreenButton.title = active ? '전체 화면 종료' : '전체 화면';
  fullscreenButton.setAttribute('aria-label', active ? '전체 화면 종료' : '전체 화면');
});

document.querySelectorAll('[data-action]').forEach((button) =>
  button.addEventListener('click', async () => {
    const action = button.dataset.action;
    if (action === '출발' || action === '복귀') {
      try {
        const response = await fetch('/api/mission', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ command: action === '출발' ? 'START' : 'RETURN' }),
          signal: AbortSignal.timeout(5000),
        });
        if (response.status === 401) {
          location.href = '/login.html';
          return;
        }
        const result = await response.json();
        if (!response.ok) throw new Error(result.error || '임무 요청 실패');
        notify(`${action} 요청 승인 · ${result.state}`);
        addLog(`${action} 요청 승인 · ${result.state}`, 'SUCCESS');
        await updateRobotStatus();
      } catch (error) {
        notify(error.message);
        addLog(`${action} 요청 실패`, 'ERROR');
      }
      return;
    }
    if (action === '센서 재시작') {
      try {
        const response = await fetch('/api/sensors/restart', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: '{}',
        });
        const result = await response.json();
        if (result.log) addLog(result.log.message, result.log.level, false, result.log.time);
        if (response.status === 401) {
          location.href = '/login.html';
          return;
        }
        if (!response.ok) throw new Error();
        await updateRobotStatus();
        notify('센서 재시작 요청을 처리했습니다. 안전 상태는 별도로 확인합니다.');
      } catch (error) {
        notify('센서 재시작에 실패했습니다.');
        return;
      }
      return;
    }
    if (action === '일시 정지' || action === '재개') {
      try {
        const response = await fetch('/api/pause', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ paused: action === '일시 정지' }),
        });
        if (response.status === 401) {
          location.href = '/login.html';
          return;
        }
        if (!response.ok) throw new Error(String(response.status));
      } catch (error) {
        const emergencyBlocked = action === '재개' && error.message === '409';
        notify(
          emergencyBlocked
            ? '안전 상태와 임무의 재개 가능 여부를 확인해주세요.'
            : `${action} 명령 전송에 실패했습니다.`,
        );
        addLog(emergencyBlocked ? '긴급 정지 중 재개 차단' : `${action} 명령 실패`, 'ERROR');
        return;
      }
    }
    document.querySelectorAll('[data-action]').forEach((item) => item.classList.remove('pressed'));
    button.classList.add('pressed');
    if (action === '출발' || action === '재개') {
      robotState.textContent = '이동 중';
      headerState.textContent = 'ROBOT MOVING';
    }
    if (action === '일시 정지') {
      robotState.textContent = '일시 정지';
      headerState.textContent = 'ROBOT PAUSED';
    }
    addLog(`${action} 요청`);
    notify(`${action} 명령을 확인했습니다.`);
  }),
);

const emergency = document.querySelector('#emergency');
emergency.addEventListener('click', async () => {
  if (
    emergency.classList.contains('engaged') &&
    !window.confirm('주변과 로봇 상태를 확인했습니다. 비상 정지를 해제할까요?')
  )
    return;
  emergency.disabled = true;
  let serverLogged = false;
  try {
    const response = await fetch('/api/emergency', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        activate: !emergency.classList.contains('engaged'),
        acknowledgement: emergency.classList.contains('engaged'),
      }),
    });
    const result = await response.json();
    if (result.log) {
      addLog(result.log.message, result.log.level, false, result.log.time);
      serverLogged = true;
    }
    if (response.status === 401) {
      location.href = '/login.html';
      return;
    }
    if (!response.ok) throw new Error();
    if (result.released) {
      emergency.classList.remove('engaged');
      robotState.textContent = '일시 정지';
      headerState.textContent = 'ROBOT PAUSED';
      notify('안전 감독기가 비상 정지 해제를 승인했습니다.');
    } else {
      emergency.classList.add('engaged');
      robotState.textContent = '긴급 정지';
      headerState.textContent = 'EMERGENCY STOP';
      notify('안전 감독기가 비상 정지 요청을 승인했습니다.');
    }
  } catch (error) {
    notify('긴급 정지 상태 변경에 실패했습니다.');
    if (!serverLogged) addLog('긴급 정지 상태 변경 실패', 'ERROR');
  } finally {
    emergency.disabled = false;
  }
});

document.querySelector('#cameraToggle').addEventListener('click', async (event) => {
  const button = event.currentTarget;
  const active = !button.classList.contains('active');
  try {
    const response = await fetch('/api/camera', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ enabled: active }),
    });
    if (response.status === 401) {
      location.href = '/login.html';
      return;
    }
    if (!response.ok) throw new Error();
  } catch (error) {
    notify('카메라 제어 서비스에 연결할 수 없습니다.');
    addLog('카메라 제어 실패', 'ERROR');
    return;
  }
  button.classList.toggle('active', active);
  button.setAttribute('aria-pressed', String(active));
  document.querySelector('#cameraState').textContent = active ? 'ON' : 'OFF';
  addLog(`카메라 ${active ? 'ON' : 'OFF'}`);
});

document.querySelector('#clearLog').addEventListener('click', () => logOutput.replaceChildren());

function setStatus(id, value, connected) {
  const element = document.querySelector(`#${id}`);
  element.textContent = value;
  element.classList.toggle('good', connected);
  const dot = element.closest('.status-card')?.querySelector('.status-dot');
  dot?.classList.toggle('ok', connected);
}

function estimateBattery(voltage) {
  if (!Number.isFinite(voltage)) return null;
  return Math.round(Math.max(0, Math.min(100, ((voltage - 10.5) / (12.6 - 10.5)) * 100)) / 5) * 5;
}

function updateObjectDetections(status) {
  const detections = status.object_detections || {};
  const connected = Boolean(detections.connected);
  const items = {
    liquidDetection: 'liquid',
    boxDetection: 'box',
    palletDetection: 'pallet',
    nutDetection: 'nut',
    boltDetection: 'bolt',
  };
  Object.entries(items).forEach(([id, key]) => {
    const element = document.querySelector(`#${id}`);
    const sourceConnected = key === 'liquid' ? Boolean(detections.liquid_connected) : connected;
    const detected = sourceConnected && Boolean(detections[key]);
    element.textContent = sourceConnected ? (detected ? '감지' : '없음') : '미연결';
    element.classList.toggle('detected', detected);
    element.classList.toggle('good', sourceConnected && !detected);
  });
  const anyDetected = ['liquid', 'box', 'pallet', 'nut', 'bolt'].some((key) =>
    Boolean(detections[key]),
  );
  setStatus('detectState', anyDetected ? 'ON' : 'OFF', anyDetected);
}

async function updateRobotStatus() {
  try {
    const response = await fetch('/api/status', {
      cache: 'no-store',
      signal: AbortSignal.timeout(1000),
    });
    if (response.status === 401) {
      location.href = '/login.html';
      return;
    }
    if (!response.ok) throw new Error();
    const status = await response.json();
    updateObjectDetections(status);
    const startButton = document.querySelector('[data-action="출발"]');
    startButton.disabled =
      !status.default_trajectory_id || Boolean(status.safety?.blocked) || !status.safety?.fresh;
    startButton.title = status.default_trajectory_id
      ? `출발 경로: ${status.default_trajectory_id}`
      : 'REAR_DEFAULT_TRAJECTORY 경로 설정이 필요합니다';
    document.querySelector('[data-action="복귀"]').disabled =
      Boolean(status.safety?.blocked) || !status.safety?.fresh;
    emergency.classList.toggle('engaged', Boolean(status.emergency_active));
    const speed = Number.isFinite(status.speed_mps) ? status.speed_mps : null;
    document.querySelector('#robotSpeed').innerHTML =
      speed === null ? '--' : `${speed.toFixed(2)} <small>m/s</small>`;
    document.querySelector('#robotNetwork').textContent = status.network?.reachable
      ? '연결됨'
      : '끊김';
    document
      .querySelector('#robotNetwork')
      .classList.toggle('good', Boolean(status.network?.reachable));
    const obstacle = document.querySelector('#frontObstacle');
    obstacle.textContent = status.lidar_connected
      ? status.front_obstacle
        ? `감지 ${status.front_distance_m.toFixed(1)}m`
        : '없음'
      : '--';
    obstacle.classList.toggle('good', status.lidar_connected && !status.front_obstacle);
    setStatus('mapState', status.map_connected ? '정상' : '미연결', status.map_connected);
    setStatus('lidarState', status.lidar_connected ? '연결됨' : '미연결', status.lidar_connected);
    const cameraConnected = Boolean(status.camera_connected);
    document.querySelector('#cameraState').textContent = cameraConnected ? 'ON' : 'OFF';
    document.querySelector('#cameraToggle').classList.toggle('active', cameraConnected);
    const percent = estimateBattery(status.battery_voltage);
    document.querySelector('.battery b').textContent = percent === null ? '--' : `${percent}%`;
    document.querySelector('.battery span i').style.width = percent === null ? '0%' : `${percent}%`;
    if (status.emergency_active) {
      robotState.textContent = '긴급 정지';
      headerState.textContent = 'EMERGENCY STOP';
    } else if (!status.safety?.fresh) {
      robotState.textContent = '안전 상태 확인 중';
      headerState.textContent = 'SAFETY UNKNOWN';
    } else {
      const moving = speed !== null && speed > 0.01;
      robotState.textContent = status.paused ? '일시 정지' : moving ? '이동 중' : '대기 중';
      headerState.textContent = status.paused
        ? 'ROBOT PAUSED'
        : moving
          ? 'ROBOT MOVING'
          : 'ROBOT READY';
    }
    const summary = [
      status.network?.reachable,
      status.lidar_connected,
      status.camera_connected,
      status.detection_connected,
    ]
      .map(Boolean)
      .join(',');
    if (lastConnectionSummary && summary !== lastConnectionSummary)
      addLog('로봇 센서 연결 상태가 변경되었습니다.', 'WARN');
    lastConnectionSummary = summary;
  } catch (error) {
    document.querySelector('#robotNetwork').textContent = '끊김';
    document.querySelector('#robotNetwork').classList.remove('good');
    headerState.textContent = 'SERVER OFFLINE';
    robotState.textContent = '상태 확인 불가';
    document.querySelector('[data-action="출발"]').disabled = true;
    document.querySelector('[data-action="복귀"]').disabled = true;
  }
}

updateClock();
setInterval(updateClock, 1000);
loadLogHistory().finally(() => addLog('후면 제어 패널 준비 완료', 'SUCCESS'));
updateRobotStatus();
setInterval(updateRobotStatus, 1500);
