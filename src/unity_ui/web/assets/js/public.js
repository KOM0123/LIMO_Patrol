const camera = document.querySelector('#camera');
const placeholder = document.querySelector('#cameraPlaceholder');
const cameraState = document.querySelector('#cameraState');
const cameraInfo = document.querySelector('#cameraInfo');
let cameraBusy = false;
let cameraURL = null;

async function updateCamera() {
  if (cameraBusy || document.hidden) return;
  cameraBusy = true;
  let nextURL = null;
  try {
    const response = await fetch('/api/camera.jpg', {
      cache: 'no-store',
      signal: AbortSignal.timeout(2000),
    });
    if (!response.ok) throw new Error();
    const blob = await response.blob();
    nextURL = URL.createObjectURL(blob);
    const decoded = new Image();
    decoded.src = nextURL;
    await decoded.decode();
    camera.src = nextURL;
    if (cameraURL) URL.revokeObjectURL(cameraURL);
    cameraURL = nextURL;
    nextURL = null;
    camera.hidden = false;
    placeholder.hidden = true;
    cameraState.textContent = 'LIVE';
    cameraState.style.color = 'var(--mint)';
    cameraInfo.textContent = `${decoded.naturalWidth} × ${decoded.naturalHeight}`;
  } catch (error) {
    camera.hidden = true;
    placeholder.hidden = false;
    placeholder.textContent = '카메라 수신 대기 · 로봇 연결을 확인해 주세요';
    cameraState.textContent = '연결 대기';
    cameraState.style.color = 'var(--amber)';
    cameraInfo.textContent = '수신 없음';
  } finally {
    if (nextURL) URL.revokeObjectURL(nextURL);
    cameraBusy = false;
  }
}

async function updateStatus() {
  try {
    const response = await fetch('/api/status', {
      cache: 'no-store',
      signal: AbortSignal.timeout(1800),
    });
    if (!response.ok) throw new Error();
    const status = await response.json();
    const telemetry = status.telemetry || {};
    const battery = status.battery || {};
    const network = status.network || {};
    document.querySelector('#robotConnection').textContent = status.robot_connected
      ? '연결됨'
      : '연결 대기';
    document.querySelector('#speed').textContent =
      telemetry.odom_connected && Number.isFinite(telemetry.speed_mps)
        ? telemetry.speed_mps.toFixed(2)
        : '--';
    document.querySelector('#battery').textContent =
      battery.connected && Number.isFinite(battery.voltage)
        ? `${battery.voltage.toFixed(1)} V`
        : '수신 없음';
    document.querySelector('#latency').textContent =
      network.reachable && Number.isFinite(network.rtt_ms)
        ? `${network.rtt_ms.toFixed(1)} ms`
        : '응답 없음';
    document.querySelector('#lidar').textContent = telemetry.lidar_connected ? '연결됨' : '미연결';
    document.querySelector('#obstacle').textContent = telemetry.lidar_connected
      ? telemetry.obstacle_near
        ? '감지'
        : '없음'
      : '확인 불가';
  } catch (error) {
    document.querySelector('#robotConnection').textContent = '서버 연결 대기';
  }
}

updateCamera();
updateStatus();
setInterval(updateCamera, 200);
setInterval(updateStatus, 1500);
