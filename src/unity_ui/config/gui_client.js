/** Integration-only client: no widgets, control services, SQL or cmd_vel. */
export async function loadHistory(baseUrl = '', signal) {
  const response = await fetch(`${baseUrl}/api/history`, {
    cache: 'no-store', signal,
  });
  if (!response.ok) throw new Error(`HISTORY_HTTP_${response.status}`);
  const value = await response.json();
  if (!value || typeof value.loaded !== 'boolean' ||
      typeof value.complete !== 'boolean' || !Array.isArray(value.issues) ||
      !value.latest || typeof value.latest !== 'object') {
    throw new Error('INVALID_HISTORY_RESPONSE');
  }
  // Saved history must never turn the GUI's live READY indicator on.
  return { ...value, source: 'saved_history', live: false };
}

export function imageUrl(relativePath, baseUrl = '') {
  return `${baseUrl}/api/image?path=${encodeURIComponent(relativePath)}`;
}

export function subscribeMonitoring(ROSLIB, ros, onUpdate) {
  const subscriptions = [
    ['/unity/system/readiness', 'unity_interfaces/msg/Readiness'],
    ['/unity/mission/state', 'unity_interfaces/msg/MissionState'],
    ['/unity/safety/state', 'unity_interfaces/msg/SafetyState'],
    ['/unity/events', 'unity_interfaces/msg/EventArray'],
    ['/unity/network/state', 'unity_interfaces/msg/NetworkState'],
    ['/unity/map3d/state', 'unity_interfaces/msg/Map3dState'],
  ].map(([name, messageType]) => {
    const topic = new ROSLIB.Topic({ ros, name, messageType });
    topic.subscribe(message => onUpdate({ topic: name, message, live: true,
                                         receivedAt: performance.now() }));
    return topic;
  });
  const disconnected = () => onUpdate({ live: false, disconnected: true });
  ros.on('close', disconnected);
  ros.on('error', disconnected);
  return () => {
    subscriptions.forEach(topic => topic.unsubscribe());
    ros.off('close', disconnected);
    ros.off('error', disconnected);
  };
}

export function startAdminHeartbeat(ROSLIB, ros, periodMs) {
  if (!Number.isFinite(periodMs) || periodMs <= 0) {
    throw new Error('EXPLICIT_HEARTBEAT_PERIOD_REQUIRED');
  }
  const topic = new ROSLIB.Topic({ ros, name: '/unity/admin/heartbeat',
    messageType: 'unity_interfaces/msg/Heartbeat' });
  const timer = setInterval(() => {
    if (!ros.isConnected) return;
    const milliseconds = Date.now();
    topic.publish(new ROSLIB.Message({ source: 'unity_admin_ui', stamp: {
      sec: Math.floor(milliseconds / 1000),
      nanosec: (milliseconds % 1000) * 1000000,
    } }));
  }, periodMs);
  return () => { clearInterval(timer); topic.unadvertise(); };
}
