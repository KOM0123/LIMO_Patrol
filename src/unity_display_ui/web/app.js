const logOutput = document.querySelector('#logOutput');
const toast = document.querySelector('#toast');
const robotState = document.querySelector('#robotState');
const headerState = document.querySelector('#headerState');
const fullscreenButton = document.querySelector('#fullscreenButton');
let lastConnectionSummary = '';
const MAX_VISIBLE_LOGS = 10;

function updateClock(){
  document.querySelector('#clock').textContent=new Intl.DateTimeFormat('ko-KR',{hour:'2-digit',minute:'2-digit',hour12:false}).format(new Date());
}

function addLog(message,level='INFO',persist=true,savedTime=''){
  const line=document.createElement('div');
  const time=savedTime?savedTime.slice(-8):new Intl.DateTimeFormat('ko-KR',{hour:'2-digit',minute:'2-digit',second:'2-digit',hour12:false}).format(new Date());
  line.className=`log-line ${level.toLowerCase()}`;
  line.innerHTML=`<span class="log-time">${time}</span><span class="log-level">${level}</span><span></span>`;
  line.lastElementChild.textContent=message;
  logOutput.prepend(line);
  while(logOutput.children.length>MAX_VISIBLE_LOGS)logOutput.lastElementChild.remove();
  if(persist)fetch('/api/logs',{
    method:'POST',
    headers:{'Content-Type':'application/json'},
    body:JSON.stringify({message,level})
  }).catch(()=>{});
}

async function loadLogHistory(){
  try{
    const response=await fetch('/api/logs',{cache:'no-store'});
    if(!response.ok)return;
    const {entries=[]}=await response.json();
    logOutput.replaceChildren();
    entries.forEach(entry=>addLog(entry.message,entry.level,false,entry.time));
  }catch(error){}
}

function notify(message){
  toast.querySelector('span').textContent=message;
  toast.classList.add('show');
  clearTimeout(notify.timer);
  notify.timer=setTimeout(()=>toast.classList.remove('show'),1800);
}

fullscreenButton.addEventListener('click',async()=>{
  try{
    if(document.fullscreenElement)await document.exitFullscreen();
    else await document.documentElement.requestFullscreen();
  }catch(error){
    notify('전체화면 전환에 실패했습니다. F11 키를 사용해주세요.');
    addLog('전체화면 전환 실패','WARN');
  }
});
document.addEventListener('fullscreenchange',()=>{
  const active=Boolean(document.fullscreenElement);
  fullscreenButton.setAttribute('aria-pressed',String(active));
  fullscreenButton.querySelector('.fullscreen-copy b').textContent=active?'EXIT':'FULL';
  fullscreenButton.title=active?'전체 화면 종료':'전체 화면';
  fullscreenButton.setAttribute('aria-label',active?'전체 화면 종료':'전체 화면');
});

document.querySelectorAll('[data-action]').forEach(button=>button.addEventListener('click',async()=>{
  const action=button.dataset.action;
  if(action==='센서 재시작'){
    try{
      const response=await fetch('/api/sensors/restart',{method:'POST',headers:{'Content-Type':'application/json'},body:'{}'});
      const result=await response.json();
      if(result.log)addLog(result.log.message,result.log.level,false,result.log.time);
      if(!response.ok)throw new Error();
      emergency.classList.remove('engaged');
      robotState.textContent='일시 정지';headerState.textContent='ROBOT PAUSED';
      notify('센서가 재시작되었습니다. 주행은 계속 정지 상태입니다.');
    }catch(error){notify('센서 재시작에 실패했습니다.');return;}
    return;
  }
  if(action==='일시 정지'||action==='재개'){
    try{
      const response=await fetch('/api/pause',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({paused:action==='일시 정지'})});
      if(!response.ok)throw new Error(String(response.status));
    }catch(error){
      const emergencyBlocked=action==='재개'&&error.message==='409';
      notify(emergencyBlocked?'센서를 재시작한 뒤 주행을 재개해주세요.':`${action} 명령 전송에 실패했습니다.`);
      addLog(emergencyBlocked?'긴급 정지 중 재개 차단':`${action} 명령 실패`,'ERROR');
      return;
    }
  }
  document.querySelectorAll('[data-action]').forEach(item=>item.classList.remove('pressed'));
  button.classList.add('pressed');
  if(action==='출발'||action==='재개'){robotState.textContent='이동 중';headerState.textContent='ROBOT MOVING';}
  if(action==='일시 정지'){robotState.textContent='일시 정지';headerState.textContent='ROBOT PAUSED';}
  addLog(`${action} 요청`);
  notify(`${action} 명령을 확인했습니다.`);
}));

const emergency=document.querySelector('#emergency');
emergency.addEventListener('click',async()=>{
  emergency.disabled=true;
  let serverLogged=false;
  try{
    const response=await fetch('/api/emergency',{method:'POST',headers:{'Content-Type':'application/json'},body:'{}'});
    const result=await response.json();
    if(result.log){addLog(result.log.message,result.log.level,false,result.log.time);serverLogged=true;}
    if(!response.ok)throw new Error();
    if(result.released){
      emergency.classList.remove('engaged');
      robotState.textContent='일시 정지';headerState.textContent='ROBOT PAUSED';
      notify(result.sensors_restored
        ?'긴급 정지가 해제되었습니다. 주행은 일시 정지 상태입니다.'
        :'긴급 정지는 해제됐지만 일부 센서 복구에 실패했습니다.');
    }else{
      emergency.classList.add('engaged');
      robotState.textContent='긴급 정지';headerState.textContent='EMERGENCY STOP';
      document.querySelector('#cameraToggle').classList.remove('active');
      document.querySelector('#cameraState').textContent='OFF';
      setStatus('mapState','정지',false);
      setStatus('lidarState','정지',false);
      setStatus('detectState','정지',false);
      const complete=result.camera_stopped&&result.lidar_stopped;
      notify(complete?'긴급 정지: 주행·카메라·LiDAR 정지':'긴급 정지: 주행 정지, 일부 센서 정지 실패');
    }
  }catch(error){
    notify('긴급 정지 상태 변경에 실패했습니다.');
    if(!serverLogged)addLog('긴급 정지 상태 변경 실패','ERROR');
  }finally{
    emergency.disabled=false;
  }
});

document.querySelector('#cameraToggle').addEventListener('click',async event=>{
  const button=event.currentTarget;
  const active=!button.classList.contains('active');
  try{
    const response=await fetch('/api/camera',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({enabled:active})});
    if(!response.ok)throw new Error();
  }catch(error){notify('카메라 제어 서비스에 연결할 수 없습니다.');addLog('카메라 제어 실패','ERROR');return;}
  button.classList.toggle('active',active);
  button.setAttribute('aria-pressed',String(active));
  document.querySelector('#cameraState').textContent=active?'ON':'OFF';
  addLog(`카메라 ${active?'ON':'OFF'}`);
});

document.querySelector('#clearLog').addEventListener('click',()=>logOutput.replaceChildren());

function setStatus(id,value,connected){
  const element=document.querySelector(`#${id}`);
  element.textContent=value;
  element.classList.toggle('good',connected);
  const dot=element.closest('.status-card')?.querySelector('.status-dot');
  dot?.classList.toggle('ok',connected);
}

function estimateBattery(voltage){
  if(!Number.isFinite(voltage))return null;
  return Math.round(Math.max(0,Math.min(100,(voltage-10.5)/(12.6-10.5)*100))/5)*5;
}

function updateObjectDetections(status){
  const detections=status.object_detections||{};
  const connected=Boolean(detections.connected);
  const items={
    liquidDetection:'liquid',
    boxDetection:'box',
    palletDetection:'pallet',
    nutDetection:'nut',
    boltDetection:'bolt'
  };
  Object.entries(items).forEach(([id,key])=>{
    const element=document.querySelector(`#${id}`);
    const sourceConnected=key==='liquid'
      ?Boolean(detections.liquid_connected)
      :connected;
    const detected=sourceConnected&&Boolean(detections[key]);
    element.textContent=sourceConnected?(detected?'감지':'없음'):'미연결';
    element.classList.toggle('detected',detected);
    element.classList.toggle('good',sourceConnected&&!detected);
  });
  const anyDetected=['liquid','box','pallet','nut','bolt']
    .some(key=>Boolean(detections[key]));
  setStatus('detectState',anyDetected?'ON':'OFF',anyDetected);
}

async function updateRobotStatus(){
  try{
    const response=await fetch('/api/status',{cache:'no-store',signal:AbortSignal.timeout(1000)});
    if(!response.ok)throw new Error();
    const status=await response.json();
    updateObjectDetections(status);
    emergency.classList.toggle('engaged',Boolean(status.emergency_active));
    const speed=Number.isFinite(status.speed_mps)?status.speed_mps:null;
    document.querySelector('#robotSpeed').innerHTML=speed===null?'--':`${speed.toFixed(2)} <small>m/s</small>`;
    document.querySelector('#robotNetwork').textContent=status.network?.reachable?'연결됨':'끊김';
    document.querySelector('#robotNetwork').classList.toggle('good',Boolean(status.network?.reachable));
    const obstacle=document.querySelector('#frontObstacle');
    obstacle.textContent=status.lidar_connected?(status.front_obstacle?`감지 ${status.front_distance_m.toFixed(1)}m`:'없음'):'--';
    obstacle.classList.toggle('good',status.lidar_connected&&!status.front_obstacle);
    setStatus('mapState',status.map_connected?'정상':'미연결',status.map_connected);
    setStatus('lidarState',status.lidar_connected?'연결됨':'미연결',status.lidar_connected);
    const cameraConnected=Boolean(status.camera_connected);
    document.querySelector('#cameraState').textContent=cameraConnected?'ON':'OFF';
    document.querySelector('#cameraToggle').classList.toggle('active',cameraConnected);
    const percent=estimateBattery(status.battery_voltage);
    document.querySelector('.battery b').textContent=percent===null?'--':`${percent}%`;
    document.querySelector('.battery span i').style.width=percent===null?'0%':`${percent}%`;
    if(status.emergency_active){
      robotState.textContent='긴급 정지';
      headerState.textContent='EMERGENCY STOP';
    }else{
      const moving=speed!==null&&speed>0.01;
      robotState.textContent=status.paused?'일시 정지':moving?'이동 중':'대기 중';
      headerState.textContent=status.paused?'ROBOT PAUSED':moving?'ROBOT MOVING':'ROBOT READY';
    }
    const summary=[status.network?.reachable,status.lidar_connected,status.camera_connected,status.detection_connected].map(Boolean).join(',');
    if(lastConnectionSummary&&summary!==lastConnectionSummary)addLog('로봇 센서 연결 상태가 변경되었습니다.','WARN');
    lastConnectionSummary=summary;
  }catch(error){
    document.querySelector('#robotNetwork').textContent='끊김';
    document.querySelector('#robotNetwork').classList.remove('good');
    headerState.textContent='SERVER OFFLINE';
  }
}

updateClock();setInterval(updateClock,1000);
loadLogHistory().finally(()=>addLog('후면 제어 패널 준비 완료','SUCCESS'));
updateRobotStatus();setInterval(updateRobotStatus,1500);
