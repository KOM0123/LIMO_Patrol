const camera = document.querySelector('#camera');
const cameraButton = document.querySelector('#cameraButton');
const snapshotButton = document.querySelector('#snapshotButton');
const toast = document.querySelector('#toast');
const speed = document.querySelector('#speed');
const speedValue = document.querySelector('#speedValue');
const currentSpeed = document.querySelector('#currentSpeed');
const driveStatus = document.querySelector('#driveStatus');
const emergency = document.querySelector('#emergency');
const logOverlay = document.querySelector('#logOverlay');
const logOutput = document.querySelector('#logOutput');
const saveLog = document.querySelector('#saveLog');
const clearLog = document.querySelector('#clearLog');
const toggleLog = document.querySelector('#toggleLog');
const trajectorySelect = document.querySelector('#trajectorySelect');
const missionApply = document.querySelector('#missionApply');
const missionSelectionState = document.querySelector('#missionSelectionState');
const directions = [...document.querySelectorAll('.direction')];
const isPublicDashboard = Boolean(window.PUBLIC_DASHBOARD);
let cameraEnabled = true;
let cameraRequest = null;
let cameraObjectURL = null;
let cameraLastState = null;
let emergencyOn = false;
let userRole = 'viewer';

async function loadCurrentUser(){
  if(isPublicDashboard){
    userRole='public';
    document.body.classList.add('public-mode');
    document.querySelector('#roleBadge').textContent='공개 조회 · 읽기 전용';
    driveStatus.textContent='공개 조회 화면 · 로봇 제어 제한';
    return;
  }
  try{
    const response=await fetch('/api/me',{cache:'no-store'});
    if(!response.ok)throw new Error('session unavailable');
    const account=await response.json();
    userRole=account.role;
    document.body.classList.toggle('viewer-mode',userRole!=='admin');
    document.querySelector('#roleBadge').textContent=userRole==='admin'
      ? `${account.username} · 관리자`
      : `${account.username} · 일반 사용자`;
    if(userRole!=='admin')driveStatus.textContent='일반 사용자 · 모든 로봇 제어 제한';
  }catch(error){
    location.replace('/login.html');
  }
}
loadCurrentUser();

const brandMenuButton=document.querySelector('#brandMenuButton');
const brandMenu=document.querySelector('#brandMenu');
brandMenuButton.addEventListener('click',event=>{
  event.stopPropagation();
  const open=brandMenu.classList.toggle('open');
  brandMenuButton.setAttribute('aria-expanded',String(open));
});
document.addEventListener('click',event=>{
  if(!brandMenu.contains(event.target)){brandMenu.classList.remove('open');brandMenuButton.setAttribute('aria-expanded','false');}
});

function addLog(message, level='INFO', persist=true, savedTime=''){
  const line=document.createElement('div');
  const time=savedTime||new Intl.DateTimeFormat('ko-KR',{hour:'2-digit',minute:'2-digit',second:'2-digit',hour12:false}).format(new Date());
  line.className=`log-line ${level.toLowerCase()}`;
  line.innerHTML=`<span class="log-time">${time}</span><span class="log-level">${level}</span><span class="log-message"></span>`;
  line.querySelector('.log-message').textContent=message;
  logOutput.appendChild(line);
  logOutput.scrollTop=logOutput.scrollHeight;
  if(persist&&!isPublicDashboard)fetch('/api/logs',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({message,level})}).catch(()=>{});
}

async function loadLogHistory(){
  try{
    const response=await fetch('/api/logs',{cache:'no-store'});
    if(!response.ok)return;
    const {entries=[]}=await response.json();
    const current=[...logOutput.children];
    logOutput.replaceChildren();
    entries.forEach(entry=>addLog(entry.message,entry.level,false,entry.time));
    current.forEach(line=>logOutput.appendChild(line));
    logOutput.scrollTop=logOutput.scrollHeight;
  }catch(error){}
}
if(!isPublicDashboard)loadLogHistory();

saveLog.addEventListener('click',()=>{
  const lines=[...logOutput.querySelectorAll('.log-line')].map(line=>{
    const time=line.querySelector('.log-time')?.textContent||'';
    const level=line.querySelector('.log-level')?.textContent||'';
    const message=line.querySelector('.log-message')?.textContent||'';
    return `[${time}] [${level}] ${message}`;
  });
  if(!lines.length){notify('저장할 로그 없음','시스템 로그가 쌓인 후 다시 시도해주세요.');return;}
  const now=new Date();
  const stamp=[now.getFullYear(),String(now.getMonth()+1).padStart(2,'0'),String(now.getDate()).padStart(2,'0'),String(now.getHours()).padStart(2,'0'),String(now.getMinutes()).padStart(2,'0'),String(now.getSeconds()).padStart(2,'0')].join('');
  const blob=new Blob([`${lines.join('\n')}\n`],{type:'text/plain;charset=utf-8'});
  const url=URL.createObjectURL(blob);
  const link=document.createElement('a');
  link.href=url;link.download=`wego-system-log-${stamp}.txt`;
  document.body.appendChild(link);link.click();link.remove();
  setTimeout(()=>URL.revokeObjectURL(url),0);
  notify('로그 저장 완료',`${lines.length}개 항목을 파일로 저장했습니다.`);
});
clearLog.addEventListener('click',()=>{logOutput.replaceChildren();addLog('로그를 지웠습니다.')});
toggleLog.addEventListener('click',()=>{
  const collapsed=logOverlay.classList.toggle('collapsed');
  toggleLog.textContent=collapsed?'+':'−';
  toggleLog.setAttribute('aria-expanded',String(!collapsed));
  toggleLog.setAttribute('aria-label',collapsed?'로그 창 펼치기':'로그 창 접기');
});

function alignLogWithDrivePanel(){
  const drivePanel=document.querySelector('.drive-panel');
  if(!drivePanel)return;
  const rect=drivePanel.getBoundingClientRect();
  const cameraPanel=document.querySelector('#cameraPanel');
  const topRow=document.querySelector('.top-row').getBoundingClientRect();
  const card={bottom:topRow.bottom};
  const workspaceTop=card.bottom+20;
  const workspaceHeight=Math.max(120,rect.top-card.bottom-40);
  cameraPanel.style.setProperty('--camera-left',`${rect.left}px`);
  cameraPanel.style.setProperty('--camera-width',`${rect.width}px`);
  cameraPanel.style.setProperty('--camera-top',`${workspaceTop}px`);
  cameraPanel.style.setProperty('--camera-height',`${workspaceHeight}px`);
  logOverlay.style.setProperty('--log-height',`${rect.height}px`);
  logOverlay.style.setProperty('--log-bottom',`${window.innerHeight-rect.bottom}px`);
  const pm2Panel=document.querySelector('.pm2-panel');
  const activityPanel=document.querySelector('.activity-panel');
  const mapPanel=document.querySelector('#mapPanel');
  if(mapPanel && window.innerWidth>900){
    const rightEdge=pm2Panel.getBoundingClientRect().left-20;
    const panelWidth=Math.max(0,(rightEdge-rect.left-20)/2-120);
    const mapLeft=rect.left+panelWidth+20;
    cameraPanel.style.setProperty('--camera-width',`${panelWidth}px`);
    mapPanel.style.setProperty('--map-left',`${mapLeft}px`);
    mapPanel.style.setProperty('--map-top',`${workspaceTop}px`);
    mapPanel.style.setProperty('--map-width',`${panelWidth}px`);
    mapPanel.style.setProperty('--map-height',`${workspaceHeight}px`);
    activityPanel.style.left=`${mapLeft+panelWidth+20}px`;
    activityPanel.style.width='auto';
  }
  if(window.innerWidth<=900){
    pm2Panel.style.removeProperty('bottom');
    pm2Panel.style.removeProperty('height');
    activityPanel.style.removeProperty('bottom');
    activityPanel.style.removeProperty('top');
    activityPanel.style.removeProperty('height');
    activityPanel.style.removeProperty('left');
    activityPanel.style.removeProperty('width');
    return;
  }
  logOverlay.style.setProperty('--log-left',`${rect.right+20}px`);
  pm2Panel.style.bottom=`${window.innerHeight-rect.bottom}px`;
  pm2Panel.style.height=`${rect.height}px`;
  logOverlay.style.setProperty('--log-right',`${window.innerWidth-pm2Panel.getBoundingClientRect().left+20}px`);
  activityPanel.style.removeProperty('bottom');
  activityPanel.style.top=`${workspaceTop}px`;
  activityPanel.style.height=`${workspaceHeight}px`;
}
window.addEventListener('load',alignLogWithDrivePanel);
window.addEventListener('resize',alignLogWithDrivePanel);
if('ResizeObserver' in window)new ResizeObserver(alignLogWithDrivePanel).observe(document.querySelector('.drive-panel'));

function updateClock(){document.querySelector('#clock').textContent=new Intl.DateTimeFormat('ko-KR',{hour:'2-digit',minute:'2-digit',second:'2-digit',hour12:false}).format(new Date())}
updateClock();setInterval(updateClock,1000);

function notify(title, detail){toast.querySelector('b').textContent=title;toast.querySelector('small').textContent=detail;toast.classList.add('show');clearTimeout(notify.timer);notify.timer=setTimeout(()=>toast.classList.remove('show'),2600)}

let availableTrajectories=[];
let availableWaypoints=[];
let missionCatalog=null;
function formatMissionSelection(){
  if(!trajectorySelect.value)return '경로 또는 Waypoint를 선택하세요';
  return trajectorySelect.value.startsWith('waypoint:')
    ?`Waypoint: ${trajectorySelect.value.slice('waypoint:'.length)}`
    :`Trajectory: ${trajectorySelect.value}`;
}
function updateMissionSelection(){
  const hasSelection=Boolean(trajectorySelect.value);
  missionApply.disabled=!hasSelection;
  missionSelectionState.textContent=hasSelection?`${formatMissionSelection()} · 적용 대기`:'설정 대기';
  missionSelectionState.classList.remove('applied');
  window.dispatchEvent(new CustomEvent('limo-mission-preview',{detail:{target_id:trajectorySelect.value}}));
}
function populateTrajectorySelect(names,waypoints){
  const previous=trajectorySelect.value;
  trajectorySelect.innerHTML='';
  const empty=document.createElement('option');
  empty.value='';empty.textContent=(names.length||waypoints.length)?'선택 안 함':'등록된 경로 없음';
  trajectorySelect.appendChild(empty);
  const routeGroup=document.createElement('optgroup');routeGroup.label='순찰 경로';
  for(const name of names){
    const option=document.createElement('option');
    option.value=name;option.textContent=name;
    routeGroup.appendChild(option);
  }
  if(names.length)trajectorySelect.appendChild(routeGroup);
  const waypointGroup=document.createElement('optgroup');waypointGroup.label='단일 Waypoint';
  for(const name of waypoints){const option=document.createElement('option');option.value=`waypoint:${name}`;option.textContent=name;waypointGroup.appendChild(option)}
  if(waypoints.length)trajectorySelect.appendChild(waypointGroup);
  const restore=trajectorySelect.dataset.restore;
  if(restore){delete trajectorySelect.dataset.restore;}
  const values=[...names,...waypoints.map(name=>`waypoint:${name}`)];
  trajectorySelect.value=values.includes(previous)?previous:(restore&&values.includes(restore)?restore:'');
  trajectorySelect.disabled=!values.length;
  updateMissionSelection();
}
async function refreshTrajectoryCatalog(){
  try{
    const response=await fetch('/api/mission/catalog',{signal:AbortSignal.timeout(2000)});
    if(!response.ok)throw new Error('catalog unavailable');
    const payload=await response.json();
    const names=Array.isArray(payload.trajectories)?payload.trajectories:[];
    const waypointNames=payload.waypoints&&typeof payload.waypoints==='object'?Object.keys(payload.waypoints):[];
    const changed=JSON.stringify(names)!==JSON.stringify(availableTrajectories)||JSON.stringify(waypointNames)!==JSON.stringify(availableWaypoints)||JSON.stringify(payload)!==JSON.stringify(missionCatalog);
    if(changed){
      availableTrajectories=names;
      availableWaypoints=waypointNames;
      missionCatalog=payload;
      window.LIMO_MISSION_CATALOG=payload;
      populateTrajectorySelect(names,waypointNames);
      window.dispatchEvent(new CustomEvent('limo-mission-catalog',{detail:payload}));
    }
  }catch(error){
    if(availableTrajectories.length||availableWaypoints.length){availableTrajectories=[];availableWaypoints=[];missionCatalog=null;populateTrajectorySelect([],[]);}
  }
}
try{
  const savedMission=JSON.parse(localStorage.getItem('limo-mission-selection')||'null');
  if(savedMission&&savedMission.trajectory_id)trajectorySelect.dataset.restore=savedMission.trajectory_id;
}catch(error){}
refreshTrajectoryCatalog();
setInterval(refreshTrajectoryCatalog,5000);
missionApply.disabled=!trajectorySelect.value;
trajectorySelect.addEventListener('change',updateMissionSelection);
missionApply.addEventListener('click',()=>{
  if(!trajectorySelect.value)return;
  const detail={trajectory_id:trajectorySelect.value};
  try{localStorage.setItem('limo-mission-selection',JSON.stringify(detail));}catch(error){}
  missionSelectionState.textContent=formatMissionSelection();
  missionSelectionState.classList.remove('applied');
  window.dispatchEvent(new CustomEvent('limo-mission-selection',{detail}));
});

function showPublicRestriction(feature){
  let modal=document.querySelector('#publicRestrictionModal');
  if(!modal){
    modal=document.createElement('div');
    modal.id='publicRestrictionModal';
    modal.className='public-restriction-modal';
    modal.innerHTML='<div role="dialog" aria-modal="true" aria-labelledby="publicRestrictionTitle"><span class="public-lock">🔒</span><h2 id="publicRestrictionTitle">공개 조회 전용 화면입니다</h2><p></p><button type="button">확인</button></div>';
    document.body.appendChild(modal);
    modal.querySelector('button').addEventListener('click',()=>modal.classList.remove('show'));
    modal.addEventListener('click',event=>{if(event.target===modal)modal.classList.remove('show');});
  }
  modal.querySelector('p').textContent=`${feature} 기능은 관리자 또는 승인된 사용자만 사용할 수 있습니다.`;
  modal.classList.add('show');
  modal.querySelector('button').focus();
}

if(isPublicDashboard){
  const restrictedSelector='.direction,#stopButton,#speedDown,#speedUp,#speed,#emergency,#manualToggle,#snapshotButton,#saveLog,#clearLog,#logoutButton,#trajectorySelect,#missionApply,#toggleKeepout,#keepoutAddMode,#keepoutDeleteMode,#closeKeepoutEditor,a[href="/blackbox.html"]';
  document.addEventListener('click',event=>{
    const target=event.target.closest(restrictedSelector);
    if(!target)return;
    event.preventDefault();
    event.stopImmediatePropagation();
    let feature='해당';
    if(target.matches('#snapshotButton'))feature='사진 촬영';
    else if(target.matches('a[href="/blackbox.html"]'))feature='블랙박스 열람';
    else if(target.matches('#saveLog,#clearLog'))feature='시스템 로그';
    else if(target.matches('#logoutButton'))feature='로그아웃';
    else feature='로봇 제어';
    showPublicRestriction(feature);
  },true);
  document.addEventListener('pointerdown',event=>{
    if(event.target.matches('#speed')){
      event.preventDefault();
      showPublicRestriction('로봇 속도 제어');
    }
  },true);
}

snapshotButton.addEventListener('click',async()=>{
  snapshotButton.disabled=true;
  try{
    const response=await fetch('/api/snapshot',{method:'POST'});
    const result=await response.json();
    if(!response.ok)throw new Error(result.error||'snapshot failed');
    notify('사진 기록 완료',result.filename);
    addLog(`블랙박스 사진 저장 · ${result.filename}`,'SUCCESS');
  }catch(error){
    const unavailable=error.message==='camera frame unavailable';
    notify('사진 기록 실패',unavailable?'수신 중인 카메라 영상이 없습니다.':'서버 연결을 확인해주세요.');
    addLog('블랙박스 사진 저장 실패','ERROR');
  }finally{snapshotButton.disabled=false;}
});

const fullscreenButton = document.querySelector('#fullscreenButton');
document.querySelector('#logoutButton').addEventListener('click', async () => {
  stopAll('로그아웃 중');
  try {
    const response = await fetch('/api/logout', {method: 'POST'});
    if (response.ok || response.status === 401) location.replace('/login.html');
    else notify('로그아웃 실패', '잠시 후 다시 시도해주세요.');
  } catch (error) {
    notify('로그아웃 실패', '서버 연결을 확인해주세요.');
  }
});
fullscreenButton.addEventListener('click', async () => {
  try {
    if (document.fullscreenElement) {
      await document.exitFullscreen();
    } else if (document.documentElement.requestFullscreen) {
      await document.documentElement.requestFullscreen();
    } else {
      notify('전체 화면 전환', '브라우저의 F11 키를 사용해주세요.');
    }
  } catch (error) {
    notify('전체 화면 전환 실패', '브라우저의 F11 키로 다시 시도해주세요.');
  }
});
document.addEventListener('fullscreenchange', () => {
  const active = Boolean(document.fullscreenElement);
  fullscreenButton.classList.toggle('active', active);
  fullscreenButton.setAttribute('aria-pressed', String(active));
  fullscreenButton.setAttribute('aria-label', active ? '전체 화면 종료' : '전체 화면');
  fullscreenButton.title = active ? '전체 화면 종료' : '전체 화면';
  requestAnimationFrame(alignLogWithDrivePanel);
});

function setCameraState(state, message){
  const live=state==='live';
  camera.hidden=!live;
  document.querySelector('#cameraPlaceholder').hidden=live;
  document.querySelector('#cameraPlaceholder').textContent=message;
  document.querySelector('#cameraState').textContent=live?'LIVE':cameraEnabled?'연결 대기':'일시 정지';
  document.querySelector('#cameraState').classList.toggle('live',live);
  cameraButton.classList.toggle('active',cameraEnabled);
  cameraButton.setAttribute('aria-pressed',String(cameraEnabled));
  document.querySelector('#cameraInfo').textContent=live?`${camera.naturalWidth} × ${camera.naturalHeight}`:'수신 없음';
  if(cameraLastState!==state){
    addLog(live?'로봇 전방 카메라 수신 중':message,live?'SUCCESS':'WARN');
    cameraLastState=state;
  }
}
async function updateCamera(){
  if(!cameraEnabled||document.hidden||cameraRequest)return;
  const controller=new AbortController();
  cameraRequest=controller;
  const timeout=setTimeout(()=>controller.abort(),1800);
  let nextURL=null;
  try{
    const response=await fetch('/api/camera.jpg',{cache:'no-store',signal:controller.signal});
    if(!response.ok)throw new Error('카메라 프레임 없음');
    const blob=await response.blob();
    if(controller.signal.aborted)return;
    nextURL=URL.createObjectURL(blob);
    const decoded=new Image();decoded.src=nextURL;
    await decoded.decode();
    if(!cameraEnabled||document.hidden||controller.signal.aborted)return;
    camera.src=nextURL;
    if(cameraObjectURL)URL.revokeObjectURL(cameraObjectURL);
    cameraObjectURL=nextURL;nextURL=null;
    setCameraState('live','');
    document.querySelector('#cameraInfo').textContent=`${decoded.naturalWidth} × ${decoded.naturalHeight}`;
  }catch(error){
    if(cameraEnabled&&!document.hidden)setCameraState('waiting','카메라 수신 대기 · 로봇 카메라 연결을 확인해주세요');
  }finally{
    clearTimeout(timeout);
    if(nextURL)URL.revokeObjectURL(nextURL);
    cameraRequest=null;
  }
}
cameraButton.addEventListener('click',()=>{
  cameraEnabled=!cameraEnabled;
  cameraRequest?.abort();
  setCameraState(cameraEnabled?'waiting':'paused',cameraEnabled?'로봇 카메라에 연결 중입니다…':'상단 카메라 버튼을 누르면 영상을 다시 표시합니다');
  if(cameraEnabled)updateCamera();
});
document.addEventListener('visibilitychange',()=>{
  if(document.hidden){cameraRequest?.abort();setCameraState('paused','화면 복귀 후 영상을 다시 수신합니다');}
  else if(cameraEnabled)updateCamera();
});
window.addEventListener('load',updateCamera);
setInterval(updateCamera,100);

speed.addEventListener('input',()=>{speedValue.value=Number(speed.value).toFixed(1);const ratio=(speed.value-speed.min)/(speed.max-speed.min)*100;speed.style.background=`linear-gradient(90deg,var(--mint) ${ratio}%,rgba(255,255,255,.12) ${ratio}%)`});
function setSpeedStep(delta){
  speed.value=Math.max(Number(speed.min),Math.min(Number(speed.max),Number(speed.value)+delta)).toFixed(1);
  speed.dispatchEvent(new Event('input',{bubbles:true}));
}
document.querySelector('#speedDown').addEventListener('click',()=>setSpeedStep(-0.1));
document.querySelector('#speedUp').addEventListener('click',()=>setSpeedStep(0.1));

const names={forward:'전진',backward:'후진',left:'좌회전',right:'우회전',
  'forward-left':'전진 + 좌회전','forward-right':'전진 + 우회전',
  'backward-left':'후진 + 좌회전','backward-right':'후진 + 우회전'};
// Components are forward motion and yaw (left = positive), not lateral translation.
const driveVectors={forward:[1,0],backward:[-1,0],left:[0,1],right:[0,-1],
  'forward-left':[1,1],'forward-right':[1,-1],
  'backward-left':[-1,1],'backward-right':[-1,-1]};
const keyMap={ArrowUp:'forward',w:'forward',ArrowDown:'backward',x:'backward',ArrowLeft:'left',a:'left',ArrowRight:'right',d:'right',
  e:'forward-left',q:'forward-right',c:'backward-left',z:'backward-right'};
const pressed=new Set();
const pointerInputs=new Map();
function clearDriveInputs(){
  pressed.clear();pointerInputs.clear();
  directions.forEach(button=>button.classList.remove('active'));
}
function publishInputs(){
  if(emergencyOn||userRole!=='admin')return;
  const inputs=[...pressed].map(key=>keyMap[key]).concat([...pointerInputs.values()]);
  let forward=0, turn=0;
  for(const direction of new Set(inputs)){
    forward+=driveVectors[direction][0];turn+=driveVectors[direction][1];
  }
  forward=Math.sign(forward);turn=Math.sign(turn);
  const direction=Object.keys(driveVectors).find(key=>driveVectors[key][0]===forward&&driveVectors[key][1]===turn)||'stop';
  const active=direction!=='stop';
  const velocity=active?Number(speed.value):0;
  directions.forEach(button=>button.classList.toggle('active',button.dataset.direction===direction));
  driveStatus.textContent=active?names[direction]:'수동 제어 대기 중';
  window.dispatchEvent(new CustomEvent('limo-command',{detail:{direction,active,speed:velocity,topic:'/cmd_vel'}}));
}
directions.forEach(button=>{
  button.addEventListener('pointerdown',e=>{
    if(e.button!==0||emergencyOn)return;
    e.preventDefault();button.setPointerCapture(e.pointerId);
    pointerInputs.set(e.pointerId,button.dataset.direction);publishInputs();
  });
  ['pointerup','pointercancel','lostpointercapture'].forEach(event=>button.addEventListener(event,e=>{
    if(pointerInputs.delete(e.pointerId))publishInputs();
  }));
});
addEventListener('keydown',e=>{
  const key=e.key.length===1?e.key.toLowerCase():e.key;
  if(['INPUT','TEXTAREA','SELECT','BUTTON'].includes(document.activeElement.tagName)||document.activeElement.isContentEditable)return;
  if(key==='s'){
    if(userRole!=='admin')return;
    e.preventDefault();
    if(!e.repeat){stopAll();notify('로봇 정지','S 키로 속도 명령을 0으로 설정했습니다.');}
    return;
  }
  if(userRole!=='admin'||!keyMap[key]||emergencyOn||e.repeat||pressed.has(key))return;
  e.preventDefault();pressed.add(key);publishInputs();
});
addEventListener('keyup',e=>{
  const key=e.key.length===1?e.key.toLowerCase():e.key;
  if(pressed.delete(key)){e.preventDefault();publishInputs();}
});
speed.addEventListener('input',()=>{if(pressed.size||pointerInputs.size)publishInputs();});
function stopAll(message='정지 명령 전송'){
  clearDriveInputs();
  if(userRole!=='admin'){
    driveStatus.textContent='일반 사용자 · 모든 로봇 제어 제한';
    return;
  }
  driveStatus.textContent=message;
  window.dispatchEvent(new CustomEvent('limo-command',{detail:{direction:'stop',active:false,speed:0,topic:'/cmd_vel'}}));
}
document.querySelector('#stopButton').addEventListener('click',()=>{stopAll();window.dispatchEvent(new Event('limo-mission-cancel'));notify('로봇 정지','수동 및 자율주행 명령을 정지했습니다.')});
emergency.addEventListener('click',()=>{if(userRole!=='admin'){notify('권한 없음','일반 사용자는 비상 정지를 사용할 수 없습니다.');return;}emergencyOn=!emergencyOn;emergency.classList.toggle('engaged',emergencyOn);stopAll(emergencyOn?'비상 정지 활성화':'수동 제어 대기 중');if(emergencyOn)window.dispatchEvent(new Event('limo-mission-cancel'));emergency.querySelector('b').textContent=emergencyOn?'비상 정지 해제':'비상 정지';notify(emergencyOn?'비상 정지 활성화':'비상 정지 해제',emergencyOn?'모든 주행 명령이 차단됩니다.':'수동 제어를 다시 사용할 수 있습니다.');addLog(emergencyOn?'비상 정지가 활성화되었습니다.':'비상 정지가 해제되었습니다.',emergencyOn?'ERROR':'SUCCESS')});

addLog('Mission Control 로그 콘솔 준비 완료','SUCCESS');
addLog('ROS2 Bridge 연결을 기다리는 중...');
