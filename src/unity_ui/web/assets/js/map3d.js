(() => {
  const canvas = document.querySelector('#mapCanvas');
  if (!canvas) return;
  const viewport = document.querySelector('#mapViewport');
  const placeholder = document.querySelector('#mapPlaceholder');
  const mapState = document.querySelector('#mapState');
  const pointCount = document.querySelector('#mapPointCount');
  const robotState = document.querySelector('#mapRobotState');
  const calibrateButton = document.querySelector('#calibrateRobot');
  const keepoutButton = document.querySelector('#toggleKeepout');
  const keepoutEditor = document.querySelector('#keepoutEditor');
  const keepoutAddButton = document.querySelector('#keepoutAddMode');
  const keepoutDeleteButton = document.querySelector('#keepoutDeleteMode');
  const closeKeepoutButton = document.querySelector('#closeKeepoutEditor');
  const keepoutGuide = document.querySelector('#keepoutGuide');
  const keepoutCountLabel = document.querySelector('#keepoutCount');
  const keepoutRadiusValue = document.querySelector('#keepoutRadiusValue');
  const keepoutRadiusDown = document.querySelector('#keepoutRadiusDown');
  const keepoutRadiusUp = document.querySelector('#keepoutRadiusUp');
  const KEEPOUT_RADIUS_MIN=0.2,KEEPOUT_RADIUS_MAX=2.0;
  let keepoutRadius=0.5;
  function renderKeepoutRadius(){if(keepoutRadiusValue)keepoutRadiusValue.textContent=keepoutRadius.toFixed(1)}
  keepoutRadiusDown?.addEventListener('click',()=>{keepoutRadius=Math.max(KEEPOUT_RADIUS_MIN,Math.round((keepoutRadius-0.1)*10)/10);renderKeepoutRadius()});
  keepoutRadiusUp?.addEventListener('click',()=>{keepoutRadius=Math.min(KEEPOUT_RADIUS_MAX,Math.round((keepoutRadius+0.1)*10)/10);renderKeepoutRadius()});
  renderKeepoutRadius();
  const miniMapTitle = document.querySelector('#miniMapTitle');
  const calibrationPanel = document.querySelector('#mapCalibration');
  const calibrationGuide = document.querySelector('#calibrationGuide');
  const headingInput = document.querySelector('#headingInput');
  const headingValue = document.querySelector('#headingValue');
  const clearCalibrationButton = document.querySelector('#clearCalibration');
  const cancelCalibrationButton = document.querySelector('#cancelCalibration');
  const applyCalibrationButton = document.querySelector('#applyCalibration');
  const miniMap = document.querySelector('#miniMap');
  const miniCanvas = document.querySelector('#miniMapCanvas');
  const miniContext = miniCanvas?.getContext('2d');
  const miniMapHint = document.querySelector('#miniMapHint');
  const gl = canvas.getContext('webgl', {antialias: true, alpha: false});
  if (!gl) {
    placeholder.querySelector('b').textContent = 'WebGL을 사용할 수 없습니다';
    placeholder.querySelector('p').textContent = '브라우저의 하드웨어 가속 설정을 확인해 주세요.';
    mapState.textContent = 'WebGL 오류';
    return;
  }

  const vertexSource = `
    attribute vec3 position;
    attribute vec4 color;
    uniform mat4 projection;
    uniform mat4 view;
    uniform float pointSize;
    varying vec4 pointColor;
    void main(){gl_Position=projection*view*vec4(position,1.0);gl_PointSize=pointSize;pointColor=color;}
  `;
  const fragmentSource = `
    precision mediump float;
    varying vec4 pointColor;
    uniform bool roundPoint;
    void main(){if(roundPoint&&distance(gl_PointCoord,vec2(.5))>.5)discard;gl_FragColor=pointColor;}
  `;
  function shader(type, source) {
    const item = gl.createShader(type); gl.shaderSource(item, source); gl.compileShader(item);
    if (!gl.getShaderParameter(item, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(item));
    return item;
  }
  const program = gl.createProgram();
  gl.attachShader(program, shader(gl.VERTEX_SHADER, vertexSource));
  gl.attachShader(program, shader(gl.FRAGMENT_SHADER, fragmentSource));
  gl.linkProgram(program);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program));
  const locations = {
    position: gl.getAttribLocation(program, 'position'), color: gl.getAttribLocation(program, 'color'),
    projection: gl.getUniformLocation(program, 'projection'), view: gl.getUniformLocation(program, 'view'),
    pointSize: gl.getUniformLocation(program, 'pointSize'), roundPoint: gl.getUniformLocation(program, 'roundPoint')
  };
  gl.useProgram(program); gl.enable(gl.DEPTH_TEST);gl.enable(gl.BLEND);gl.blendFunc(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA);gl.clearColor(.018, .052, .057, 1);

  let mapBuffer = null, mapCount = 0, robotVisible = false;
  const scanBuffer = gl.createBuffer(), dynamicObstacleBuffer = gl.createBuffer(), keepoutBuffer = gl.createBuffer();
  const waypointBuffer = gl.createBuffer(), routeBuffer = gl.createBuffer();
  let scanCount = 0, dynamicObstacleCount = 0, keepoutCount = 0, keepoutFillCount = 0;
  let waypointCount = 0, routeCount = 0, missionCatalog = null, selectedMissionTarget = '';
  let currentPose = null;
  let localizationPending = false, calibrationPoint = null, calibrationMode = false, cameraBasis = null;
  let mapData = null, mapBounds = null, miniBackground = null, miniZoom = 1;
  let miniPan = {x:0,y:0}, miniDrag = null;
  let liveMapVersion = null, latestScanPoints = [], dynamicObstaclePoints = [];
  let keepoutZones = [], keepoutSignature = '', keepoutEditing = false;
  let keepoutMode = 'add', keepoutHoverPoint = null, keepoutBusy = false;
  let keepoutFilterConnected = false;
  let liveMapReady = false;
  const miniMapImage = new Image();
  let miniBounds = {minX:-13.7796,maxX:-13.7796+516*.05,minY:-22.9705,maxY:-22.9705+746*.05};
  const robotBuffer = gl.createBuffer();
  if(calibrateButton){calibrateButton.disabled=true;calibrateButton.title='ROS /map 수신 후 사용할 수 있습니다'}
  const camera = {target: [-.88, -4.32, .5], distance: 48, azimuth: -1.55, elevation: .88};
  let initialCamera = JSON.stringify(camera);
  function perspective(fov, aspect, near, far) {
    const f=1/Math.tan(fov/2),nf=1/(near-far);
    return new Float32Array([f/aspect,0,0,0,0,f,0,0,0,0,(far+near)*nf,-1,0,0,2*far*near*nf,0]);
  }
  function lookAt(eye, center, up) {
    let zx=eye[0]-center[0],zy=eye[1]-center[1],zz=eye[2]-center[2];
    let n=1/Math.hypot(zx,zy,zz);zx*=n;zy*=n;zz*=n;
    let xx=up[1]*zz-up[2]*zy,xy=up[2]*zx-up[0]*zz,xz=up[0]*zy-up[1]*zx;
    n=1/Math.hypot(xx,xy,xz);xx*=n;xy*=n;xz*=n;
    const yx=zy*xz-zz*xy,yy=zz*xx-zx*xz,yz=zx*xy-zy*xx;
    return new Float32Array([xx,yx,zx,0,xy,yy,zy,0,xz,yz,zz,0,
      -(xx*eye[0]+xy*eye[1]+xz*eye[2]),-(yx*eye[0]+yy*eye[1]+yz*eye[2]),-(zx*eye[0]+zy*eye[1]+zz*eye[2]),1]);
  }
  function normalize(v) {
    const n=Math.hypot(v[0],v[1],v[2])||1;return [v[0]/n,v[1]/n,v[2]/n];
  }
  function cross(a,b) {
    return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
  }
  function bind(buffer) {
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    gl.vertexAttribPointer(locations.position,3,gl.FLOAT,false,16,0);gl.enableVertexAttribArray(locations.position);
    gl.vertexAttribPointer(locations.color,4,gl.UNSIGNED_BYTE,true,16,12);gl.enableVertexAttribArray(locations.color);
  }
  function resize() {
    const dpr=Math.min(devicePixelRatio||1,2),width=Math.max(1,Math.round(canvas.clientWidth*dpr)),height=Math.max(1,Math.round(canvas.clientHeight*dpr));
    if(canvas.width!==width||canvas.height!==height){canvas.width=width;canvas.height=height;gl.viewport(0,0,width,height)}
  }
  function render() {
    resize(); gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
    const cos=Math.cos(camera.elevation),eye=[camera.target[0]+camera.distance*cos*Math.cos(camera.azimuth),camera.target[1]+camera.distance*cos*Math.sin(camera.azimuth),camera.target[2]+camera.distance*Math.sin(camera.elevation)];
    const forward=normalize([camera.target[0]-eye[0],camera.target[1]-eye[1],camera.target[2]-eye[2]]),right=normalize(cross(forward,[0,0,1])),up=normalize(cross(right,forward));
    cameraBasis={eye,forward,right,up};
    gl.uniformMatrix4fv(locations.projection,false,perspective(.82,canvas.width/canvas.height,.05,500));
    gl.uniformMatrix4fv(locations.view,false,lookAt(eye,camera.target,[0,0,1]));
    if(mapBuffer){bind(mapBuffer);gl.uniform1f(locations.pointSize,Math.max(1,(devicePixelRatio||1)));gl.uniform1i(locations.roundPoint,0);gl.drawArrays(gl.POINTS,0,mapCount)}
    if(routeCount){bind(routeBuffer);gl.uniform1f(locations.pointSize,2);gl.uniform1i(locations.roundPoint,0);gl.lineWidth(2);gl.drawArrays(gl.LINES,0,routeCount)}
    if(waypointCount){bind(waypointBuffer);gl.uniform1f(locations.pointSize,9*(devicePixelRatio||1));gl.uniform1i(locations.roundPoint,1);gl.drawArrays(gl.POINTS,0,waypointCount)}
    if(scanCount){bind(scanBuffer);gl.uniform1f(locations.pointSize,4*(devicePixelRatio||1));gl.uniform1i(locations.roundPoint,1);gl.drawArrays(gl.POINTS,0,scanCount)}
    if(dynamicObstacleCount){bind(dynamicObstacleBuffer);gl.uniform1f(locations.pointSize,8*(devicePixelRatio||1));gl.uniform1i(locations.roundPoint,1);gl.drawArrays(gl.POINTS,0,dynamicObstacleCount)}
    if(keepoutCount){bind(keepoutBuffer);gl.uniform1i(locations.roundPoint,0);gl.drawArrays(gl.TRIANGLES,0,keepoutFillCount);gl.lineWidth(3);gl.drawArrays(gl.LINES,keepoutFillCount,keepoutCount-keepoutFillCount)}
    if(robotVisible){bind(robotBuffer);gl.uniform1f(locations.pointSize,14*(devicePixelRatio||1));gl.uniform1i(locations.roundPoint,1);gl.drawArrays(gl.POINTS,0,1);gl.uniform1i(locations.roundPoint,0);gl.drawArrays(gl.LINES,1,2)}
    requestAnimationFrame(render);
  }
  function setRobot(x,y,yaw){
    const z=0,length=1.2,endX=x+Math.cos(yaw)*length,endY=y+Math.sin(yaw)*length;
    const bytes=new ArrayBuffer(48),view=new DataView(bytes);
    [[x,y,z,114,244,204],[x,y,z+.04,255,180,92],[endX,endY,z+.04,255,180,92]].forEach((v,i)=>{const o=i*16;view.setFloat32(o,v[0],true);view.setFloat32(o+4,v[1],true);view.setFloat32(o+8,v[2],true);view.setUint8(o+12,v[3]);view.setUint8(o+13,v[4]);view.setUint8(o+14,v[5]);view.setUint8(o+15,255)});
    gl.bindBuffer(gl.ARRAY_BUFFER,robotBuffer);gl.bufferData(gl.ARRAY_BUFFER,new Uint8Array(bytes),gl.DYNAMIC_DRAW);robotVisible=true;
    robotState.textContent=`로봇 x ${x.toFixed(2)} · y ${y.toFixed(2)} m`;
  }
  function updatePointLayer(buffer, points, z, color){
    const valid=points.filter(point=>Array.isArray(point)&&Number.isFinite(point[0])&&Number.isFinite(point[1]));
    const bytes=new ArrayBuffer(valid.length*16),view=new DataView(bytes);
    valid.forEach((point,index)=>{const offset=index*16;view.setFloat32(offset,point[0],true);view.setFloat32(offset+4,point[1],true);view.setFloat32(offset+8,z,true);view.setUint8(offset+12,color[0]);view.setUint8(offset+13,color[1]);view.setUint8(offset+14,color[2]);view.setUint8(offset+15,color[3])});
    gl.bindBuffer(gl.ARRAY_BUFFER,buffer);gl.bufferData(gl.ARRAY_BUFFER,new Uint8Array(bytes),gl.DYNAMIC_DRAW);
    return valid.length;
  }
  function uploadVertices(buffer,vertices){
    const bytes=new ArrayBuffer(vertices.length*16),view=new DataView(bytes);
    vertices.forEach((v,index)=>{const offset=index*16;view.setFloat32(offset,v[0],true);view.setFloat32(offset+4,v[1],true);view.setFloat32(offset+8,v[2],true);view.setUint8(offset+12,v[3]);view.setUint8(offset+13,v[4]);view.setUint8(offset+14,v[5]);view.setUint8(offset+15,v[6])});
    gl.bindBuffer(gl.ARRAY_BUFFER,buffer);gl.bufferData(gl.ARRAY_BUFFER,new Uint8Array(bytes),gl.DYNAMIC_DRAW);
  }
  function routeColor(name,alpha=220){
    const colors={
      '전체순찰':[255,180,92],
      '강의실순찰':[114,244,204],
      '복도순찰':[126,171,255],
      '로비순찰':[211,153,255],
    };
    return [...(colors[name]||colors['전체순찰']),alpha];
  }
  function selectedWaypointId(){return selectedMissionTarget.startsWith('waypoint:')?selectedMissionTarget.slice('waypoint:'.length):''}
  function displayedRoutes(){
    const routes=missionCatalog?.routes||{};
    if(selectedMissionTarget&&routes[selectedMissionTarget])return [[selectedMissionTarget,routes[selectedMissionTarget]]];
    return Object.entries(routes);
  }
  function updateMissionLayers(){
    const waypoints=missionCatalog?.waypoints||{},selectedWaypoint=selectedWaypointId(),routeVertices=[];
    for(const [name,ids] of displayedRoutes()){
      const color=routeColor(name,selectedMissionTarget?255:180),z=selectedMissionTarget ? .06 : .045;
      for(let index=1;index<ids.length;index++){const a=waypoints[ids[index-1]],b=waypoints[ids[index]];if(!a||!b)continue;routeVertices.push([a.x,a.y,z,...color],[b.x,b.y,z,...color])}
    }
    const waypointVertices=[];
    for(const [id,point] of Object.entries(waypoints)){if(!Number.isFinite(point?.x)||!Number.isFinite(point?.y))continue;const selected=id===selectedWaypoint||(selectedMissionTarget&&missionCatalog?.routes?.[selectedMissionTarget]?.includes(id));const color=selected?[255,180,92,255]:[114,244,204,210];waypointVertices.push([point.x,point.y,.10,...color])}
    uploadVertices(routeBuffer,routeVertices);routeCount=routeVertices.length;
    uploadVertices(waypointBuffer,waypointVertices);waypointCount=waypointVertices.length;
  }
  function zoneSizeM(zone){return (Number(zone.radius_m)*2)||Number(zone.size_m)||.4}
  function updateKeepoutLayer(zones){
    const valid=Array.isArray(zones)?zones.filter(zone=>Number.isFinite(zone?.center_x)&&Number.isFinite(zone?.center_y)):[];
    const signature=JSON.stringify(valid.map(zone=>[zone.id,zone.center_x,zone.center_y,zoneSizeM(zone)]));if(signature===keepoutSignature)return;keepoutSignature=signature;
    const fills=[],lines=[],z=.075;
    for(const zone of valid){const half=zoneSizeM(zone)/2,x=zone.center_x,y=zone.center_y,a=[x-half,y-half,z],b=[x+half,y-half,z],c=[x+half,y+half,z],d=[x-half,y+half,z];fills.push([...a,255,196,48,150],[...b,255,196,48,150],[...c,255,196,48,150],[...a,255,196,48,150],[...c,255,196,48,150],[...d,255,196,48,150]);lines.push([...a,255,63,82,255],[...b,255,63,82,255],[...b,255,63,82,255],[...c,255,63,82,255],[...c,255,63,82,255],[...d,255,63,82,255],[...d,255,63,82,255],[...a,255,63,82,255])}
    const vertices=[...fills,...lines],bytes=new ArrayBuffer(vertices.length*16),view=new DataView(bytes);vertices.forEach((v,i)=>{const o=i*16;view.setFloat32(o,v[0],true);view.setFloat32(o+4,v[1],true);view.setFloat32(o+8,v[2],true);view.setUint8(o+12,v[3]);view.setUint8(o+13,v[4]);view.setUint8(o+14,v[5]);view.setUint8(o+15,v[6])});gl.bindBuffer(gl.ARRAY_BUFFER,keepoutBuffer);gl.bufferData(gl.ARRAY_BUFFER,new Uint8Array(bytes),gl.DYNAMIC_DRAW);keepoutFillCount=fills.length;keepoutCount=vertices.length
  }
  function showCurrentRobot(){if(currentPose)setRobot(currentPose.x,currentPose.y,currentPose.yaw)}
  function headingRadians(){return Number(headingInput?.value||0)*Math.PI/180}
  function updateHeading(){if(headingValue)headingValue.textContent=`${Number(headingInput?.value||0)}°`;if(calibrationMode&&calibrationPoint)setRobot(calibrationPoint.x,calibrationPoint.y,headingRadians())}
  function setCalibrationMode(enabled){
    calibrationMode=enabled;calibrationPoint=null;
    viewport?.classList.toggle('calibrating',enabled);
    miniMap?.classList.toggle('localizing',enabled);
    if(enabled)miniMap?.classList.remove('collapsed');
    miniMap?.setAttribute('aria-expanded',String(enabled));
    if(calibrationPanel)calibrationPanel.hidden=!enabled;
    if(enabled&&currentPose&&headingInput){headingInput.value=String(Math.round(((currentPose.yaw*180/Math.PI+180)%360+360)%360-180));updateHeading()}
    if(calibrationGuide)calibrationGuide.textContent='2D 지도에서 로봇의 현재 위치를 클릭하세요.';
    if(miniMapHint)miniMapHint.textContent=enabled?'클릭: 위치 선택 · 드래그: 지도 이동':'드래그 이동 · 휠 확대·축소';
    if(applyCalibrationButton)applyCalibrationButton.disabled=true;
    if(!enabled)showCurrentRobot();
    requestAnimationFrame(buildMiniBackground);
  }
  function pickGroundPoint(event){
    if(!cameraBasis)return null;const rect=canvas.getBoundingClientRect(),nx=((event.clientX-rect.left)/rect.width)*2-1,ny=1-((event.clientY-rect.top)/rect.height)*2,aspect=rect.width/Math.max(1,rect.height),scale=Math.tan(.82/2),{eye,forward,right,up}=cameraBasis;
    const direction=normalize([forward[0]+right[0]*nx*aspect*scale+up[0]*ny*scale,forward[1]+right[1]*nx*aspect*scale+up[1]*ny*scale,forward[2]+right[2]*nx*aspect*scale+up[2]*ny*scale]);
    if(Math.abs(direction[2])<1e-6)return null;const t=-eye[2]/direction[2];return t>0?{x:eye[0]+direction[0]*t,y:eye[1]+direction[1]*t}:null;
  }
  function miniTransform(){
    if(!miniCanvas)return null;const padding=14,w=miniCanvas.width,h=miniCanvas.height,cx=(miniBounds.minX+miniBounds.maxX)/2+miniPan.x,cy=(miniBounds.minY+miniBounds.maxY)/2+miniPan.y,rangeX=(miniBounds.maxX-miniBounds.minX)/miniZoom,rangeY=(miniBounds.maxY-miniBounds.minY)/miniZoom,scale=Math.min((w-padding*2)/rangeX,(h-padding*2)/rangeY);
    return{scale,toScreen:(x,y)=>[w/2+(x-cx)*scale,h/2-(y-cy)*scale],toMap:(x,y)=>({x:cx+(x-w/2)/scale,y:cy-(y-h/2)/scale})};
  }
  function clampMiniPan(){const maxX=(miniBounds.maxX-miniBounds.minX)*(1-1/miniZoom)/2,maxY=(miniBounds.maxY-miniBounds.minY)*(1-1/miniZoom)/2;miniPan.x=Math.max(-maxX,Math.min(maxX,miniPan.x));miniPan.y=Math.max(-maxY,Math.min(maxY,miniPan.y))}
  function setMiniZoom(value){miniZoom=Math.max(1,Math.min(5,value));clampMiniPan();buildMiniBackground()}
  function buildMiniBackground(){
    if(!miniContext||!miniMapImage.complete||!miniMapImage.naturalWidth)return;const dpr=Math.min(devicePixelRatio||1,2),rect=miniCanvas.getBoundingClientRect();miniCanvas.width=Math.max(1,Math.round(rect.width*dpr));miniCanvas.height=Math.max(1,Math.round(rect.height*dpr));miniBackground=document.createElement('canvas');miniBackground.width=miniCanvas.width;miniBackground.height=miniCanvas.height;const ctx=miniBackground.getContext('2d'),transform=miniTransform(),topLeft=transform.toScreen(miniBounds.minX,miniBounds.maxY),bottomRight=transform.toScreen(miniBounds.maxX,miniBounds.minY);ctx.fillStyle='#061518';ctx.fillRect(0,0,miniCanvas.width,miniCanvas.height);ctx.imageSmoothingEnabled=true;ctx.filter='contrast(1.08) brightness(.82)';ctx.drawImage(miniMapImage,topLeft[0],topLeft[1],bottomRight[0]-topLeft[0],bottomRight[1]-topLeft[1]);ctx.filter='none';ctx.strokeStyle='rgba(114,244,204,.28)';ctx.lineWidth=dpr;ctx.strokeRect(topLeft[0],topLeft[1],bottomRight[0]-topLeft[0],bottomRight[1]-topLeft[1])}
  function renderMiniMap(){
    if(!miniContext||!miniBackground)return;
    miniContext.clearRect(0,0,miniCanvas.width,miniCanvas.height);miniContext.drawImage(miniBackground,0,0);
    const transform=miniTransform(),dpr=Math.min(devicePixelRatio||1,2);
    const catalogWaypoints=missionCatalog?.waypoints||{},selectedWaypoint=selectedWaypointId();
    for(const [name,ids] of displayedRoutes()){const color=routeColor(name,selectedMissionTarget?1:.62);miniContext.save();miniContext.strokeStyle=`rgba(${color[0]},${color[1]},${color[2]},${color[3]})`;miniContext.lineWidth=(selectedMissionTarget?2.8:1.7)*dpr;miniContext.beginPath();let started=false;for(const id of ids){const point=catalogWaypoints[id];if(!point)continue;const [sx,sy]=transform.toScreen(point.x,point.y);if(!started){miniContext.moveTo(sx,sy);started=true}else miniContext.lineTo(sx,sy)}miniContext.stroke();miniContext.restore()}
    for(const [id,point] of Object.entries(catalogWaypoints)){const [sx,sy]=transform.toScreen(point.x,point.y),selected=id===selectedWaypoint||(selectedMissionTarget&&missionCatalog?.routes?.[selectedMissionTarget]?.includes(id));miniContext.save();miniContext.fillStyle=selected?'#ffb45c':'#72f4cc';miniContext.strokeStyle='rgba(2,10,12,.9)';miniContext.lineWidth=1.5*dpr;miniContext.beginPath();miniContext.arc(sx,sy,(selected?3.6:2.5)*dpr,0,Math.PI*2);miniContext.fill();miniContext.stroke();if(selected||miniZoom>=2.2){miniContext.font=`700 ${Math.max(8,8*dpr)}px sans-serif`;miniContext.textAlign='left';miniContext.textBaseline='bottom';miniContext.fillStyle=selected?'#fff1df':'#dffcf3';miniContext.fillText(id,sx+5*dpr,sy-3*dpr)}miniContext.restore()}
    if(latestScanPoints.length){miniContext.save();miniContext.fillStyle='rgba(255,180,92,.9)';for(const point of latestScanPoints){const [sx,sy]=transform.toScreen(point[0],point[1]);if(sx>=0&&sy>=0&&sx<=miniCanvas.width&&sy<=miniCanvas.height)miniContext.fillRect(sx-1.2*dpr,sy-1.2*dpr,2.4*dpr,2.4*dpr)}miniContext.restore()}
    if(dynamicObstaclePoints.length){miniContext.save();miniContext.fillStyle='rgba(255,76,92,.95)';miniContext.shadowColor='rgba(255,76,92,.8)';miniContext.shadowBlur=4*dpr;for(const point of dynamicObstaclePoints){const [sx,sy]=transform.toScreen(point[0],point[1]);if(sx>=0&&sy>=0&&sx<=miniCanvas.width&&sy<=miniCanvas.height){miniContext.beginPath();miniContext.arc(sx,sy,2.3*dpr,0,Math.PI*2);miniContext.fill()}}miniContext.restore()}
    for(const [index,zone] of keepoutZones.entries()){if(!Number.isFinite(zone.center_x)||!Number.isFinite(zone.center_y))continue;const half=zoneSizeM(zone)/2,[left,top]=transform.toScreen(zone.center_x-half,zone.center_y+half),[right,bottom]=transform.toScreen(zone.center_x+half,zone.center_y-half),width=right-left,height=bottom-top;miniContext.save();miniContext.fillStyle='rgba(255,196,48,.58)';miniContext.fillRect(left,top,width,height);miniContext.strokeStyle='#ff3f52';miniContext.lineWidth=3*dpr;miniContext.shadowColor='rgba(255,63,82,.75)';miniContext.shadowBlur=7*dpr;miniContext.strokeRect(left,top,width,height);miniContext.shadowBlur=0;miniContext.fillStyle='#fff7cf';miniContext.font=`700 ${Math.max(10,10*dpr)}px sans-serif`;miniContext.textAlign='center';miniContext.textBaseline='middle';miniContext.fillText(String(index+1),left+width/2,top+height/2);miniContext.restore()}
    if(keepoutEditing&&keepoutMode==='add'&&keepoutHoverPoint){const half=.2,[left,top]=transform.toScreen(keepoutHoverPoint.x-half,keepoutHoverPoint.y+half),[right,bottom]=transform.toScreen(keepoutHoverPoint.x+half,keepoutHoverPoint.y-half);miniContext.save();miniContext.fillStyle='rgba(114,244,204,.16)';miniContext.fillRect(left,top,right-left,bottom-top);miniContext.setLineDash([6*dpr,4*dpr]);miniContext.strokeStyle='#72f4cc';miniContext.lineWidth=2*dpr;miniContext.strokeRect(left,top,right-left,bottom-top);miniContext.restore()}
    let pose=null;if(calibrationMode&&calibrationPoint)pose={x:calibrationPoint.x,y:calibrationPoint.y,yaw:headingRadians()};else if(currentPose)pose=currentPose;if(!pose)return;
    const [x,y]=transform.toScreen(pose.x,pose.y),length=15*dpr;miniContext.save();miniContext.translate(x,y);miniContext.rotate(-pose.yaw);miniContext.shadowColor='rgba(114,244,204,.9)';miniContext.shadowBlur=9*dpr;miniContext.fillStyle='#72f4cc';miniContext.beginPath();miniContext.moveTo(length,0);miniContext.lineTo(-length*.55,length*.55);miniContext.lineTo(-length*.25,0);miniContext.lineTo(-length*.55,-length*.55);miniContext.closePath();miniContext.fill();miniContext.restore()}
  function selectCalibrationPoint(point){if(!point)return;calibrationPoint=point;setRobot(point.x,point.y,headingRadians());if(calibrationGuide)calibrationGuide.textContent='방향을 맞춘 뒤 로컬라이제이션 적용을 누르세요.';if(miniMapHint)miniMapHint.textContent='선택한 초기 위치가 2D·3D 지도에 표시됩니다';if(applyCalibrationButton)applyCalibrationButton.disabled=false}
  function applyKeepoutState(state){
    keepoutZones=Array.isArray(state?.zones)?state.zones:[];updateKeepoutLayer(keepoutZones);
    keepoutFilterConnected=Boolean(state?.available);
    if(keepoutCountLabel)keepoutCountLabel.textContent=String(keepoutZones.length);
    if(keepoutDeleteButton)keepoutDeleteButton.disabled=keepoutZones.length===0;
    if(keepoutButton){keepoutButton.classList.toggle('active',keepoutZones.length>0);keepoutButton.querySelector('b').textContent=`이동 금지 구역 관리${keepoutZones.length?` · ${keepoutZones.length}`:''}`}
  }
  function setKeepoutMode(mode){
    keepoutMode=mode;keepoutHoverPoint=null;
    keepoutAddButton?.classList.toggle('active',mode==='add');keepoutDeleteButton?.classList.toggle('active',mode==='delete');
    if(keepoutGuide)keepoutGuide.textContent=(mode==='add'?'추가할 위치를 2D 지도에서 선택하세요.':'삭제할 금지 구역을 2D 지도에서 선택하세요.')+(keepoutFilterConnected?'':' · navigation 미연결: 등록/삭제가 실패할 수 있습니다.');
    if(miniMapHint)miniMapHint.textContent=mode==='add'?'클릭: 40×40cm 구역 추가 · 드래그: 지도 이동':'빨간 금지 구역 클릭: 해당 구역 삭제';
  }
  function setKeepoutEditor(enabled){
    keepoutEditing=enabled;keepoutHoverPoint=null;
    viewport?.classList.toggle('keepout-editing',enabled);miniMap?.classList.toggle('keepout-editing',enabled);miniMap?.classList.remove('collapsed');
    if(keepoutEditor)keepoutEditor.hidden=!enabled;if(miniMapTitle)miniMapTitle.textContent=enabled?'2D 이동 금지 구역 편집':'2D 미니맵';
    if(enabled){setCalibrationMode(false);setKeepoutMode('add')}else if(miniMapHint)miniMapHint.textContent='드래그 이동 · 휠 확대·축소 · LiDAR 실시간';
    requestAnimationFrame(buildMiniBackground);
  }
  async function addKeepoutZone(point){
    if(!point||keepoutBusy)return;keepoutBusy=true;
    try{const response=await fetch('/api/keepout',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({x:point.x,y:point.y,radius_m:keepoutRadius})}),payload=await response.json().catch(()=>({}));if(!response.ok)throw new Error(payload.error||'금지 구역 추가 실패');applyKeepoutState(payload.keepout);notify('이동 금지 구역 추가',`x ${point.x.toFixed(2)} · y ${point.y.toFixed(2)}에 설정했습니다.`);addLog('이동 금지 구역 추가','WARN')}catch(error){notify('이동 금지 구역 실패',error.message)}finally{keepoutBusy=false}
  }
  async function deleteKeepoutZone(point){
    if(!point||keepoutBusy)return;const zone=[...keepoutZones].reverse().find(item=>Math.abs(point.x-item.center_x)<=zoneSizeM(item)/2&&Math.abs(point.y-item.center_y)<=zoneSizeM(item)/2);if(!zone){notify('선택된 구역 없음','빨간 테두리 안쪽을 클릭하세요.');return}keepoutBusy=true;
    try{const response=await fetch('/api/keepout',{method:'DELETE',headers:{'Content-Type':'application/json'},body:JSON.stringify({id:zone.id})}),payload=await response.json().catch(()=>({}));if(!response.ok)throw new Error(payload.error||'금지 구역 삭제 실패');applyKeepoutState(payload.keepout);notify('이동 금지 구역 삭제',`${zone.id} 구역을 삭제했습니다.`);addLog('이동 금지 구역 삭제','SUCCESS')}catch(error){notify('이동 금지 구역 실패',error.message)}finally{keepoutBusy=false}
  }
  window.addEventListener('limo-status',event=>{
    const liveMap=event.detail?.map;
    if(liveMap?.available&&Number.isFinite(liveMap.resolution)&&liveMap.resolution>0){liveMapReady=true;if(calibrateButton){calibrateButton.disabled=false;calibrateButton.title='ROS /map에서 로봇의 초기 위치와 방향 설정'}if(liveMap.version!==liveMapVersion){liveMapVersion=liveMap.version;miniBounds={minX:liveMap.origin_x,maxX:liveMap.origin_x+liveMap.width*liveMap.resolution,minY:liveMap.origin_y,maxY:liveMap.origin_y+liveMap.height*liveMap.resolution};clampMiniPan();miniMapImage.src=liveMap.url;miniMapHint.textContent=calibrationMode?'클릭: 위치 선택 · 드래그: 지도 이동':'드래그 이동 · 휠 확대·축소 · LiDAR 실시간'}}else if(!liveMapReady&&calibrateButton){calibrateButton.disabled=true}
    const t=event.detail?.telemetry;
    const keepout=event.detail?.keepout;applyKeepoutState(keepout);if(keepoutButton){keepoutButton.disabled=!keepout?.map_available;keepoutButton.title=keepoutFilterConnected?'큰 2D 지도에서 이동 금지 구역 관리':'이동 금지 구역 편집 가능 · navigation 미연결 상태(등록/삭제 실패 가능)'}
    latestScanPoints=t?.lidar_connected&&Array.isArray(t?.scan_points)?t.scan_points:[];
    dynamicObstaclePoints=t?.lidar_connected&&Array.isArray(t?.dynamic_obstacle_points)?t.dynamic_obstacle_points:[];
    scanCount=updatePointLayer(scanBuffer,latestScanPoints,.04,[255,180,92,220]);
    dynamicObstacleCount=updatePointLayer(dynamicObstacleBuffer,dynamicObstaclePoints,.08,[255,76,92,255]);
    if(!calibrationMode&&!keepoutEditing&&miniMapHint){if(t?.localization_quality==='poor_alignment')miniMapHint.textContent='⚠ 위치 정합 불량 · 초기 위치와 LiDAR TF를 확인하세요';else if(t?.localization_quality==='fair_alignment')miniMapHint.textContent='위치 정합 확인 중 · 빨간 점은 지도에 없는 장애물';else if(dynamicObstaclePoints.length)miniMapHint.textContent=`동적 장애물 후보 ${dynamicObstaclePoints.length}점 · 빨간색 표시`;else miniMapHint.textContent='드래그 이동 · 휠 확대·축소 · LiDAR 실시간'}
    if(t?.localization_connected&&Number.isFinite(t.map_position_x)&&Number.isFinite(t.map_position_y)){
      const received={x:t.map_position_x,y:t.map_position_y,yaw:Number.isFinite(t.map_heading_rad)?t.map_heading_rad:0};
      if(localizationPending&&currentPose&&Math.hypot(received.x-currentPose.x,received.y-currentPose.y)>2){
        showCurrentRobot();robotState.textContent='초기 위치 유지 · AMCL 반영 대기';robotState.title='이전 위치를 거르고 새 AMCL 위치를 기다립니다';return;
      }
      localizationPending=false;currentPose=received;
      if(!calibrationMode||!calibrationPoint)showCurrentRobot();robotState.title=t.pose_source==='tf'?`TF map → ${t.pose_frame||'base_link'}${t.localization_quality==='degraded_no_scan'?' · LiDAR scan 미수신':t.localization_quality==='poor_alignment'?' · 지도 정합 불량':''}`:'AMCL + odom 대체 위치';return;
    }
    if(localizationPending&&currentPose){showCurrentRobot();robotState.textContent='초기 위치 유지 · AMCL 수신 대기';robotState.title='AMCL 확인 전에는 odom 이동을 지도 위치로 표시하지 않습니다';return;}
    currentPose=null;robotVisible=false;robotState.textContent='로컬라이제이션 미연결';robotState.title='AMCL 또는 map → base_link TF가 필요합니다';
  });
  function applyMissionCatalog(catalog){missionCatalog=catalog&&typeof catalog==='object'?catalog:null;updateMissionLayers();buildMiniBackground()}
  window.addEventListener('limo-mission-catalog',event=>applyMissionCatalog(event.detail));
  window.addEventListener('limo-mission-preview',event=>{selectedMissionTarget=event.detail?.target_id||'';updateMissionLayers();if(miniMapHint){if(selectedMissionTarget.startsWith('waypoint:'))miniMapHint.textContent=`단일 Waypoint · ${selectedMissionTarget.slice('waypoint:'.length)}`;else if(selectedMissionTarget)miniMapHint.textContent=`${selectedMissionTarget} 경로 미리보기`;else miniMapHint.textContent='전체 Waypoint와 내부·외부 순찰 경로'} });
  if(window.LIMO_MISSION_CATALOG)applyMissionCatalog(window.LIMO_MISSION_CATALOG);

  let drag=null;
  canvas.addEventListener('contextmenu',event=>event.preventDefault());
  canvas.addEventListener('pointerdown',event=>{drag={x:event.clientX,y:event.clientY,startX:event.clientX,startY:event.clientY,button:event.button,moved:false};canvas.setPointerCapture(event.pointerId);canvas.classList.add('dragging')});
  canvas.addEventListener('pointermove',event=>{if(!drag)return;const dx=event.clientX-drag.x,dy=event.clientY-drag.y;if(Math.hypot(event.clientX-drag.startX,event.clientY-drag.startY)>4)drag.moved=true;drag.x=event.clientX;drag.y=event.clientY;if(drag.button===0){camera.azimuth-=dx*.007;camera.elevation=Math.max(.08,Math.min(1.52,camera.elevation+dy*.007))}else{const scale=camera.distance*.0018;camera.target[0]+=(-Math.sin(camera.azimuth)*dx-Math.cos(camera.azimuth)*dy)*scale;camera.target[1]+=(Math.cos(camera.azimuth)*dx-Math.sin(camera.azimuth)*dy)*scale}});
  const endDrag=()=>{drag=null;canvas.classList.remove('dragging')};canvas.addEventListener('pointerup',endDrag);canvas.addEventListener('pointercancel',endDrag);
  canvas.addEventListener('wheel',event=>{event.preventDefault();camera.distance=Math.max(2,Math.min(120,camera.distance*Math.exp(event.deltaY*.001)))},{passive:false});
  document.querySelector('#resetMapView').addEventListener('click',()=>Object.assign(camera,JSON.parse(initialCamera)));
  keepoutButton?.addEventListener('click',()=>setKeepoutEditor(true));
  keepoutAddButton?.addEventListener('click',()=>setKeepoutMode('add'));
  keepoutDeleteButton?.addEventListener('click',()=>setKeepoutMode('delete'));
  closeKeepoutButton?.addEventListener('click',()=>setKeepoutEditor(false));
  calibrateButton?.addEventListener('click',()=>{setKeepoutEditor(false);setCalibrationMode(true)});
  headingInput?.addEventListener('input',updateHeading);
  cancelCalibrationButton?.addEventListener('click',()=>setCalibrationMode(false));
  clearCalibrationButton?.addEventListener('click',()=>{calibrationPoint=null;robotVisible=Boolean(currentPose);showCurrentRobot();if(applyCalibrationButton)applyCalibrationButton.disabled=true;if(calibrationGuide)calibrationGuide.textContent='2D 지도에서 로봇의 현재 위치를 클릭하세요.'});
  applyCalibrationButton?.addEventListener('click',async()=>{if(!calibrationPoint)return;applyCalibrationButton.disabled=true;if(calibrationGuide)calibrationGuide.textContent='/initialpose로 초기 위치를 전송하고 있습니다.';try{const response=await fetch('/api/localization',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({x:calibrationPoint.x,y:calibrationPoint.y,yaw:headingRadians()})});const payload=await response.json().catch(()=>({}));if(!response.ok)throw new Error(payload.error||'localization failed');currentPose={x:calibrationPoint.x,y:calibrationPoint.y,yaw:headingRadians()};localizationPending=true;setCalibrationMode(false);robotState.textContent='초기 위치 전송 완료 · AMCL 확인 중'}catch(error){applyCalibrationButton.disabled=false;if(calibrationGuide)calibrationGuide.textContent=String(error.message).includes('subscriber unavailable')?'AMCL이 실행되지 않았습니다. Nav2 로컬라이제이션을 먼저 시작하세요.':'전송하지 못했습니다. 관리자 권한과 ROS 연결을 확인하세요.'}});
  miniCanvas?.addEventListener('pointerdown',event=>{const transform=miniTransform();if(!transform)return;miniDrag={pointerId:event.pointerId,startX:event.clientX,startY:event.clientY,panX:miniPan.x,panY:miniPan.y,scale:transform.scale,moved:false};miniCanvas.setPointerCapture(event.pointerId);miniCanvas.classList.add('dragging')});
  miniCanvas?.addEventListener('pointermove',event=>{const rect=miniCanvas.getBoundingClientRect(),transform=miniTransform();if(keepoutEditing&&transform)keepoutHoverPoint=transform.toMap((event.clientX-rect.left)*miniCanvas.width/rect.width,(event.clientY-rect.top)*miniCanvas.height/rect.height);if(!miniDrag||miniDrag.pointerId!==event.pointerId)return;const dx=event.clientX-miniDrag.startX,dy=event.clientY-miniDrag.startY,dpr=Math.min(devicePixelRatio||1,2);if(Math.hypot(dx,dy)>4)miniDrag.moved=true;if(!miniDrag.moved)return;miniPan.x=miniDrag.panX-dx*dpr/miniDrag.scale;miniPan.y=miniDrag.panY+dy*dpr/miniDrag.scale;clampMiniPan();buildMiniBackground()});
  const endMiniDrag=event=>{if(!miniDrag||miniDrag.pointerId!==event.pointerId)return;const wasClick=!miniDrag.moved;miniDrag=null;miniCanvas.classList.remove('dragging');if(!wasClick)return;const rect=miniCanvas.getBoundingClientRect(),transform=miniTransform(),point=transform?.toMap((event.clientX-rect.left)*miniCanvas.width/rect.width,(event.clientY-rect.top)*miniCanvas.height/rect.height);if(calibrationMode)selectCalibrationPoint(point);else if(keepoutEditing){if(keepoutMode==='add')addKeepoutZone(point);else deleteKeepoutZone(point)}};
  miniCanvas?.addEventListener('pointerup',endMiniDrag);miniCanvas?.addEventListener('pointercancel',event=>{if(miniDrag?.pointerId===event.pointerId){miniDrag=null;miniCanvas.classList.remove('dragging')}});
  miniCanvas?.addEventListener('wheel',event=>{event.preventDefault();setMiniZoom(miniZoom*Math.exp(-event.deltaY*.001))},{passive:false});
  document.querySelector('#toggleMiniMap')?.addEventListener('click',()=>miniMap?.classList.toggle('collapsed'));
  document.querySelector('#miniMapIn')?.addEventListener('click',()=>setMiniZoom(miniZoom*1.25));
  document.querySelector('#miniMapOut')?.addEventListener('click',()=>setMiniZoom(miniZoom/1.25));
  document.addEventListener('keydown',event=>{if(event.key==='Escape'&&keepoutEditing)setKeepoutEditor(false)});
  updateHeading();
  miniMapImage.addEventListener('load',buildMiniBackground);
  miniMap?.addEventListener('transitionend',buildMiniBackground);
  miniMapImage.src='/assets/mapping.png?v=20260916-map-v2';

  fetch('/assets/mapping_cloud_5cm.bin?v=20260916-map-v2').then(response=>{if(!response.ok)throw new Error('map unavailable');return response.arrayBuffer()}).then(data=>{
    if(data.byteLength%16)throw new Error('invalid map data');mapData=data;mapCount=data.byteLength/16;const view=new DataView(data);mapBounds={minX:Infinity,maxX:-Infinity,minY:Infinity,maxY:-Infinity};for(let i=0;i<mapCount;i++){const o=i*16,x=view.getFloat32(o,true),y=view.getFloat32(o+4,true);mapBounds.minX=Math.min(mapBounds.minX,x);mapBounds.maxX=Math.max(mapBounds.maxX,x);mapBounds.minY=Math.min(mapBounds.minY,y);mapBounds.maxY=Math.max(mapBounds.maxY,y)}if(mapBuffer)gl.deleteBuffer(mapBuffer);mapBuffer=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,mapBuffer);gl.bufferData(gl.ARRAY_BUFFER,data,gl.STATIC_DRAW);const centerX=(mapBounds.minX+mapBounds.maxX)/2,centerY=(mapBounds.minY+mapBounds.maxY)/2,span=Math.max(mapBounds.maxX-mapBounds.minX,mapBounds.maxY-mapBounds.minY);camera.target=[centerX,centerY,.5];camera.distance=Math.max(12,span*1.28);initialCamera=JSON.stringify(camera);buildMiniBackground();placeholder.hidden=true;mapState.textContent='3D MAP';mapState.classList.add('live');pointCount.textContent=`${mapCount.toLocaleString()} POINTS · 5cm voxel`;
  }).catch(()=>{placeholder.querySelector('b').textContent='3D 지도를 불러오지 못했습니다';placeholder.querySelector('p').textContent='지도 파일과 서버 연결을 확인해 주세요.';mapState.textContent='지도 오류'});
  const originalRender=render;render=function(){renderMiniMap();originalRender()};
  window.addEventListener('resize',()=>buildMiniBackground());
  render();
})();
