'use strict';
let mapViewport=null,followDrone=false,toolMode='goal',draft=null,hoverPoint=null,previewSequence=0,actionBusy=false,waitingGoal=false;
let previewTail=Promise.resolve();
const confirmButton=$('#confirm-selection');
function currentPhase(){return (state.mission||'CONNECTING').split(' ')[0];}
function selectionBlockReason(){if(!state.connected)return '현재 위치 연결이 끊겼습니다. 연결 복구를 기다리세요';if(currentPhase()==='ABORTED')return '비행이 중단됐습니다. 상단 시연 초기화 후 다시 선택하세요';if(state.goal_request?.state==='pending')return '목적지 경로 수락 응답을 기다리고 있습니다';if(['ARRIVE','SCAN','DESCEND'].includes(currentPhase()))return '착륙 절차 진행 중입니다. 완료 후 다음 목적지를 선택하세요';if(actionBusy)return '현재 요청을 처리 중입니다';return '미션 연결을 기다립니다';}
function canChoose(){return !!state.connected&&state.health?.mission?.state==='ok'&&['IDLE','WAITING_FOR_DESTINATION','TAKEOFF','CRUISE','LANDED'].includes(currentPhase())&&state.route?.ground_only&&!actionBusy&&state.goal_request?.state!=='pending';}
async function post(path,body){const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body),signal:AbortSignal.timeout(20000)});const d=await r.json();if(!r.ok)throw Error(d.error||'요청을 처리하지 못했습니다');return d;}
function statusText(message,error=false){$('#selection-status').textContent=message;$('#selection-status').style.color=error?'#b73b35':'#345d85';}
function setTool(mode){waitingGoal=false;toolMode=mode;previewSequence++;draft=null;hoverPoint=null;statusText('');for(const [id,name] of [['goal-mode','goal'],['obstacle-mode','obstacle'],['remove-mode','remove']]){const active=mode===name;$('#'+id).classList.toggle('active',active);$('#'+id).setAttribute('aria-pressed',String(active));}$('#obstacle-settings').hidden=mode!=='obstacle';$('#selection-title').textContent=mode==='goal'?'지도에서 목적지를 선택하세요':mode==='obstacle'?'장애물을 놓을 위치를 선택하세요':'추가한 장애물을 선택하세요';$('#selection-detail').textContent=mode==='goal'?'목적지 주변에서 접근 가능한 평평한 지면을 찾습니다. 실제 착륙지는 하방 관측으로 확인합니다.':mode==='obstacle'?'미리보기를 확인한 뒤 배치하세요. 드론과 너무 가까운 위치에는 놓을 수 없습니다.':'현재 세션에서 추가한 장애물만 선택해 삭제할 수 있습니다.';$('#map-hint').textContent=mode==='goal'?'드래그로 이동 · 휠로 확대 · 클릭으로 목적지 선택':mode==='obstacle'?'크기 설정 → 지도 클릭 → 배치 확인':'추가한 장애물을 클릭하면 삭제할 수 있습니다.';updateControls();drawMap();}
function obstacleSpec(x,y){return {x,y,width:Number($('#obstacle-width').value),depth:Number($('#obstacle-depth').value),height:Number($('#obstacle-height').value)};}
async function selectMapDestination(x,y){if(!canChoose()){toast(selectionBlockReason());return;}setTool('goal');await choose(x,y);}
async function choose(x,y){
 if(toolMode==='remove'){
  const item=[...(state.obstacles||[])].reverse().find(o=>Math.abs(x-o.x)<=o.width/2&&Math.abs(y-o.y)<=(o.depth||o.width)/2);
  if(!item){toast('현재 세션에서 추가한 장애물을 선택하세요');return;}
  draft={type:'remove',obstacle:item,valid:true};$('#selection-title').textContent='선택한 장애물 삭제';$('#selection-detail').textContent=`가로 ${item.width}m · 세로 ${item.depth||item.width}m · 높이 ${item.height}m`;statusText('아래 버튼을 누르면 실제 시뮬레이터에서 삭제합니다.');updateControls();drawMap();return;
 }
 if(toolMode==='goal'&&!canChoose()){toast(selectionBlockReason());return;}
 if(toolMode==='obstacle'&&!state.connected){toast('최신 드론 위치 수신을 기다립니다');return;}
 const seq=++previewSequence,type=toolMode;draft={type,x,y,pending:true,valid:false};statusText(type==='goal'?'지면과 이동 경로를 확인하고 있습니다.':'배치 위치와 드론 여유를 확인하고 있습니다.');updateControls();drawMap();
 const preceding=previewTail;let releasePreview;previewTail=new Promise(resolve=>releasePreview=resolve);await preceding;
 if(seq!==previewSequence){releasePreview();return;}
 try{
  const result=await post(type==='goal'?'/api/preview':'/api/obstacles/preview',type==='goal'?{x,y}:obstacleSpec(x,y));
  if(seq!==previewSequence)return;
  draft={type,x,y,valid:true,...result,expiresAt:Date.now()+(result.expires_in||30)*1000};
  $('#selection-title').textContent=type==='goal'?'이 지점 주변으로 비행합니다':'장애물 배치 미리보기';
  $('#selection-detail').textContent=type==='goal'?`요청 X ${x.toFixed(1)} · Y ${y.toFixed(1)}m / 접근 X ${result.destination.x.toFixed(1)} · Y ${result.destination.y.toFixed(1)}m · 지면 ${result.destination.z.toFixed(2)}m${result.destination.offset_m?' · 주변 지면으로 '+result.destination.offset_m+'m 조정':''}. 실제 착륙지는 비행 중 관측합니다.`:`가로 ${result.obstacle.width}m · 세로 ${result.obstacle.depth}m · 높이 ${result.obstacle.height}m. 반투명 영역이 실제 배치 범위입니다.`;
  statusText(type==='goal'?'경로 확인 완료. 아래 버튼을 눌러 비행을 요청하세요.':'배치 가능한 위치입니다. 아래 버튼으로 확정하세요.');
 }catch(e){if(seq!==previewSequence)return;draft={type,x,y,valid:false};statusText(e.message,true);}finally{releasePreview();}
 updateControls();drawMap();
}
function updateControls(){
 if(waitingGoal&&!draft){
  const request=state.goal_request;
  if(request?.state==='accepted')statusText(currentPhase()==='LANDED'?'선택한 목적지 주변 지면에 착륙했습니다. 다음 목적지를 선택할 수 있습니다.':'경로가 수락됐습니다. 선택한 목적지 주변으로 비행합니다.');
  else if(['timeout','rejected','error'].includes(request?.state))statusText(request.reason||'비행 요청을 완료하지 못했습니다. 목적지를 다시 선택하세요.',true);
 }

 const expired=draft?.type==='goal'&&draft.expiresAt<Date.now();
 if(expired&&draft.valid){draft.valid=false;statusText('경로 확인이 만료됐습니다. 지도에서 목적지를 다시 선택하세요.',true);}
 confirmButton.disabled=!draft?.valid||actionBusy||(draft?.type==='goal'&&!canChoose());
 confirmButton.textContent=actionBusy?'요청 중…':draft?.pending?'확인 중…':draft?.type==='remove'?'선택한 장애물 삭제':toolMode==='obstacle'?'장애물 배치':toolMode==='remove'?'삭제할 장애물을 선택하세요':draft?.valid?'여기로 비행':'목적지를 선택하세요';
}
function drawSelection(){
 const c=$('#map'),v=c.mapView;if(!v)return;const ctx=c.getContext('2d'),scale=devicePixelRatio||1;ctx.save();ctx.setTransform(scale,0,0,scale,0,0);
 const point=draft?.type==='remove'?[draft.obstacle.x,draft.obstacle.y]:draft?[draft.x,draft.y]:hoverPoint;
 if(point){const [px,py]=CityMap.project(point,v);const good=draft?.valid;const color=draft&&!draft.pending&&!good?'#c93e36':toolMode==='obstacle'?'#c07826':'#1769c6';
  if(toolMode==='obstacle'||draft?.type==='remove'){
   const spec=draft?.obstacle||obstacleSpec(...point),w=spec.width*v.scale,h=(spec.depth||spec.width)*v.scale;
   ctx.fillStyle=color+'22';ctx.strokeStyle=color;ctx.lineWidth=2;ctx.setLineDash([5,4]);ctx.fillRect(px-w/2,py-h/2,w,h);ctx.strokeRect(px-w/2,py-h/2,w,h);ctx.setLineDash([]);
  }else{ctx.strokeStyle=color;ctx.fillStyle='#fff';ctx.lineWidth=2.5;ctx.beginPath();ctx.arc(px,py-9,8,0,Math.PI*2);ctx.fill();ctx.stroke();ctx.beginPath();ctx.moveTo(px,py-1);ctx.lineTo(px,py+9);ctx.stroke();}
 }
 if(draft?.path?.length){ctx.beginPath();draft.path.forEach((p,i)=>{const q=CityMap.project(p,v);i?ctx.lineTo(...q):ctx.moveTo(...q)});ctx.strokeStyle='#1769c6';ctx.lineWidth=2;ctx.setLineDash([3,5]);ctx.stroke();}
 ctx.restore();
}
MapGestures.attach($('#map'),{view:v=>{mapViewport=v;followDrone=false;$('#follow-mode').setAttribute('aria-pressed','false');drawMap();},select:(x,y)=>{const p=CityMap.unproject([x,y],$('#map').mapView);choose(...p);},hover:e=>{if(toolMode!=='obstacle'||draft)return;const r=$('#map').getBoundingClientRect();hoverPoint=CityMap.unproject([e.clientX-r.left,e.clientY-r.top],$('#map').mapView);drawMap();}});
$('#goal-mode').onclick=()=>setTool('goal');$('#obstacle-mode').onclick=()=>setTool('obstacle');$('#remove-mode').onclick=()=>setTool('remove');
$('#cancel-selection').onclick=()=>setTool(toolMode);
$('#confirm-selection').onclick=async()=>{if(!draft?.valid||actionBusy)return;const item=draft;actionBusy=true;updateControls();try{const result=await post(item.type==='goal'?'/api/destination':item.type==='remove'?'/api/obstacles/delete':'/api/obstacles',item.type==='goal'?{x:item.x,y:item.y,token:item.token}:item.type==='remove'?{name:item.obstacle.name}:obstacleSpec(item.x,item.y));previewSequence++;draft=null;waitingGoal=item.type==='goal';statusText(item.type==='goal'?'비행 요청을 전달했습니다. 실제 경로 수락 응답을 기다립니다.':item.type==='remove'?'선택한 장애물을 삭제했습니다.':'시뮬레이터에 장애물을 추가했습니다.');await refresh();}catch(e){statusText(e.message,true);if(item.type==='goal')draft=null;}finally{actionBusy=false;updateControls();drawMap();}};
$('#clear-obstacles').onclick=async()=>{if(actionBusy)return;actionBusy=true;updateControls();try{const r=await post('/api/obstacles/clear',{});draft=null;toast(`${r.deleted.length}개 장애물을 삭제했습니다`);await refresh();}catch(e){toast(e.message);}finally{actionBusy=false;updateControls();}};
$('#overview-mode').onclick=()=>{mapViewport=null;followDrone=false;cityOverview=true;$('#follow-mode').setAttribute('aria-pressed','false');drawMap();};
$('#reset-map').onclick=()=>{mapViewport=null;followDrone=false;cityOverview=false;$('#follow-mode').setAttribute('aria-pressed','false');drawMap();};
$('#follow-mode').onclick=()=>{followDrone=!followDrone;if(followDrone&&$('#map').mapView){const v=$('#map').mapView;mapViewport={cx:v.cx,cy:v.cy,scale:v.scale};}$('#follow-mode').setAttribute('aria-pressed',String(followDrone));drawMap();};
for(const [id,f] of [['zoom-in',1.4],['zoom-out',1/1.4]])$('#'+id).onclick=()=>{const v=$('#map').mapView;if(v){mapViewport=MapGestures.zoom(v,v.width/2,v.height/2,f);drawMap();}};
let dimensionTimer;for(const id of ['obstacle-width','obstacle-depth','obstacle-height'])$('#'+id).addEventListener('input',()=>{if(draft?.type==='obstacle'){draft.valid=false;updateControls();clearTimeout(dimensionTimer);const {x,y}=draft;dimensionTimer=setTimeout(()=>choose(x,y),350);}drawMap();});
setTool('goal');

