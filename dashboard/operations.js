'use strict';
// The same live canvases/images move between planning and flight; no copied feeds.
const opsMain=document.querySelector('main'),opsAside=document.querySelector('.vision-panel');
const opsMap=document.querySelector('.map-panel'),opsVideo=document.querySelector('.camera-panel');
const opsLocal=document.querySelector('.local-inset'),opsWrap=document.querySelector('.map-wrap');
const opsSelection=document.querySelector('.selection-panel');
opsSelection.prepend(document.querySelector('.segments'));
opsSelection.append(document.querySelector('.obstacle-tools'));
const opsToolbar=document.createElement('div');opsToolbar.className='ops-toolbar';
opsToolbar.innerHTML='<div id="mission-banner" role="status" aria-live="polite">연결 대기</div><div class="ops-actions"><button id="flight-results">비행 결과</button><button id="spawn-ahead" hidden>경로 앞 기둥 출현</button><button id="next-goal" hidden>다음 목적지 선택</button><button id="layout-toggle">비행 관제 보기</button><button id="tools-toggle" aria-expanded="false">목적지·장애물 조작</button></div>';
opsMain.before(opsToolbar);
const resultsDialog=document.createElement('dialog');
resultsDialog.className='result-dialog';
resultsDialog.setAttribute('aria-labelledby','result-title');
resultsDialog.innerHTML='<div class="result-header"><h2 id="result-title">비행 결과</h2><form method="dialog"><button>닫기</button></form></div><div class="result-body"><label class="result-round">비행 회차 <select id="result-select"></select></label><p id="result-message" role="status"></p><div id="result-tables"><section><h3>비행 요약</h3><table aria-label="비행 요약"><tbody id="result-detail"></tbody></table></section><details class="result-settings"><summary>현재 비행 설정</summary><table aria-label="현재 비행 설정"><tbody id="flight-settings"></tbody></table></details></div></div>';
document.body.append(resultsDialog);
const resultMeters=(value,digits=2)=>Number.isFinite(value)?value.toFixed(digits)+' m':'—';
function resultRows(id, rows){
 const elements=rows.map(([label,value])=>{
  const row=document.createElement('tr'),key=document.createElement('th'),cell=document.createElement('td');
  key.scope='row';key.textContent=label;cell.textContent=value;row.append(key,cell);return row;
 });
 $(id).replaceChildren(...elements);
}
function showResult(run){
 $('#result-tables').hidden=!run;
 $('#result-message').textContent=run?'':'저장된 비행 결과가 없습니다.';
 if(!run)return;
 const e=run.landing_evidence,landed=run.status.startsWith('LANDED');
 resultRows('#result-detail',[
  ['종료 상태',landed?'착륙 완료':'비행 중단'],
  ['총 이동 거리',resultMeters(run.distance_m,1)],
  ['목적지와 수평 거리',resultMeters(run.horizontal_error_m)],
  ['최종 위치 X / Y',run.final?[resultMeters(run.final[0]),resultMeters(run.final[1])].join(' / '):'—'],
  ['최종 기체 고도 (월드 Z)',resultMeters(run.final?.[2])],
  ['관측 지면 고도 (월드 Z)',resultMeters(e?.ground_height_m)],
  ['착륙지 평탄성 검사 반경',resultMeters(e?.footprint_radius_m,1)],
  ['관측한 착륙 후보',Number.isFinite(e?.observed_candidates)?e.observed_candidates+'개':'—'],
 ]);
}
$('#flight-results').onclick=async()=>{
 const s=state.route?.settings,select=$('#result-select');
 resultRows('#flight-settings',s?[
  ['순항 고도 (월드 Z)',resultMeters(s.cruise_m,0)],
  ['단기 예측 범위',s.segment_s+'초 × '+s.horizon+'구간'],
  ['단기 경로 갱신 주기',s.replan_s+'초'],
  ['속도 후보',s.speed_mps.join(' / ')+' m/s'],
  ['회전 속도 후보',s.yaw_deg_s.join(' / ')+' °/s'],
  ['착륙 탐색 반경',resultMeters(s.landing_radius_m,0)],
 ]:[['설정 상태','비행 설정 수신 대기']]);
 select.replaceChildren();select.disabled=true;
 $('#result-tables').hidden=true;$('#result-message').textContent='비행 결과 불러오는 중';
 resultsDialog.querySelector(".result-settings").open=false;
 resultsDialog.showModal();
 try{
  const res=await fetch('/api/results');if(!res.ok)throw Error('결과를 불러오지 못했습니다.');
  const runs=await res.json();
  runs.forEach((r,i)=>{
   const opt=document.createElement('option');opt.value=i;
   const parts=r.id.match(/^(\d{4})(\d{2})(\d{2})-(\d{2})(\d{2})(\d{2})/);
   const time=parts?`${parts[1]}.${parts[2]}.${parts[3]} ${parts[4]}:${parts[5]}:${parts[6]}`:r.id;
   opt.textContent=time+' · '+(r.status.startsWith('LANDED')?'착륙 완료':'비행 중단');
   select.append(opt);
  });
  select.disabled=!runs.length;select.onchange=()=>showResult(runs[select.value]);showResult(runs[0]);
 }catch(e){showResult(null);$('#result-message').textContent=e.message;}
};
$('#spawn-ahead').onclick=async()=>{
 const button=$('#spawn-ahead');button.disabled=true;
 try{await post('/api/obstacles',{along_route:true});toast('진행 경로에 기둥이 나타났습니다');}
 catch(e){toast(e.message);}
 finally{button.disabled=false;}
};
const opsLog=document.createElement('section');opsLog.className='panel flight-log';
opsLog.innerHTML='<div class="section-title"><h2>실시간 비행 기록</h2><small id="log-health">서버 기록 수신 대기</small></div><div id="flight-metrics"></div><div class="event-scroll"><table><thead><tr><th>수신 시각</th><th>구분</th><th>내용</th></tr></thead><tbody id="event-rows"></tbody></table></div><p class="log-note">서버가 실제 수신한 단계·관측 변화 기록 · 비행 안전 인증 결과가 아님</p>';
opsMain.append(opsLog);
const missionStrip=document.createElement('div');missionStrip.className='mission-strip';
missionStrip.innerHTML='<div class="mission-steps" aria-label="비행 단계"><span>이륙</span><span>순항</span><span>착륙지 탐색</span><span>하강</span><span>완료</span></div><div class="mission-readouts"><span>목적지 <b id="ops-goal"></b></span><span>고도 <b id="ops-alt"></b></span><span>속도 <b id="ops-speed"></b></span><span id="ops-link"></span></div>';
opsToolbar.insertBefore(missionStrip,opsToolbar.querySelector(".ops-actions"));
const mapDock=document.createElement('section');mapDock.className='panel map-dock';mapDock.hidden=true;
mapDock.innerHTML='<div class="dock-tabs" aria-label="관제 지도 선택"><button id="dock-local" aria-pressed="true">주변 경로</button><button id="dock-global" aria-pressed="false">전체 지도</button></div>';
opsMain.append(mapDock);
function setDockMap(global){
 mapDock.classList.toggle('show-global',global);
 $('#dock-local').setAttribute('aria-pressed',String(!global));
 $('#dock-global').setAttribute('aria-pressed',String(global));
 $('#candidate-info').hidden=global;
 const expand=mapDock.querySelector('.expand-pane');
 if(expand)expand.hidden=global;
 requestAnimationFrame(drawMap);
}
$('#dock-local').onclick=()=>setDockMap(false);
$('#dock-global').onclick=()=>setDockMap(true);
const logToggle=document.createElement('button');logToggle.textContent='기록 접기';logToggle.setAttribute('aria-expanded','true');
opsLog.querySelector('.section-title').append(logToggle);
logToggle.onclick=()=>{
 const collapsed=opsLog.classList.toggle('log-collapsed');
 logToggle.textContent=collapsed?'기록 펼치기':'기록 접기';
 logToggle.setAttribute('aria-expanded',String(!collapsed));
};

let opsFlight=false,opsAuto=true,opsLastPhase='',opsEventsKey='',opsHealthSignature='';
function setFlightLayout(enabled){
 opsFlight=enabled;document.body.classList.toggle('flight-layout',enabled);
 const localTitle=opsLocal.querySelector('.inset-title');
 const target=enabled?mapDock.querySelector('.dock-tabs'):localTitle;
 target.append($('#candidate-info'),opsLocal.querySelector('.expand-pane')||mapDock.querySelector('.expand-pane'));

 mapDock.hidden=!enabled;
 if(enabled){
  opsMain.append(opsVideo);mapDock.append(opsLocal,opsMap);setDockMap(false);
  opsAside.classList.remove('tools-open');
 }else{
  opsMain.prepend(opsMap);opsAside.append(opsVideo);opsWrap.append(opsLocal);
 }
 if(!enabled){$('#candidate-info').hidden=false;localTitle.querySelector('.expand-pane').hidden=false;}
 $('#layout-toggle').textContent=enabled?'전체 지도 보기':'비행 관제 보기';
 $('#tools-toggle').setAttribute('aria-expanded',String(opsAside.classList.contains('tools-open')));
 requestAnimationFrame(drawMap);
}
$('#next-goal').onclick=()=>{opsAuto=true;setFlightLayout(false);setTool('goal');};
$('#layout-toggle').onclick=()=>{opsAuto=false;setFlightLayout(!opsFlight);};
$('#tools-toggle').onclick=()=>{if(!opsFlight){opsSelection.scrollIntoView({behavior:'smooth',block:'nearest'});return;}opsAside.classList.toggle('tools-open');$('#tools-toggle').setAttribute('aria-expanded',String(opsAside.classList.contains('tools-open')));};
for(const [pane,title] of [[opsVideo,'영상'],[opsLocal,'주변 경로']]){
 const btn=document.createElement('button');btn.className='expand-pane';btn.dataset.title=title;btn.textContent=title+' 확대';btn.setAttribute('aria-pressed','false');
 btn.onclick=()=>{const was=pane.classList.contains('pane-expanded');document.querySelectorAll('.pane-expanded').forEach(n=>n.classList.remove('pane-expanded'));document.querySelectorAll('.expand-pane').forEach(n=>{n.setAttribute('aria-pressed','false');n.textContent=n.dataset.title+' 확대';});pane.classList.toggle('pane-expanded',!was);btn.setAttribute('aria-pressed',String(!was));btn.textContent=was?title+' 확대':'원래 크기';if(pane===opsLocal&&opsFlight)(was?mapDock.querySelector('.dock-tabs'):opsLocal.querySelector('.inset-title')).append(btn);requestAnimationFrame(drawMap);};
 (pane.querySelector('.section-title')||pane.querySelector('.inset-title')).append(btn);
}
addEventListener('keydown',e=>{if(e.key==='Escape'){document.querySelectorAll('.pane-expanded').forEach(n=>n.classList.remove('pane-expanded'));document.querySelectorAll('.expand-pane').forEach(n=>{n.setAttribute('aria-pressed','false');n.textContent=n.dataset.title+' 확대';});if(opsFlight&&opsLocal.querySelector('.expand-pane'))mapDock.querySelector('.dock-tabs').append(opsLocal.querySelector('.expand-pane'));opsAside.classList.remove('tools-open');$('#tools-toggle').setAttribute('aria-expanded','false');drawMap();}});
function opsUpdate(){
 const phase=currentPhase(),fresh=state.connected&&state.health?.mission?.state==='ok';
 const names={IDLE:'목적지를 선택하세요',WAITING_FOR_DESTINATION:'목적지를 선택하세요',TAKEOFF:'이륙 중입니다',CRUISE:'목적지로 비행 중입니다',ARRIVE:'목적지 접근 · 착륙 높이 조정 중',SCAN:'주변 지면에서 착륙 지점을 찾고 있습니다',DESCEND:'착륙 중입니다 · 하강',LANDED:'착륙 완료했습니다',ABORTED:'비행 중단 · 현재 위치 유지'};
 const readOnly=getComputedStyle($('#goal-mode')).display==='none';
 $('#tools-toggle').hidden=readOnly;
 $('#spawn-ahead').hidden=readOnly||!(fresh&&phase==='CRUISE');
 $('#next-goal').hidden=readOnly||!(fresh&&phase==='LANDED');
 const banner=$('#mission-banner');banner.textContent=fresh?(names[phase]||phase):'실시간 연결 확인 중 · 이전 상태로 비행 여부를 판단하지 마세요';banner.dataset.phase=phase;
 if(fresh&&phase==='CRUISE'&&state.planning?.local_bypass&&state.health?.planning?.state==='ok')
  banner.textContent='전방 Depth 관측 · 단기 우회 중';
 const step=fresh?['TAKEOFF','CRUISE','SCAN','DESCEND','LANDED'].indexOf(phase==='ARRIVE'?'SCAN':phase):-1;
 missionStrip.querySelectorAll('.mission-steps span').forEach((item,index)=>{
  if(index===step)item.setAttribute('aria-current','step');
  else item.removeAttribute('aria-current');
 });
 for(const [source,target] of [['selected','ops-goal'],['alt','ops-alt'],['speed','ops-speed']])
  $('#'+target).textContent=$('#'+source).textContent;
 $('#ops-link').textContent=state.connected?'연결 정상':'연결 확인 중';
 const evidence=state.landing_evidence;
 if(fresh&&evidence&&state.landing_status?.status==='VALID'&&['SCAN','DESCEND'].includes(phase))
  $('#reason').textContent=`지면 ${evidence.ground_height_m.toFixed(2)} m · 반경 ${evidence.footprint_radius_m} m 평탄 영역 · 관측 후보 ${evidence.observed_candidates}개`;
 if(phase!==opsLastPhase&&fresh){opsLastPhase=phase;if(opsAuto)setFlightLayout(['TAKEOFF','CRUISE','ARRIVE','SCAN','DESCEND','LANDED','ABORTED'].includes(phase));}
 if(fresh&&phase==='ABORTED'){
  const targetMissing=(state.events||[]).some(e=>e.phase==='ABORTED'&&e.message.includes('후보 없음'));
  $('#decision').textContent='비행이 중단됐습니다';$('#reason').textContent=(state.mission||'').includes('NO_TRANSLATION_PROGRESS')?'단기 우회 중 이동 진전이 없어 중단했습니다. 장애물 배치를 확인하세요.':(state.mission||'').includes('GLOBAL_REPLAN_FAILED')?'현재 장애물 배치에서 접근 가능한 전체 우회 경로를 찾지 못했습니다.':targetMissing||state.landing_status?.status==='NO_SAFE_TARGET'?'목적지 주변에서 최신 안전 착륙 후보를 확보하지 못했습니다. 시연 초기화 후 다른 목적지를 선택하세요.':'중단 사유는 아래 비행 기록에서 확인하세요. 다시 시작하려면 상단 시연 초기화를 누르세요.';
 }
 if(fresh&&phase==='LANDED'){$('#decision').textContent='착륙 완료했습니다';$('#reason').textContent='현재 위치 '+(state.odom||[]).slice(0,2).map(v=>v.toFixed(1)).join(', ')+'m · 다음 목적지를 선택하거나 시연을 초기화할 수 있습니다.';}
 const plan=state.planning||{},health=state.health||{};
 $('#candidate-info').textContent=health.candidates?.state==='ok'?`전체 ${plan.candidate_count||0} · 표시 ${plan.visualized_candidate_count||0}`:'현재 예측 경로 없음';
 $('#local-label').textContent=health.candidates?.state==='ok'?'회색: 후보 · 빨강: 제외 · 주황/초록: 선택한 두 구간':phase==='LANDED'?'착륙 완료 · 주변 경로 예측 종료':phase==='ABORTED'?'비행 중단 · 오래된 예측 경로 숨김':['ARRIVE','SCAN','DESCEND'].includes(phase)?'착륙 절차 진행 · 주변 경로 예측 종료':'새로운 센서 기반 예측 경로 수신 대기';
 const sig=JSON.stringify([fresh,health.planning?.state,health.chase?.state,plan.control_dt_s,plan.source_received_to_apply_ms,health.odom?.age_s]);
 if(sig!==opsHealthSignature){opsHealthSignature=sig;const age=health.chase?.age_s;$('#flight-metrics').textContent=`위치 ${health.odom?.state==='ok'?'수신 정상':'확인 필요'}  |  영상 갱신 ${Number.isFinite(age)?age.toFixed(1)+'초 전':'대기'}  |  제어 간격 ${health.planning?.state==='ok'&&Number.isFinite(plan.control_dt_s)?(plan.control_dt_s*1000).toFixed(0)+'ms':'—'}  |  센서→계획 적용 ${health.planning?.state==='ok'&&Number.isFinite(plan.source_received_to_apply_ms)?plan.source_received_to_apply_ms.toFixed(0)+'ms':'—'}`;}
 const rows=state.events||[],key=rows.map(r=>r.id).join(',');
 if(key!==opsEventsKey){opsEventsKey=key;const tbody=$('#event-rows'),scroll=opsLog.querySelector('.event-scroll'),atEnd=scroll.scrollHeight-scroll.scrollTop-scroll.clientHeight<45;tbody.replaceChildren();
  for(const row of rows){const tr=document.createElement('tr');for(const txt of [new Date(row.time*1000).toLocaleTimeString('ko-KR',{hour12:false,timeZone:'Asia/Seoul'}),{mission:'비행 단계',landing:'착륙 관측',goal:'목적지',planning:'주변 경로'}[row.kind]||row.kind,row.message]){const td=document.createElement('td');td.textContent=txt;tr.append(td);}tbody.append(tr);}
  if(atEnd)scroll.scrollTop=scroll.scrollHeight;
 }
 $('#log-health').textContent=state.connected?`서버 수신 기록 ${rows.length}건 · 최근 200건 보관`:'연결 끊김 · 기록 갱신 대기';
}
const opsPaint=paint;paint=function(){opsPaint();opsUpdate();};opsUpdate();


