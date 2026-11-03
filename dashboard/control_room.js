'use strict';
let analysisCamera='landing',analysisAutomatic=true,analysisPending=false,analysisVersion=0,lastAnalysisPhase='';
function selectAnalysis(name,manual=false){analysisCamera=name;if(manual)analysisAutomatic=false;analysisVersion++;analysisPending=false;document.querySelectorAll('[data-analysis]').forEach(b=>b.classList.toggle('active',b.dataset.analysis===name));$('#analysis-auto').setAttribute('aria-pressed',String(analysisAutomatic));$('#analysis-note').textContent=name==='pca'?'DINOv2 특징의 PCA 색상 시각화 · 색상 자체는 안전 판정이 아닙니다':name==='raw'?'하방 카메라 원본 · 관측 시각 기준':'하방 관측의 착륙 후보·제외 영역과 선택 지점';$('#analysis-image').classList.add('hidden');updateAnalysis();}
function updateAnalysis(){
 const phase=(state.mission||'').split(' ')[0],landing=['ARRIVE','SCAN','DESCEND'].includes(phase);
 document.querySelector('.analysis-panel').classList.toggle('attention',landing);
 if(phase!==lastAnalysisPhase){lastAnalysisPhase=phase;if(analysisAutomatic&&landing&&analysisCamera!=='landing'){selectAnalysis('landing');return;}}
 const el=$('#analysis-image'),empty=$('#analysis-empty'),badge=$('#analysis-state');
 if(!state.connected||state.health?.[analysisCamera]?.state!=='ok'){el.classList.add('hidden');empty.hidden=false;badge.textContent='最新 영상 대기'.replace('最新','최신');return;}
 if(analysisPending)return;analysisPending=true;const version=analysisVersion,name=analysisCamera,next=new Image();
 next.onload=()=>{if(version!==analysisVersion)return;analysisPending=false;if(!state.connected||state.health?.[name]?.state!=='ok')return;el.src=next.src;el.classList.remove('hidden');empty.hidden=true;badge.textContent='실시간 · '+(name==='pca'?'PCA':name==='raw'?'원본':'착륙 판정');};
 next.onerror=()=>{if(version!==analysisVersion)return;analysisPending=false;el.classList.add('hidden');empty.hidden=false;badge.textContent='영상 수신 확인';};
 next.src=`/api/${name}.jpg?t=${Date.now()}`;
}
document.querySelectorAll('[data-analysis]').forEach(b=>b.onclick=()=>selectAnalysis(b.dataset.analysis,true));
$('#analysis-auto').onclick=()=>{analysisAutomatic=!analysisAutomatic;$('#analysis-auto').setAttribute('aria-pressed',String(analysisAutomatic));if(analysisAutomatic)selectAnalysis('landing');};
document.querySelectorAll('[data-expand]').forEach(b=>b.onclick=()=>{const panel=document.querySelector('.'+b.dataset.expand),expanded=panel.classList.contains('expanded');document.querySelectorAll('.panel.expanded').forEach(p=>p.classList.remove('expanded'));document.querySelectorAll('[data-expand]').forEach(x=>x.textContent='확대');if(!expanded){panel.classList.add('expanded');b.textContent='복원';}requestAnimationFrame(drawMap);});
addEventListener('keydown',e=>{if(e.key==='Escape'){document.querySelectorAll('.panel.expanded').forEach(p=>p.classList.remove('expanded'));document.querySelectorAll('[data-expand]').forEach(b=>b.textContent='확대');drawMap();}});
document.querySelectorAll('[data-preset]').forEach(b=>b.onclick=()=>{const pillar=b.dataset.preset==='pillar';$('#obstacle-width').value=pillar?2:3;$('#obstacle-depth').value=pillar?2:3;$('#obstacle-height').value=pillar?12:3;document.querySelectorAll('[data-preset]').forEach(x=>x.setAttribute('aria-pressed',String(x===b)));setTool('obstacle');statusText((pillar?'기둥':'박스')+'를 놓을 위치를 지도에서 선택하세요.');});
setInterval(updateAnalysis,150);selectAnalysis('landing');

function applyTheme(theme){document.documentElement.dataset.theme=theme;const dark=theme==='dark';$('#theme-toggle').textContent=dark?'라이트 모드':'다크 모드';$('#theme-toggle').setAttribute('aria-pressed',String(dark));try{localStorage.setItem('control-room-theme',theme);}catch{}drawMap();}
$('#theme-toggle').onclick=()=>applyTheme(document.documentElement.dataset.theme==='dark'?'light':'dark');
let savedTheme='light';try{savedTheme=localStorage.getItem('control-room-theme')||'light';}catch{}applyTheme(savedTheme==='dark'?'dark':'light');
