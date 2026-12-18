/* Live world-coordinate isometric view. Navigation only; editing stays on the metric 2D map. */
(function(){
'use strict';
const original=CityMap.draw;
let enabled=false,angle=-.65,tilt=.61,zoom=1,center=null,follow=true,last=null,drag=null;
const map=document.querySelector('#map');
const toggle=document.createElement('button');toggle.id='map-3d-toggle';toggle.textContent='3D 지도';toggle.setAttribute('aria-pressed','false');
document.querySelector('.map-actions').prepend(toggle);
const hint=document.createElement('div');hint.className='iso-hint';hint.textContent='드래그 회전 · Shift + 드래그 이동 · 휠 확대 · 건물 높이 실제 축척';hint.hidden=true;map.parentElement.append(hint);
const style=document.createElement('style');style.textContent='.iso-hint{position:absolute;left:16px;top:14px;padding:8px 12px;border:1px solid #dbe4f0;border-radius:7px;background:#ffffffed;color:#53657c;font-size:11px;pointer-events:none}.iso-active #overview-label,.iso-active .map-help{display:none}body:has(.iso-active) #height-legend{visibility:hidden;height:8px;overflow:hidden;padding:0}#map-3d-toggle[aria-pressed="true"]{background:#e8f0ff;color:#2868cf;border-color:#99b7ea}[data-theme="dark"] .iso-hint{background:#182337ed;color:#b9c9dd;border-color:#33445d}';document.head.append(style);
function mode(on){enabled=on;toggle.setAttribute('aria-pressed',String(on));toggle.textContent=on?'2D 지도로 전환':'3D 지도';hint.hidden=!on;map.parentElement.classList.toggle('iso-active',on);drawMap();}
toggle.onclick=()=>mode(!enabled);
for(const id of ['goal-mode','obstacle-mode','remove-mode'])document.getElementById(id)?.addEventListener('click',()=>{if(enabled)mode(false);});
function height(city,x,y){const t=city.terrain;if(!t||!t.z)return 0;const ix=Math.max(0,Math.min(t.nx-1,Math.round((x-t.x0)/t.step))),iy=Math.max(0,Math.min(t.ny-1,Math.round((y-t.y0)/t.step)));return Number(t.z[iy*t.nx+ix])||0;}
function render(canvas,city,state){
 const w=canvas.clientWidth,h=canvas.clientHeight;if(w<10||h<10)return;
 const d=Math.min(devicePixelRatio||1,2);if(canvas.width!==Math.round(w*d)||canvas.height!==Math.round(h*d)){canvas.width=Math.round(w*d);canvas.height=Math.round(h*d);}
 const c=canvas.getContext('2d');c.setTransform(d,0,0,d,0,0);
 const dark=document.documentElement.dataset.theme==='dark';c.fillStyle=dark?'#111b2b':'#f4f7fc';c.fillRect(0,0,w,h);
 if(!center)center=state.odom?state.odom.slice(0,2):[0,0];if(follow&&state.odom)center=state.odom.slice(0,2);
 const scale=Math.min(w/340,h/210)*zoom,ca=Math.cos(angle),sa=Math.sin(angle),st=Math.sin(tilt),ct=Math.cos(tilt);
 function p(x,y,z=0){const dx=x-center[0],dy=y-center[1];return [w/2+(dx*ca-dy*sa)*scale,h*.60+(dx*sa+dy*ca)*st*scale-z*ct*scale];}
 function poly(points,fill,stroke){c.beginPath();points.forEach((a,i)=>i?c.lineTo(...a):c.moveTo(...a));c.closePath();if(fill){c.fillStyle=fill;c.fill();}if(stroke){c.strokeStyle=stroke;c.lineWidth=.65;c.stroke();}}
 const radius=210/zoom,step=Math.max(25,Math.ceil((210/zoom)/250)*25);const x0=Math.floor((center[0]-radius)/step)*step,y0=Math.floor((center[1]-radius)/step)*step;
 for(let y=y0;y<center[1]+radius;y+=step)for(let x=x0;x<center[0]+radius;x+=step){const pts=[[x,y],[x+step,y],[x+step,y+step],[x,y+step]];const z=height(city,x+12,y+12);poly(pts.map(q=>p(q[0],q[1],height(city,...q))),dark?(z>25?'#1d302e':'#192637'):(z>25?'#e7efea':'#edf3fa'),dark?'#26374a':'#d8e3f0');}
 // Roads and bridge use the original world footprints with sampled terrain elevation.
 for(const [key,color] of [['water',dark?'#214657':'#c9e5ef'],['street',dark?'#253447':'#e0e6ee'],['arterial',dark?'#2c3b50':'#d8e0ea'],['park',dark?'#263e35':'#dcebdd']])for(const q of window.StreetMapLayers?.[key]||[]){if(!q.length||Math.abs(q[0][0]-center[0])>radius+70||Math.abs(q[0][1]-center[1])>radius+70)continue;poly(q.map(v=>p(v[0],v[1],height(city,...v)+.12)),color);}
 const faces=[];
 function block(q,base,top,roof,side){if(!q||q.length<3)return;for(let i=0;i<q.length;i++){const a=q[i],b=q[(i+1)%q.length];faces.push({depth:((a[0]+b[0])/2-center[0])*sa+((a[1]+b[1])/2-center[1])*ca,points:[p(...a,base),p(...b,base),p(...b,top),p(...a,top)],fill:i%2?side:roof});}faces.push({depth:q.reduce((s,v)=>s+(v[0]-center[0])*sa+(v[1]-center[1])*ca,0)/q.length+.1,points:q.map(v=>p(...v,top)),fill:roof});}
 const cruise=state.route?.cruise_altitude_m??22;
 for(const f of city.features||[]){const q=f.polygon;if(!q?.length)continue;const x=q.reduce((s,v)=>s+v[0],0)/q.length,y=q.reduce((s,v)=>s+v[1],0)/q.length;if(Math.abs(x-center[0])>radius||Math.abs(y-center[1])>radius)continue;
 if(/forest|trees/.test(f.name)){const v=p(x,y,f.z_min||0);c.fillStyle=dark?'#527469':'#b8d2c2';c.beginPath();c.arc(...v,Math.max(1,scale*1.4),0,Math.PI*2);c.fill();continue;}
 if(f.kind==='mesh_convex_footprint'&&!/^campus_.*(hall|tower)/.test(f.name))continue;
 const base=f.z_min||0,top=f.z_max||0;if(top-base<1)continue;
 const high=top>cruise;block(q,base,top,high?(dark?'#a96f79':'#e7bdc2'):(dark?'#627da3':'#cfdef1'),high?(dark?'#784f60':'#cda3ae'):(dark?'#3c5579':'#b8cce5'));
 }
 for(const o of state.obstacles||[]){const dx=o.width/2,dy=(o.depth||o.width)/2;block([[o.x-dx,o.y-dy],[o.x+dx,o.y-dy],[o.x+dx,o.y+dy],[o.x-dx,o.y+dy]],o.ground_z||0,(o.ground_z||0)+o.height,'#ed7c86','#c94f60');}
 faces.sort((a,b)=>a.depth-b.depth);for(const f of faces)poly(f.points,f.fill,dark?'#ffffff09':'#ffffff38');
 function line(arr,color,width,dash=[],z){if(!arr?.length)return;c.beginPath();arr.forEach((v,i)=>{const a=p(v[0],v[1],z??v[2]??cruise);i?c.lineTo(...a):c.moveTo(...a);});c.strokeStyle=color;c.lineWidth=width;c.lineJoin='round';c.lineCap='round';c.setLineDash(dash);c.stroke();c.setLineDash([]);}
 line(state.route?.waypoints_xy,'#8493aa',1.5,[5,5],cruise);line(state.trajectory,'#4384f5',3);
 if(state.health?.candidates?.state==='ok')for(const group of state.candidates||[])for(const seg of group.segments||[])line(seg,group.blocked?'#d2606660':'#7893b055',.7,[],state.odom?.[2]??cruise);
 if(state.health?.selected_path?.state==='ok'){const a=state.selected_path||[],n=Math.round((state.planning?.prediction_segment_sec||.5)*30);line(a.slice(0,n+1),'#f1ad46',3);line(a.slice(n),'#2eac99',3);}
 if(state.odom){const [x,y,z]=state.odom,v=p(x,y,z),g=p(x,y,height(city,x,y));c.strokeStyle='#7c9aca70';c.setLineDash([3,4]);c.beginPath();c.moveTo(...v);c.lineTo(...g);c.stroke();c.setLineDash([]);c.fillStyle='#4384f5';c.strokeStyle='#4384f5';c.lineWidth=2;c.beginPath();c.moveTo(v[0]-11,v[1]-9);c.lineTo(v[0]+11,v[1]+9);c.moveTo(v[0]+11,v[1]-9);c.lineTo(v[0]-11,v[1]+9);c.stroke();for(const [a,b] of [[-11,-9],[11,9],[11,-9],[-11,9]]){c.beginPath();c.arc(v[0]+a,v[1]+b,6,0,7);c.stroke();}c.fillRect(v[0]-5,v[1]-4,10,8);c.font='600 11px "Pretendard Variable", LocalKR, sans-serif';c.fillStyle=dark?'#dbe8fb':'#405b7e';c.fillText(`${state.connected?'기체':'마지막 위치'} · ${z.toFixed(1)} m`,v[0]+20,v[1]-12);}
 for(const o of state.obstacles||[]){const v=p(o.x,o.y,(o.ground_z||0)+o.height);c.fillStyle='#cd5262';c.font='600 11px "Pretendard Variable", LocalKR, sans-serif';c.fillText(`${o.height} m`,v[0]+6,v[1]-6);}
 if(state.target&&['SCAN','DESCEND','LANDED'].includes((state.mission||'').split(' ')[0])){const a=p(...state.target);c.strokeStyle='#25a38c';c.lineWidth=2;c.beginPath();c.ellipse(a[0],a[1],12,6,0,0,7);c.stroke();}
 c.font='11px "Pretendard Variable", LocalKR, sans-serif';c.fillStyle=dark?'#b5c6df':'#677d99';c.fillText('청색 · 실제 궤적    점선 · 최초 A*    적색 · 순항 고도보다 높은 건물',16,h-14);
 last={scale,ca,sa,st};
}
CityMap.draw=function(canvas,city,state,local,...rest){if(canvas===map&&enabled)return render(canvas,city,state);return original(canvas,city,state,local,...rest);};
map.addEventListener('pointerdown',e=>{if(!enabled)return;e.stopImmediatePropagation();map.setPointerCapture(e.pointerId);drag={x:e.clientX,y:e.clientY,angle,tilt,center:[...center],shift:e.shiftKey};},true);
map.addEventListener('pointermove',e=>{if(!enabled)return;e.stopImmediatePropagation();if(!drag)return;const dx=e.clientX-drag.x,dy=e.clientY-drag.y;if(drag.shift&&last){follow=false;const a=dx/last.scale,b=dy/(last.scale*last.st);center=[drag.center[0]-a*last.ca-b*last.sa,drag.center[1]+a*last.sa-b*last.ca];}else{angle=drag.angle+dx*.007;tilt=Math.max(.30,Math.min(1.15,drag.tilt+dy*.004));}drawMap();},true);
for(const n of ['pointerup','pointercancel'])map.addEventListener(n,e=>{if(!enabled)return;e.stopImmediatePropagation();drag=null;},true);
map.addEventListener('wheel',e=>{if(!enabled)return;e.preventDefault();e.stopImmediatePropagation();zoom=Math.max(.18,Math.min(9,zoom*Math.exp(-e.deltaY*.0015)));drawMap();},{capture:true,passive:false});
for(const [id,factor] of [['zoom-in',1.25],['zoom-out',.8]])document.getElementById(id).addEventListener('click',e=>{if(!enabled)return;e.stopImmediatePropagation();zoom=Math.max(.18,Math.min(9,zoom*factor));drawMap();},true);
document.getElementById('reset-map').addEventListener('click',e=>{if(!enabled)return;e.stopImmediatePropagation();zoom=1;angle=-.65;tilt=.61;follow=true;drawMap();},true);
document.getElementById('follow-mode').addEventListener('click',()=>{if(enabled){follow=true;drawMap();}});
document.getElementById('overview-mode').addEventListener('click',()=>{if(enabled){follow=false;const b=city.mission_bounds||city.bounds;if(b){center=[(b[0]+b[2])/2,(b[1]+b[3])/2];zoom=Math.max(.18,240/Math.max(b[2]-b[0],b[3]-b[1]));}drawMap();}});
})();
