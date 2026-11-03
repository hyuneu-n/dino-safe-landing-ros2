/* Metric world-XY transforms shared by both maps and placement hit testing. */
(function(root){
'use strict';
function view(bounds,width,height,pad=24){const [x0,y0,x1,y1]=bounds;const scale=Math.min((width-2*pad)/(x1-x0),(height-2*pad)/(y1-y0));return {scale,width,height,cx:(x0+x1)/2,cy:(y0+y1)/2};}
function project(p,v){return [v.width/2+(p[0]-v.cx)*v.scale,v.height/2-(p[1]-v.cy)*v.scale];}
function unproject(p,v){return [v.cx+(p[0]-v.width/2)/v.scale,v.cy-(p[1]-v.height/2)/v.scale];}
function inside(p,polygon){let yes=false;for(let i=0,j=polygon.length-1;i<polygon.length;j=i++){const a=polygon[i],b=polygon[j];if((a[1]>p[1])!==(b[1]>p[1])&&p[0]<(b[0]-a[0])*(p[1]-a[1])/(b[1]-a[1])+a[0])yes=!yes;}return yes;}
function draw(canvas,city,state,local=false,overview=false){
 const width=canvas.clientWidth,height=canvas.clientHeight,dpr=devicePixelRatio||1;
 if(!width||!height)return null;
 if(canvas.width!==Math.round(width*dpr)||canvas.height!==Math.round(height*dpr)){canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);}
 const ctx=canvas.getContext('2d');ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,width,height);ctx.fillStyle='#ffffff';ctx.fillRect(0,0,width,height);
 const position=state.odom||[0,0];const b=local?[position[0]-25,position[1]-25,position[0]+25,position[1]+25]:(overview?city.bounds:city.mission_bounds||city.bounds)||[-280,-160,450,450];const v=view(b,width,height);canvas.mapView=v;
 function line(points,color,width=1,dash=[]){if(points.length<2)return;ctx.beginPath();points.forEach((p,i)=>{const q=project(p,v);i?ctx.lineTo(...q):ctx.moveTo(...q)});ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dash);ctx.stroke();ctx.setLineDash([]);}
 function dot(p,color,r=4,label=''){const q=project(p,v);ctx.beginPath();ctx.arc(...q,r,0,Math.PI*2);ctx.fillStyle=color;ctx.fill();if(label){ctx.font='12px "Noto Sans KR", sans-serif';ctx.fillStyle='#202a35';ctx.fillText(label,q[0]+7,q[1]-6);}}
 ctx.save();ctx.beginPath();ctx.rect(0,0,width,height);ctx.clip();
 const grid=local?10:100;ctx.font='11px "Noto Sans KR", sans-serif';
 for(let x=Math.ceil(b[0]/grid)*grid;x<=b[2];x+=grid){line([[x,b[1]],[x,b[3]]],'#e0e5eb');const q=project([x,b[1]],v);ctx.fillStyle='#4b5563';ctx.fillText(String(x),q[0]+2,height-7);}
 for(let y=Math.ceil(b[1]/grid)*grid;y<=b[3];y+=grid){line([[b[0],y],[b[2],y]],'#e0e5eb');const q=project([b[0],y],v);ctx.fillStyle='#4b5563';ctx.fillText(String(y),4,q[1]-2);}
 for(const f of city.features||[]){const poly=f.polygon;if(poly.every(p=>p[0]<b[0])||poly.every(p=>p[0]>b[2])||poly.every(p=>p[1]<b[1])||poly.every(p=>p[1]>b[3]))continue;ctx.beginPath();poly.forEach((p,i)=>{const q=project(p,v);i?ctx.lineTo(...q):ctx.moveTo(...q)});ctx.closePath();ctx.fillStyle=f.kind==='mesh_convex_footprint'?'#f1f4f7':f.cruise_blocking?'#c9d0d8':'#edf0f3';if(f.name!=='regional_terrain')ctx.fill();ctx.strokeStyle=f.kind==='mesh_convex_footprint'?'#85909c':f.cruise_blocking?'#525e6b':'#85909c';ctx.lineWidth=1.15;ctx.stroke();for(const slice of f.cruise_polygons||[]){ctx.beginPath();slice.forEach((p,i)=>{const q=project(p,v);i?ctx.lineTo(...q):ctx.moveTo(...q)});ctx.closePath();ctx.fillStyle='#c9d0d8';ctx.fill();ctx.strokeStyle='#525e6b';ctx.lineWidth=.8;ctx.stroke();}if(local&&f.cruise_blocking){const q=project(poly[0],v);ctx.fillStyle='#374151';ctx.font='11px "Noto Sans KR", sans-serif';ctx.fillText(`${f.z_max.toFixed(0)}m`,q[0]+2,q[1]-3);}}
 if(local&&state.costmap&&state.health?.costmap?.state==='ok'){
  const m=state.costmap;ctx.save();const o=project(m.origin,v);ctx.translate(...o);ctx.rotate(-m.yaw);const sz=m.resolution*v.scale;
  for(let row=0;row<m.height;row++)for(let col=0;col<m.width;col++){const val=m.data[row*m.width+col];ctx.fillStyle=val<0?'#c2cbd633':val>=100?'#d92d2080':'#16856b12';ctx.fillRect(col*sz,-(row+1)*sz,sz+.15,sz+.15);}ctx.restore();
 }
 line(state.route?.waypoints_xy||[],'#404b5a',local?2:1.8,[6,4]);
 line(state.trajectory||[],'#0065c9',local?2.4:2.2);
 if(local&&state.health?.candidates?.state==='ok')for(const group of state.candidates||[])for(const seg of group.segments||[])line(seg,group.blocked?'#bb222255':'#52647888',1.2);
 if(local&&state.health?.selected_path?.state==='ok'){
  const path=state.selected_path||[];const split=Math.round((state.planning?.prediction_segment_sec||.5)/(1/30));
  line(path.slice(0,split+1),'#ce7600',3.5);line(path.slice(split),'#008460',3.5,[5,3]);
 }
 for(const obstacle of state.obstacles||[]){const p=project([obstacle.x,obstacle.y],v),size=obstacle.width*v.scale;ctx.strokeStyle='#c62828';ctx.fillStyle='#c62828';if(obstacle.status==='active')ctx.fillRect(p[0]-size/2,p[1]-size/2,size,size);else ctx.strokeRect(p[0]-size/2,p[1]-size/2,size,size);}
 if(!local){for(const mark of city.landmarks||[]){if(!['campus_delivery','mcdonalds_delivery','subway_delivery','civic_plaza'].includes(mark.id))continue;dot([mark.x,mark.y],'#64502a',3,mark.id==='campus_delivery'?'서경대학교':mark.id==='mcdonalds_delivery'?'맥도날드':mark.id==='subway_delivery'?'써브웨이':'도심 광장');}}
 if(state.selected_destination){const d=state.selected_destination;dot([d.x,d.y],'#b15e00',4);}
 if(local&&state.planning?.goal_world&&state.health?.planning?.state==='ok'){const p=project(state.planning.goal_world,v);ctx.strokeStyle='#404b5a';ctx.beginPath();ctx.arc(...p,6,0,7);ctx.stroke();}
 if(state.odom){dot(state.odom,state.connected?'#1d7934':'#606c78',local?5:4);if(local){const yaw=state.motion?.yaw_rad||0;line([state.odom,[state.odom[0]+2*Math.cos(yaw),state.odom[1]+2*Math.sin(yaw)]],'#1d7934',2);}}
 if(local&&state.setpoint&&state.health?.setpoint?.state==='ok'){const p=project(state.setpoint,v);ctx.strokeStyle='#a62c8c';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(p[0]-6,p[1]);ctx.lineTo(p[0]+6,p[1]);ctx.moveTo(p[0],p[1]-6);ctx.lineTo(p[0],p[1]+6);ctx.stroke();}
 ctx.restore();ctx.fillStyle='#334155';ctx.font='12px "Noto Sans KR", sans-serif';ctx.fillText('N ↑',width-36,18);
 const scaleMeters=local?10:100,px=scaleMeters*v.scale;ctx.strokeStyle='#334155';ctx.beginPath();ctx.moveTo(width-24-px,height-22);ctx.lineTo(width-24,height-22);ctx.stroke();ctx.fillText(`${scaleMeters}m`,width-24-px,height-27);
 return v;
}
const api={view,project,unproject,inside,draw};if(typeof module!=='undefined')module.exports=api;root.CityMap=api;
})(typeof window!=='undefined'?window:globalThis);
