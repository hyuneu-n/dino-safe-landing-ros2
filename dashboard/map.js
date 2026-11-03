/* Metric world-XY transforms shared by both maps and placement hit testing. */
(function(root){
'use strict';
function view(bounds,width,height,pad=24){const [x0,y0,x1,y1]=bounds;const scale=Math.min((width-2*pad)/(x1-x0),(height-2*pad)/(y1-y0));return {scale,width,height,cx:(x0+x1)/2,cy:(y0+y1)/2};}
function project(p,v){return [v.width/2+(p[0]-v.cx)*v.scale,v.height/2-(p[1]-v.cy)*v.scale];}
function unproject(p,v){return [v.cx+(p[0]-v.width/2)/v.scale,v.cy-(p[1]-v.height/2)/v.scale];}
function inside(p,polygon){let yes=false;for(let i=0,j=polygon.length-1;i<polygon.length;j=i++){const a=polygon[i],b=polygon[j];if((a[1]>p[1])!==(b[1]>p[1])&&p[0]<(b[0]-a[0])*(p[1]-a[1])/(b[1]-a[1])+a[0])yes=!yes;}return yes;}
function draw(canvas,city,state,local=false,overview=false,viewport=null){
 const dark=typeof document!=='undefined'&&document.documentElement.dataset.theme==='dark';
 const colors={'#ffffff':'#202326','#25364a':'#dce1e6','#e6e9ed':'#30363b','#64748b':'#9ba9b5','#f3f5f7':'#282d32','#d5dce3':'#45525e','#eef1f4':'#333c43','#8c99a7':'#6c7d8a','#657487':'#8c9cab','#40566d':'#bac7d1','#475569':'#a9b8c6','#1872cf':'#61a8e7','#5f718b80':'#a2b4c780','#cf7900':'#e7ad57','#008d65':'#5cbe9c','#82632e':'#c5ad7d','#c46b00':'#edb46e','#247c49':'#68c593','#3c5269':'#b2bfcb'};
 const palette=c=>dark?(colors[c]||c):c;
 const width=canvas.clientWidth,height=canvas.clientHeight,dpr=devicePixelRatio||1;
 if(!width||!height)return null;
 if(canvas.width!==Math.round(width*dpr)||canvas.height!==Math.round(height*dpr)){canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);}
 const ctx=canvas.getContext('2d');ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,width,height);ctx.fillStyle=palette('#ffffff');ctx.fillRect(0,0,width,height);
 const position=state.odom||[0,0];const b=local?[position[0]-25,position[1]-25,position[0]+25,position[1]+25]:(overview?[...(city.bounds||city.mission_bounds||[-280,-160,450,450])]:[...(city.mission_bounds||city.bounds||[-280,-160,450,450])]);let v=view(b,width,height);if(viewport){v={...v,...viewport};b[0]=v.cx-width/2/v.scale;b[1]=v.cy-height/2/v.scale;b[2]=v.cx+width/2/v.scale;b[3]=v.cy+height/2/v.scale;}canvas.mapView=v;
 function line(points,color,width=1,dash=[]){if(points.length<2)return;ctx.beginPath();points.forEach((p,i)=>{const q=project(p,v);i?ctx.lineTo(...q):ctx.moveTo(...q)});ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dash);ctx.stroke();ctx.setLineDash([]);}
 function dot(p,color,r=4,label=''){const q=project(p,v);ctx.beginPath();ctx.arc(...q,r,0,Math.PI*2);ctx.fillStyle=color;ctx.fill();if(label){ctx.font='10px "LocalKR", sans-serif';ctx.fillStyle=palette('#25364a');ctx.fillText(label,q[0]+7,q[1]-6);}}
 ctx.save();ctx.beginPath();ctx.rect(0,0,width,height);ctx.clip();
 if(city.terrain&&typeof window!=='undefined'&&window.terrainVisible!==false){
  const t=city.terrain,step=t.step;ctx.save();
  for(let j=0;j<t.ny-1;j++)for(let i=0;i<t.nx-1;i++){const z=t.z[j*t.nx+i];if(z===null)continue;const x=t.x0+i*step,y=t.y0+j*step;if(x+step<b[0]||x>b[2]||y+step<b[1]||y>b[3])continue;const q=project([x,y+step],v),level=Math.max(0,Math.min(1,z/160));ctx.fillStyle=dark?`rgba(118,153,133,${.04+level*.15})`:`rgba(${Math.round(178+level*29)},${Math.round(201-level*24)},${Math.round(180-level*52)},${.14+level*.12})`;ctx.fillRect(q[0],q[1],step*v.scale+.2,step*v.scale+.2);}
  for(const path of t.contours||[])line(path.points,dark?'#8da99535':'#80947a40',.65);
  ctx.restore();
 }
 const grid=local?10:100;ctx.font='9px "LocalKR", sans-serif';
 for(let x=Math.ceil(b[0]/grid)*grid;x<=b[2];x+=grid){line([[x,b[1]],[x,b[3]]],palette('#e6e9ed'));const q=project([x,b[1]],v);ctx.fillStyle=palette('#64748b');ctx.fillText(String(x),q[0]+2,height-7);}
 for(let y=Math.ceil(b[1]/grid)*grid;y<=b[3];y+=grid){line([[b[0],y],[b[2],y]],palette('#e6e9ed'));const q=project([b[0],y],v);ctx.fillStyle=palette('#64748b');ctx.fillText(String(y),4,q[1]-2);}
 for(const f of city.features||[]){const poly=f.polygon;if(poly.every(p=>p[0]<b[0])||poly.every(p=>p[0]>b[2])||poly.every(p=>p[1]<b[1])||poly.every(p=>p[1]>b[3]))continue;ctx.beginPath();poly.forEach((p,i)=>{const q=project(p,v);i?ctx.lineTo(...q):ctx.moveTo(...q)});ctx.closePath();ctx.fillStyle=f.kind==='mesh_convex_footprint'?palette('#f3f5f7'):f.cruise_blocking?palette('#d5dce3'):palette('#eef1f4');if(f.name!=='regional_terrain')ctx.fill();ctx.strokeStyle=f.kind==='mesh_convex_footprint'?palette('#8c99a7'):f.cruise_blocking?palette('#657487'):palette('#8c99a7');ctx.lineWidth=1.0;ctx.stroke();for(const slice of f.cruise_polygons||[]){ctx.beginPath();slice.forEach((p,i)=>{const q=project(p,v);i?ctx.lineTo(...q):ctx.moveTo(...q)});ctx.closePath();ctx.fillStyle=palette('#d5dce3');ctx.fill();ctx.strokeStyle=palette('#657487');ctx.lineWidth=.5;ctx.stroke();}if(local&&f.cruise_blocking){const q=project(poly[0],v);ctx.fillStyle=palette('#40566d');ctx.font='9px "LocalKR", sans-serif';ctx.fillText(`${f.z_max.toFixed(0)}m`,q[0]+2,q[1]-3);}}
 if(local&&state.costmap&&state.health?.costmap?.state==='ok'){
  const m=state.costmap;ctx.save();const o=project(m.origin,v);ctx.translate(...o);ctx.rotate(-m.yaw);const sz=m.resolution*v.scale;
  for(let row=0;row<m.height;row++)for(let col=0;col<m.width;col++){const val=m.data[row*m.width+col];ctx.fillStyle=val<0?palette('#b4bdc530'):val>=100?palette('#d94c4166'):palette('#16956f14');ctx.fillRect(col*sz,-(row+1)*sz,sz+.15,sz+.15);}ctx.restore();
 }
 line(state.route?.waypoints_xy||[],palette('#475569'),local?2:1.8,[6,4]);
 line(state.trajectory||[],palette('#1872cf'),local?2.4:2.2);
 if(local&&state.health?.candidates?.state==='ok')for(const group of state.candidates||[])for(const seg of group.segments||[])line(seg,group.blocked?palette('#cf403844'):palette('#5f718b80'),.8);
 if(local&&state.health?.selected_path?.state==='ok'){
  const path=state.selected_path||[];const split=Math.round((state.planning?.prediction_segment_sec||.5)/(1/30));
  line(path.slice(0,split+1),palette('#cf7900'),3.5);line(path.slice(split),palette('#008d65'),3.5,[5,3]);
 }
 for(const obstacle of state.obstacles||[]){const p=project([obstacle.x,obstacle.y],v),size=obstacle.width*v.scale;ctx.strokeStyle=palette('#c93e36');ctx.fillStyle=palette('#c93e36');if(obstacle.status==='active')ctx.fillRect(p[0]-size/2,p[1]-size/2,size,size);else ctx.strokeRect(p[0]-size/2,p[1]-size/2,size,size);}
 if(!local){for(const mark of city.landmarks||[]){if(!['campus_delivery','mcdonalds_delivery','subway_delivery','civic_plaza'].includes(mark.id))continue;dot([mark.x,mark.y],palette('#82632e'),3,mark.id==='campus_delivery'?'서경대학교':mark.id==='mcdonalds_delivery'?'맥도날드':mark.id==='subway_delivery'?'써브웨이':'도심 광장');}}
 if(state.selected_destination){const d=state.selected_destination;dot([d.x,d.y],palette('#c46b00'),4);}
 if(local&&state.planning?.goal_world&&state.health?.planning?.state==='ok'){const p=project(state.planning.goal_world,v);ctx.strokeStyle=palette('#475569');ctx.beginPath();ctx.arc(...p,6,0,7);ctx.stroke();}
 if(state.odom){dot(state.odom,state.connected?palette('#247c49'):palette('#718096'),local?5:4);if(local){const yaw=state.motion?.yaw_rad||0;line([state.odom,[state.odom[0]+2*Math.cos(yaw),state.odom[1]+2*Math.sin(yaw)]],palette('#247c49'),2);}}
 if(local&&state.setpoint&&state.health?.setpoint?.state==='ok'){const p=project(state.setpoint,v);ctx.strokeStyle=palette('#ad3186');ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(p[0]-6,p[1]);ctx.lineTo(p[0]+6,p[1]);ctx.moveTo(p[0],p[1]-6);ctx.lineTo(p[0],p[1]+6);ctx.stroke();}
 ctx.restore();ctx.fillStyle=palette('#3c5269');ctx.font='10px "LocalKR", sans-serif';ctx.fillText('N ↑',width-36,18);
 const scaleMeters=local?10:100,px=scaleMeters*v.scale;ctx.strokeStyle=palette('#3c5269');ctx.beginPath();ctx.moveTo(width-24-px,height-22);ctx.lineTo(width-24,height-22);ctx.stroke();ctx.fillText(`${scaleMeters}m`,width-24-px,height-27);
 return v;
}
const api={view,project,unproject,inside,draw};if(typeof module!=='undefined')module.exports=api;root.CityMap=api;
})(typeof window!=='undefined'?window:globalThis);
