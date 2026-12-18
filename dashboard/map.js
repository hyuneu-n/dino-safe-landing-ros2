/* Metric world-XY transforms shared by both maps and placement hit testing. */
(function(root){
'use strict';
function view(bounds,width,height,pad=24){const [x0,y0,x1,y1]=bounds;const scale=Math.min((width-2*pad)/(x1-x0),(height-2*pad)/(y1-y0));return {scale,width,height,cx:(x0+x1)/2,cy:(y0+y1)/2};}
function project(p,v){return [v.width/2+(p[0]-v.cx)*v.scale,v.height/2-(p[1]-v.cy)*v.scale];}
function unproject(p,v){return [v.cx+(p[0]-v.width/2)/v.scale,v.cy-(p[1]-v.height/2)/v.scale];}
function inside(p,polygon){let yes=false;for(let i=0,j=polygon.length-1;i<polygon.length;j=i++){const a=polygon[i],b=polygon[j];if((a[1]>p[1])!==(b[1]>p[1])&&p[0]<(b[0]-a[0])*(p[1]-a[1])/(b[1]-a[1])+a[0])yes=!yes;}return yes;}
const roofRamp=[
 [-22,[142,167,188]],[-10,[174,193,206]],[0,[219,210,193]],
 [15,[238,166,108]],[30,[211,103,83]],[50,[157,55,66]],
];
function roofColor(top,cruise){
 const delta=top-cruise;
 const upper=roofRamp.findIndex(([z])=>delta<z);
 if(upper<=0)return `rgb(${roofRamp[upper===0?0:roofRamp.length-1][1].join(',')})`;
 const [low,a]=roofRamp[upper-1], [high,b]=roofRamp[upper];
 const t=(delta-low)/(high-low);
 return `rgb(${a.map((channel,i)=>Math.round(channel+(b[i]-channel)*t)).join(',')})`;
}
const forestPaths=new WeakMap();
function isTree(feature){
 return feature.name==='mountain_forest'||feature.name==='south_bank_trees';
}
function forestPath(city){
 if(forestPaths.has(city))return forestPaths.get(city);
 const path=new Path2D();
 for(const f of city.features||[]){
  if(!isTree(f))continue;
  const radius=f.name==='mountain_forest'?36:13;
  const x=f.polygon.reduce((sum,p)=>sum+p[0],0)/f.polygon.length;
  const y=f.polygon.reduce((sum,p)=>sum+p[1],0)/f.polygon.length;
  path.moveTo(x+radius,y);
  path.arc(x,y,radius,0,2*Math.PI);
 }
 forestPaths.set(city,path);
 return path;
}
const urbanPaths=new WeakMap();
let bridgePath;
const mapLayerPaths=new Map();
function fillMapLayer(ctx,name,color){
 if(!mapLayerPaths.has(name)){
  const path=new Path2D();
  for(const face of window.StreetMapLayers?.[name]||[])addMapFace(path,face);
  mapLayerPaths.set(name,path);
 }
 ctx.fillStyle=color;
 ctx.fill(mapLayerPaths.get(name));
}
function addMapFace(path,points){
 path.moveTo(...points[0]);
 for(const p of points.slice(1))path.lineTo(...p);
 path.closePath();
}
function drawBuiltArea(ctx,city,dark){
 if(!urbanPaths.has(city)){
  const streets=new Path2D();
  for(const f of city.features||[]){
   if(/^(downtown_streets|freight_streets_yards|town_gardens_streets)$/.test(f.name))
    addMapFace(streets,f.polygon);
  }
  urbanPaths.set(city,streets);
 }
 const streets=urbanPaths.get(city);
 ctx.fillStyle=ctx.strokeStyle=dark?'#393632':'#e8e1d5';
 ctx.lineJoin='round';ctx.lineWidth=14;ctx.stroke(streets);ctx.fill(streets);
 fillMapLayer(ctx,'water',dark?'#335e72':'#9ed8e9');
 fillMapLayer(ctx,'park',dark?'#3b5e4c':'#c3e5cc');
 fillMapLayer(ctx,'walk',dark?'#69695f':'#d3cdbd');
 fillMapLayer(ctx,'street',dark?'#525b63':'#d2dce2');
 fillMapLayer(ctx,'arterial',dark?'#637987':'#91a9bb');
 if(!bridgePath){
  bridgePath=new Path2D();
  for(const triangle of window.BridgeDeck||[])addMapFace(bridgePath,triangle);
 }
 ctx.fillStyle=dark?'#677e91':'#819bae';ctx.fill(bridgePath);
}
function draw(canvas,city,state,local=false,overview=false,viewport=null){
 const dark=typeof document!=='undefined'&&document.documentElement.dataset.theme==='dark';
 const colors={'#ffffff':'#202326','#25364a':'#dce1e6','#e6e9ed':'#30363b','#64748b':'#9ba9b5','#f3f5f7':'#282d32','#d5dce3':'#45525e','#eef1f4':'#333c43','#8c99a7':'#6c7d8a','#657487':'#8c9cab','#40566d':'#bac7d1','#475569':'#a9b8c6','#1872cf':'#61a8e7','#5f718b80':'#a2b4c780','#cf7900':'#e7ad57','#008d65':'#5cbe9c','#82632e':'#c5ad7d','#c46b00':'#edb46e','#247c49':'#68c593','#3c5269':'#b2bfcb'};
 const palette=c=>dark?(colors[c]||c):c;
 const width=canvas.clientWidth,height=canvas.clientHeight,dpr=devicePixelRatio||1;
 if(!width||!height)return null;
 if(canvas.width!==Math.round(width*dpr)||canvas.height!==Math.round(height*dpr)){canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);}
 const ctx=canvas.getContext('2d');ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,width,height);ctx.fillStyle=palette('#ffffff');ctx.fillRect(0,0,width,height);
 const cruise=city.cruise_altitude_m;
 const hasCruise=Number.isFinite(cruise);
 const heightLegend=typeof document!=='undefined'&&document.getElementById('height-legend');
 if(heightLegend&&hasCruise&&heightLegend.dataset.cruise!==String(cruise)){
  heightLegend.dataset.cruise=String(cruise);
  const title=document.createElement('strong');
  title.textContent=`건물 상단 고도 · 순항 ${cruise}m 대비`;
  const scale=document.createElement('div');
  scale.style.cssText='position:relative;width:min(280px,100%);padding-bottom:15px';
  const bar=document.createElement('div');
  const percent=z=>100*(z-roofRamp[0][0])/(roofRamp.at(-1)[0]-roofRamp[0][0]);
  const stops=roofRamp.map(([z,rgb])=>`rgb(${rgb.join(',')}) ${percent(z)}%`);
  bar.style.cssText=`height:7px;border-radius:2px;background:linear-gradient(90deg,${stops.join(',')})`;
  scale.append(bar);
  for(const [z,label] of [[-22,'−22 m'],[0,'0 m'],[25,'+25 m'],[50,'+50 m 이상']]){
   const tick=document.createElement('span');
   tick.textContent=label;
   const shift=z===-22?0:z===50?-100:-50;
   tick.style.cssText=`position:absolute;top:9px;left:${percent(z)}%;transform:translateX(${shift}%);white-space:nowrap`;
   scale.append(tick);
  }
  heightLegend.replaceChildren(title,scale);
 }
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
 if(!local&&typeof Path2D!=='undefined'){
  const origin=project([0,0],v);
  ctx.save();
  ctx.translate(...origin);ctx.scale(v.scale,-v.scale);
  ctx.fillStyle=dark?'rgba(87,136,102,.32)':'rgba(104,157,114,.25)';
  ctx.fill(forestPath(city));
  drawBuiltArea(ctx,city,dark);
  ctx.restore();
 }
 const grid=local?10:100;ctx.globalAlpha=local?1:.20;ctx.font='9px "LocalKR", sans-serif';
 for(let x=Math.ceil(b[0]/grid)*grid;x<=b[2];x+=grid){line([[x,b[1]],[x,b[3]]],palette('#e6e9ed'));const q=project([x,b[1]],v);ctx.fillStyle=palette('#64748b');ctx.fillText(String(x),q[0]+2,height-7);}
 for(let y=Math.ceil(b[1]/grid)*grid;y<=b[3];y+=grid){line([[b[0],y],[b[2],y]],palette('#e6e9ed'));const q=project([b[0],y],v);ctx.fillStyle=palette('#64748b');ctx.fillText(String(y),4,q[1]-2);}
 ctx.globalAlpha=1;
 function footprint(poly){
  ctx.beginPath();
  poly.forEach((p,i)=>{const q=project(p,v);i?ctx.lineTo(...q):ctx.moveTo(...q);});
  ctx.closePath();
 }
 for(const f of city.features||[]){
  const tree=isTree(f);
  if(tree&&!local)continue;
  const poly=f.polygon;
  if(poly.every(p=>p[0]<b[0])||poly.every(p=>p[0]>b[2])||
     poly.every(p=>p[1]<b[1])||poly.every(p=>p[1]>b[3]))continue;
  const mesh=f.kind==='mesh_convex_footprint';
  const buildingMesh=/^campus_(east_yellow_hall|south_arched_hall|main_hall|west_brick_hall|cylindrical_tower)$/.test(f.name);
  const paintFootprint=!mesh||buildingMesh;
  const colored=paintFootprint&&!tree&&hasCruise&&Number.isFinite(f.z_max);
  const blocked=local&&f.cruise_blocking;
  if(paintFootprint){
   if(!local){
    const [x0,y0,x1,y1]=poly.reduce(([loX,loY,hiX,hiY],[x,y])=>
     [Math.min(loX,x),Math.min(loY,y),Math.max(hiX,x),Math.max(hiY,y)],
     [Infinity,Infinity,-Infinity,-Infinity]);
    if(Math.max(x1-x0,y1-y0)*v.scale<2.5)continue;
   }
   footprint(poly);
   ctx.fillStyle=tree?(blocked?'#d68e89':dark?'#567a60':'#90af95'):
    colored?roofColor(f.z_max,cruise):palette('#eef1f4');
   ctx.fill();
   ctx.strokeStyle=blocked?'#a52232':palette('#657487');
   ctx.lineWidth=blocked?1.6:.6;
   ctx.globalAlpha=blocked?1:.38;
   ctx.stroke();
   ctx.globalAlpha=1;
  }
  if(local&&f.cruise_blocking){
   for(const slice of f.cruise_polygons||[]){
    footprint(slice);ctx.strokeStyle='#a52232';ctx.lineWidth=1;ctx.stroke();
   }
   if(colored){
    const q=project(poly[0],v),delta=f.z_max-cruise;
    ctx.fillStyle=palette('#25364a');ctx.font='10px "LocalKR", sans-serif';
    ctx.fillText(`${delta>=0?'+':''}${delta.toFixed(1)}m`,q[0]+2,q[1]-3);
   }
  }
 }

 if(local&&state.costmap&&state.health?.costmap?.state==='ok'){
  const m=state.costmap;ctx.save();const o=project(m.origin,v);ctx.translate(...o);ctx.rotate(-m.yaw);const sz=m.resolution*v.scale;
  for(let row=0;row<m.height;row++)for(let col=0;col<m.width;col++){const val=m.data[row*m.width+col];ctx.fillStyle=val<0?palette('#b4bdc530'):val>=100?palette('#d94c4166'):palette('#16956f14');ctx.fillRect(col*sz,-(row+1)*sz,sz+.15,sz+.15);}ctx.restore();
 }
 line(state.route?.waypoints_xy||[],palette('#475569'),local?2:1.8,[6,4]);
 line(state.trajectory||[],palette('#1872cf'),local?2.4:2.2);
 if(local&&state.health?.candidates?.state==='ok')for(const group of state.candidates||[])for(const seg of group.segments||[])line(seg,group.blocked?palette('#cf403844'):palette('#5f718b80'),.8);
 if(state.health?.selected_path?.state==='ok'){
  const path=state.selected_path||[];const split=Math.round((state.planning?.prediction_segment_sec||.5)/(1/30));
  line(path.slice(0,split+1),palette('#cf7900'),3.5);line(path.slice(split),palette('#008d65'),3.5,[5,3]);
 }
 for(const obstacle of state.obstacles||[]){
  const p=project([obstacle.x,obstacle.y],v);
  const w=obstacle.width*v.scale,h=(obstacle.depth||obstacle.width)*v.scale;
  const cruise=state.route?.cruise_altitude_m??22,base=obstacle.ground_z??0;
  const blocks=base<=cruise+.3&&base+obstacle.height>=cruise-.3;
  ctx.strokeStyle=ctx.fillStyle=palette(!local||blocks?'#c93e36':'#8c99a7');
  if(obstacle.status==='active'&&(!local||blocks))ctx.fillRect(p[0]-w/2,p[1]-h/2,w,h);
  else ctx.strokeRect(p[0]-w/2,p[1]-h/2,w,h);
 }
 if(!local){for(const mark of city.landmarks||[]){if(!['campus_delivery','mcdonalds_delivery','subway_delivery','civic_plaza'].includes(mark.id))continue;dot([mark.x,mark.y],palette('#82632e'),3,mark.id==='campus_delivery'?'서경대학교':mark.id==='mcdonalds_delivery'?'맥도날드':mark.id==='subway_delivery'?'써브웨이':'도심 광장');}}
 if(state.selected_destination){const d=state.selected_destination;dot([d.x,d.y],palette('#c46b00'),4);}
 if(local&&state.planning?.goal_world&&state.health?.planning?.state==='ok'){const p=project(state.planning.goal_world,v);ctx.strokeStyle=palette('#475569');ctx.beginPath();ctx.arc(...p,6,0,7);ctx.stroke();}
 if(['SCAN','DESCEND','LANDED'].includes((state.mission||'').split(' ')[0])&&state.target)dot(state.target,palette('#008d65'),5,'착륙 후보');
 if(state.odom){dot(state.odom,state.connected?palette('#247c49'):palette('#718096'),local?5:4);if(local){const yaw=state.motion?.yaw_rad||0;line([state.odom,[state.odom[0]+2*Math.cos(yaw),state.odom[1]+2*Math.sin(yaw)]],palette('#247c49'),2);}}
 if(local&&state.setpoint&&state.health?.setpoint?.state==='ok'){const p=project(state.setpoint,v);ctx.strokeStyle=palette('#ad3186');ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(p[0]-6,p[1]);ctx.lineTo(p[0]+6,p[1]);ctx.moveTo(p[0],p[1]-6);ctx.lineTo(p[0],p[1]+6);ctx.stroke();}
 ctx.restore();ctx.fillStyle=palette('#3c5269');ctx.font='10px "LocalKR", sans-serif';ctx.fillText('N ↑',width-36,18);
 const scaleMeters=local?10:100,px=scaleMeters*v.scale;ctx.strokeStyle=palette('#3c5269');ctx.beginPath();ctx.moveTo(width-24-px,height-22);ctx.lineTo(width-24,height-22);ctx.stroke();ctx.fillText(`${scaleMeters}m`,width-24-px,height-27);
 return v;
}
const api={view,project,unproject,inside,draw};if(typeof module!=='undefined')module.exports=api;root.CityMap=api;
})(typeof window!=='undefined'?window:globalThis);

