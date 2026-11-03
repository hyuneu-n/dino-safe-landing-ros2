/* Pointer gestures are separate from selection: dragging can never confirm a goal. */
(function(root){
'use strict';
function zoom(v,px,py,factor){
 const scale=Math.max(.06,Math.min(80,v.scale*factor));
 const wx=v.cx+(px-v.width/2)/v.scale,wy=v.cy-(py-v.height/2)/v.scale;
 return {cx:wx-(px-v.width/2)/scale,cy:wy+(py-v.height/2)/scale,scale};
}
function pan(v,dx,dy){return {cx:v.cx-dx/v.scale,cy:v.cy+dy/v.scale,scale:v.scale};}
function attach(canvas,actions){
 let drag=null;
 canvas.addEventListener('pointerdown',e=>{if(e.button!==0||!canvas.mapView)return;canvas.setPointerCapture(e.pointerId);drag={id:e.pointerId,x:e.clientX,y:e.clientY,view:{...canvas.mapView},moved:false};});
 canvas.addEventListener('pointermove',e=>{if(drag&&e.pointerId===drag.id){const dx=e.clientX-drag.x,dy=e.clientY-drag.y;if(Math.hypot(dx,dy)>5)drag.moved=true;if(drag.moved){actions.view(pan(drag.view,dx,dy));canvas.style.cursor='grabbing';}}else actions.hover?.(e);});
 canvas.addEventListener('pointerup',e=>{if(!drag||e.pointerId!==drag.id)return;const clicked=!drag.moved;drag=null;canvas.style.cursor='grab';if(canvas.hasPointerCapture(e.pointerId))canvas.releasePointerCapture(e.pointerId);if(clicked){const r=canvas.getBoundingClientRect();actions.select(e.clientX-r.left,e.clientY-r.top);}});
 for(const name of ['pointercancel','lostpointercapture'])canvas.addEventListener(name,()=>{drag=null;canvas.style.cursor='grab';});
 canvas.addEventListener('wheel',e=>{e.preventDefault();if(!canvas.mapView)return;const r=canvas.getBoundingClientRect();actions.view(zoom(canvas.mapView,e.clientX-r.left,e.clientY-r.top,Math.exp(-e.deltaY*.0015)));},{passive:false});
 canvas.style.touchAction='none';canvas.style.cursor='grab';
}
const api={zoom,pan,attach};if(typeof module!=='undefined')module.exports=api;root.MapGestures=api;
})(typeof window!=='undefined'?window:globalThis);
