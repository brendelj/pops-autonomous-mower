/* Offline discovery simulator. Metric coordinates; never sends motor commands.
 * Environment must supply swept-clearance and simulated range observations.
 */
(function(root){
"use strict";
const factor=d=>Number.isFinite(d)?Math.max(0,Math.min(1,(d-.4)/1.6)):0;
function discover({start,heading,end,side=1,clear,observe,step=.15,backoff=.25,angle=Math.PI/12,maxProbes=120}){
 if(![start.x,start.y,heading,end.x,end.y,step,backoff,angle].every(Number.isFinite)||step<=0||backoff<=0||angle<=0||![1,-1].includes(side)||!Number.isInteger(maxProbes)||maxProbes<1||maxProbes>1000)throw Error("Invalid discovery parameters");
 let p={...start},h=heading;const moves=[],hits=[];
 const point=(d,a)=>({x:p.x+d*Math.cos(a),y:p.y+d*Math.sin(a)});
 function move(q,a,type){if(!clear(p,q,h,a))return false;moves.push({type,a:{...p},b:{...q},heading:a});p=q;h=a;return true;}
 function result(status){return {status,moves,hits,originalEnd:end,approved:false};}
 for(let i=0;i<maxProbes;i++){
  const d=observe(p,h);
  if(!Number.isFinite(d)||d<0)return result("UNKNOWN");
  if(d<2)hits.push({x:p.x+d*Math.cos(h),y:p.y+d*Math.sin(h)});
  if(d<=.5){
   if(!move(point(-backoff,h),h,"BACK_OFF"))return result("BLOCKED");
   if(!move({...p},h+side*angle,"TURN"))return result("BLOCKED");
  }else{
   if(!move(point(Math.min(step,d-.4),h),h,"PROBE_FORWARD"))return result("BLOCKED");
   const ux=Math.cos(heading),uy=Math.sin(heading);
   const along=(p.x-start.x)*ux+(p.y-start.y)*uy;
   const total=(end.x-start.x)*ux+(end.y-start.y)*uy;
   if(along>step&&along<=total){
    const q={x:start.x+along*ux,y:start.y+along*uy};
    const a=Math.atan2(q.y-p.y,q.x-p.x);
    if(clear(p,q,h,a)&&clear(q,end,a,heading)&&move(q,a,"REJOIN"))return result("REJOINED");
   }
   if(!move({...p},h-side*angle,"TURN_TOWARD"))return result("BLOCKED");
  }
 }
 return result("LIMIT");
}
const api={factor,discover};if(typeof module!=="undefined")module.exports=api;else root.PopsDiscovery=api;
})(globalThis);
