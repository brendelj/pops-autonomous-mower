(function(root){
'use strict';
function build(segments, unresolved, speedFpm, lineOK){
 if(!Array.isArray(segments)||!segments.length||segments.length>4096)throw Error('Expected 1–4096 segments');
 if(!Array.isArray(unresolved)||unresolved.length)throw Error('Resolve all rejected links before export');
 const speed=speedFpm*0.3048/60;
 if(!Number.isFinite(speed)||speed<=0||speed>0.5)throw Error('Speed must be >0 and <=0.5 m/s');
 const point=p=>{if(!p||!Number.isFinite(p.x)||!Number.isFinite(p.y))throw Error('Invalid coordinate');return {x:p.x*0.3048,y:p.y*0.3048};};
 const distance=(a,b)=>Math.hypot(a.x-b.x,a.y-b.y);
 const rows=segments.map((s,i)=>{const a=point(s.a),b=point(s.b);if(!['cut','travel','bypass'].includes(s.type))throw Error('Unknown segment type');if(distance(a,b)<0.01)throw Error('Segment '+i+' shorter than 1 cm');if(i&&distance(a,point(segments[i-1].b))>0.00001)throw Error('Disconnected segment '+i);if(!lineOK(s.a,s.b))throw Error('Clearance failed at segment '+i);return {seq:i,a,b,type:s.type,speedMps:speed};});
 return {schema:'pops-route-v1',units:'m',speedUnits:'m/s',frame:'yard-local-xy',approved:false,segments:rows};
}
function commands(plan){return plan.segments.map(s=>`SEG ${s.a.x.toFixed(6)} ${s.a.y.toFixed(6)} ${s.b.x.toFixed(6)} ${s.b.y.toFixed(6)} ${s.speedMps.toFixed(6)}`).join('\n')+'\n';}
function gcode(plan){const p=plan.segments[0].a;return ['; POPS PREVIEW ONLY - NOT MACHINE APPROVED','G21','G90',`; Required starting position X${(p.x*1000).toFixed(3)} Y${(p.y*1000).toFixed(3)}`,...plan.segments.map(s=>`G1 X${(s.b.x*1000).toFixed(3)} Y${(s.b.y*1000).toFixed(3)} F${(s.speedMps*60000).toFixed(3)} ; ${s.seq} ${s.type}`),'M2'].join('\n')+'\n';}
const api={build,commands,gcode};if(typeof module!=='undefined')module.exports=api;else root.PopsRoute=api;
})(globalThis);
