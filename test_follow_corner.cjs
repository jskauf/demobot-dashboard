'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {deflateSync}=require('node:zlib');
const {makeRunner}=require('./follow_runner.js');
const layout=require('./geometry.json');

// Run the production supervisor protocol with simulated differential wheels.
// Walk along x then around the corner in y. Once hidden, only empty exposures,
// a tag distance and the robot's own sensors reach the worker.
async function corner(side=1,fault='',until=820) {
  const step=makeRunner({supervised:true}), rows=[], trace=[];
  const cells=Buffer.alloc(400*400);
  // Inside corner of an L-shaped passage. A diagonal shortcut would
  // intersect this wall with the robot's full swept footprint.
  for(let j=0;j<400;j++) if (side*(j-200)>=38) cells.fill(100,j*400,j*400+234);
  if (fault==='wall' || fault==='unknown') {
    for(let j=192;j<=208;j++) cells[j*400+257]=fault==='wall'?100:255;
  }
  const grid={id:1,width:400,height:400,resolution:.02,origin:[-4,-4,0],
    cells:deflateSync(cells).toString('base64')};
  const owner=Buffer.alloc(512,3).toString('base64'), other=Buffer.alloc(512,251).toString('base64');
  let dispatch,x=0,y=0,yaw=0,camera;
  for(let i=1;i<=until;i++) {
    const t=20000+i*25, f=Math.floor(i*.75), dt=.025;
    const v=dispatch?.v||0,w=dispatch?.w||0;
    const rpm=[Math.round(40*(v+.6*w)),Math.round(40*(v-.6*w))];
    const scale=2*Math.PI*layout.wheel_radius_m/60;
    x+=dt*scale*(rpm[0]+rpm[1])*.5*Math.cos(yaw);
    y+=dt*scale*(rpm[0]+rpm[1])*.5*Math.sin(yaw);
    yaw+=dt*scale*(rpm[1]-rpm[0])/layout.wheel_track_m;
    const lost=i>=120, inject=i>=(fault==='lateOwner'?720:152);
    const px=1.03+Math.min(.42,Math.max(0,i-16)*.008);
    const py=fault==='straight'?0:side*Math.min(2.25,Math.max(0,(i-70)*.011));
    const r=Math.hypot(px-x,py-y);
    const cm=inject && fault==='near'?133:Math.round(Math.hypot(r,.8)*100);
    if (!inject || fault!=='radio') rows.push([t-3,1,i,cm],[t-2,2,i,cm]);
    const back=inject && ['owner','other','lateOwner'].includes(fault);
    if (!camera || (f+1!==camera.frame && !(inject && fault==='freeze'))) {
      const a=back?0:Math.atan2(py-y,px-x)-yaw;
      const center=(602-685*a*(1+.048*a*a))/1280;
      const boxes=lost && !back?[]:[[center-.085,.02,center+.085,.96,.96]];
      camera={frame:f+1,periodMs:33,stamp:t-35,boxes,reid:boxes.map(()=>back&&fault==='other'?other:owner)};
    }
    const points=Array.from({length:50},(_,j)=>[j-25,4,47]);
    if (inject && fault==='hit') points.push([0,.37,47]);
    const pose=[x+(inject && fault==='shift' ? .10 : 0),y,yaw];
    if (inject && fault==='reject') dispatch={...dispatch,v:0,w:0};
    const o=await step({mono:t,seq:i,dispatch,enabled:!(inject&&fault==='pause'),generation:1,after:0,layout,spacing:13,height:80,
      grid:i===1?grid:null,radio:{epoch:'live',now:t,online:[1,2],rows:rows.slice(-96)},camera,
      sensors:{clock_ms:t,ros:{online:true},drive:{level:1,armed:true,online:true,rpm,rpm_stamp_ms:t-15,rpm_sample_id:i},
        mapping:{id:1,reset:{ticket:1},pose,odom_pose:[x,y,yaw],odom_stamp_ms:t-30,pose_stamp_ms:t-30,
          pose_received_ms:t-20,wheels_online:true},lidar:{id:i,stamp:(t-60)/1000,points}}});
    trace[i]={...o,x,y,yaw};
    assert(o.active,i+' '+o.reason);
    dispatch={seq:i,v:o.v,w:o.w,at:t,until:t+o.remaining};
  }
  return trace;
}

test('supervised Follow tracks either recorded corner without sight, looks once and stops',async()=>{
  for (const side of [1,-1]) {
    const r=await corner(side), lost=r.slice(120);
    assert(r[119].trailSize>=6);
    assert(lost.slice(0,9).every(o=>!o.v&&!o.w));
    assert(lost.every(o=>!o.target && o.stamp===r[119].stamp));
    const steps=lost.filter(o=>o.v);
    assert(steps.length>300);
    assert(steps.every(o=>o.tracing && !o.paused && !o.blocked && o.v>0 && o.v<=.30 &&
      Math.abs(o.w)<=.24 && o.remaining<=75 && o.trailProgress<1.65));
    // Follow the long leg before turning, rather than aiming across it.
    assert(Math.abs(r[450].y)<.08 && r[450].x>.88);
    assert(r[755].x>1.33 && side*r[755].y>.10);
    assert(r.slice(760).some(o=>o.searching && !o.tracing && !o.v && o.w*side<0));
    assert(side*r.at(-1).yaw>1.45);
    assert(r.slice(815).every(o=>!o.v&&!o.w&&!o.searching));
  }
});
test('a wall or unknown band across the first recorded leg does not grant travel',async()=>{
  for (const fault of ['wall','unknown']) {
    const r=await corner(1,fault,185);
    assert(r[119].trailSize>=6);
    assert(r.slice(120).every(o=>!o.v&&!o.w));
  }
});
test('straight disappearance has no corner permission',async()=>{
  const r=await corner(1,'straight',185);
  assert(r.slice(120).every(o=>!o.tracing));
});
test('fresh clearance, dispatch, camera, tag, odometry and supervision remain mandatory',async()=>{
  for(const fault of ['hit','near','shift','freeze','radio','pause','reject']) {
    const r=await corner(1,fault,195);
    assert(r[151].tracing && r[151].v>0,fault);
    const first=['radio','freeze'].includes(fault)?158:152;
    assert(r.slice(first).every(o=>!o.v&&!o.w&&!o.tracing),fault);
  }
});
test('first box brakes and only verified original wearer resumes ordinary pursuit',async()=>{
  for(const fault of ['owner','other','lateOwner']) {
    const start=fault==='lateOwner'?720:152;
    const r=await corner(1,fault,start+35);
    assert(r[start-1].tracing);
    assert(r.slice(start+1,start+3).every(o=>!o.v&&!o.w&&!o.tracing&&!o.target));
    if(fault==='other') assert(r.slice(start+1).every(o=>!o.v&&!o.w&&!o.target));
    else assert(r.at(-1).target && !r.at(-1).tracing && r.at(-1).v>0);
  }
});
