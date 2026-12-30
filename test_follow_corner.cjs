'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {deflateSync}=require('node:zlib');
const {makeRunner}=require('./follow_runner.js');
const standingScan=require('./follow_fixture.cjs');
const layout=require('./geometry.json');

// Run the production supervisor protocol with simulated differential wheels.
// Walk along x then around the corner in y. Once hidden, only empty exposures,
// a tag distance and the robot's own sensors reach the worker.
async function corner(side=1,fault='',until=2280,offset=0,{age=35,hz=10}={}) {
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
  const wheels=[0,0];
  let dispatch,x=0,y=0,yaw=0,camera,returnBearing;
  for(let i=1;i<=until;i++) {
    const t=20000+i*25, f=Math.floor(i*.75), dt=.025;
    const full=fault.startsWith('full');
    const inject=i>=(full?1310:fault==='lateOwner'?720:fault.startsWith('sweep')?970:152);
    const v=dispatch?.v||0,w=dispatch?.w||0;
    const rpm=[Math.round(40*(v+.6*w)),Math.round(40*(v-.6*w))];
    // Mirror the drive service's 120 rpm/s acceleration at 40 Hz.
    // Same-direction reductions and zero take effect immediately.
    for(let j=0;j<2;j++) {
      const prev=wheels[j], target=rpm[j];
      const delta=Math.max(-120*dt,Math.min(120*dt,target-prev));
      wheels[j]=rpm[j]=prev*target>=0 && Math.abs(target)<=Math.abs(prev) ? target : prev+delta;
    }
    const scale=2*Math.PI*layout.wheel_radius_m/60*(fault==='slow' && i>=120 ? .40 : 1);
    x+=dt*scale*(rpm[0]+rpm[1])*.5*Math.cos(yaw);
    y+=dt*scale*(rpm[0]+rpm[1])*.5*Math.sin(yaw);
    const rotation=inject && fault==='fullReverse' ? -1 : inject && fault==='fullSlow' ? .55 : 1;
    yaw+=rotation*dt*scale*(rpm[1]-rpm[0])/layout.wheel_track_m;
    const lost=i>=120;
    const px=offset+1.03+Math.min(.42,Math.max(0,i-16)*.008);
    const py=fault==='straight'?0:side*Math.min(2.25,Math.max(0,(i-70)*.011));
    const r=Math.hypot(px-x,py-y);
    const cm=inject && fault==='near'?133:Math.round(Math.hypot(r,.8)*100);
    if (!inject || !['radio','fullRadio'].includes(fault)) rows.push([t-3,1,i,cm],[t-2,2,i,cm]);
    const back=inject && ['owner','other','lateOwner','sweepOwner','sweepOther','fullOwner','fullOther'].includes(fault);
    if (!camera || (f+1!==camera.frame && !(fault==='skip' && i>=1310 && i<=1311) && !(inject && ['freeze','fullFreeze'].includes(fault)))) {
      // A returning wearer near the frame edge stays at a fixed bearing
      // in the room while the base completes the current motor tick.
      if (back && full) returnBearing??=yaw+.54*side;
      const a=back ? (full ? returnBearing-yaw : 0) : Math.atan2(py-y,px-x)-yaw;
      const center=(602-685*a*(1+.048*a*a))/1280;
      const boxes=lost && !back?[]:[[center-.085,.02,center+.085,.96,.96]];
      const rival=(back && ['other','sweepOther','fullOther'].includes(fault)) ||
        (fault==='wrongFirst' && i<6);
      const missing=(fault==='descriptor' && i===55) ||
        (fault==='longGap' && i>=55 && i<=70) || (fault==='lastGap' && i>=119);
      camera={frame:f+1,periodMs:33,stamp:t-age,boxes,reid:boxes.map(()=>missing?null:rival?other:owner)};
    }
    const id=fault==='repeat' ? 1 : Math.floor(t*hz/1000);
    const stamp=(Math.floor(t*hz/1000)-.5)/hz-.020;
    let points=i<=12 && fault!=='noLegs' ? standingScan((camera.boxes[0][0]+camera.boxes[0][2])/2,
      fault==='wrongDepth' || (fault==='wrongFirst' && i<6) ? r+.85 : r) : standingScan();
    if (fault==='competing' && i<=12)
      points.push(...standingScan(.47,r+1.6).filter(([,d])=>d<3));
    if ((fault==='rear' && i>=120) || (fault==='partial' && inject) || (fault==='livePartial' && i>=80))
      points=Array.from({length:50},(_,j)=>[145+j*.1,4,47]);
    if (fault==='fullFrontOnly' && inject) points=points.filter(([a])=>a<=72 || a>=288);
    if (inject && ['hit','sweepHit','fullHit'].includes(fault)) points.push([0,.37,47]);
    const wrapped=Math.atan2(Math.sin(yaw),Math.cos(yaw));
    const pose=[x+(inject && fault==='shift' ? .10 : 0),y,
      wrapped+(inject && fault==='fullMapJump' ? .10 : 0)];
    if (inject && ['reject','gridBrake','lateBrake'].includes(fault))
      dispatch={...dispatch,v:0,w:0,hold:({gridBrake:'grid',lateBrake:'expired'})[fault]};
    if (fault==='badQuality') for (const p of points) p[2]=0;
    if (fault==='blindEntry' && i>=120) points.push([20,.61,47]);
    const o=await step({mono:t,seq:i,dispatch,enabled:!(inject&&['pause','fullPause'].includes(fault)),generation:1,after:0,layout,spacing:13,height:80,
      grid:i===1?grid:null,radio:{epoch:'live',now:t,online:[1,2],rows:rows.slice(-96)},camera,
      sensors:{clock_ms:t,ros:{online:true},drive:{level:1,armed:true,online:true,rpm,rpm_stamp_ms:t-15,rpm_sample_id:i},
        mapping:{id:1,reset:{ticket:1},pose,odom_pose:[x,y,wrapped],odom_stamp_ms:t-30,pose_stamp_ms:t-30,
          pose_received_ms:t-20,wheels_online:true},lidar:{id,stamp,points}}});
    trace[i]={...o,x,y,yaw,rpm};
    assert(o.active,i+' '+o.reason);
    dispatch={seq:i,v:o.v,w:o.w,at:t,until:t+o.remaining};
  }
  return trace;
}

test('Follow finishes either bend, looks both ways and turns once through wrapped headings',async()=>{
  for (const side of [1,-1]) {
    const r=await corner(side), lost=r.slice(120);
    assert(r[119].trailSize>=6);
    assert(lost.slice(0,9).every(o=>!o.v&&!o.w));
    assert(lost.every(o=>!o.target && o.stamp===r[119].stamp));
    const steps=lost.filter(o=>o.v);
    assert(steps.length>300);
    assert(steps.every(o=>o.tracing && !o.paused && !o.blocked && o.v>0 && o.v<=.30 &&
      Math.abs(o.w)<=.24 && o.remaining<=75 && o.trailProgress<=o.trailLength+.18));
    assert(steps.at(-1).trailRemaining<.13);
    assert(steps.every(o=>o.trailBudgetMs===lost[0].trailBudgetMs));
    assert(steps.every((o,i)=>!i || o.trailRemaining<=steps[i-1].trailRemaining));
    // Follow the long leg before turning, rather than aiming across it.
    assert(Math.abs(r[450].y)<.08 && r[450].x>.88);
    assert(r[755].x>1.33 && side*r[755].y>.10);
    const arrived=r.findIndex(o=>o?.searchLeg===1);
    assert(arrived>760 && side*r[arrived].y>.35 && r[arrived].x>1.4);
    const finish=r.slice(arrived), heading=r[arrived].yaw;
    assert(finish.every(o=>!o.v && !o.tracing));
    for (const leg of [1,2,3,4]) {
      const turns=finish.filter(o=>o.searchLeg===leg);
      assert(turns.length>9 && turns.slice(0,9).every(o=>!o.w));
      if(leg<4) assert(turns.every(o=>Math.abs(o.w)<=.24));
      assert(turns.some(o=>o.searching && Math.sign(o.w)*side===(leg===2?1:-1)));
    }
    const spin=finish.filter(o=>o.searchLeg===4);
    const fullAngle=side*(r.at(-1).yaw-spin[0].yaw);
    assert(Math.abs(fullAngle-2*Math.PI)<.015);
    assert(Math.abs(side*(r.at(-1).yaw-heading)-2*Math.PI)<.035);
    assert(spin.at(-1).searchDegrees>358 && spin.at(-1).searchDegrees<360);
    const moving=spin.filter(o=>o.w), seconds=moving.length/40;
    assert(seconds>=8.8 && seconds<9.7,seconds+' s');
    assert(moving.every(o=>o.w*side<0 && Math.abs(o.w)<=.625 && o.remaining<=75));
    assert.equal(Math.max(...spin.flatMap(o=>o.rpm.map(Math.abs))),15);
    assert(Math.abs(moving.at(-1).w)<.24);
    assert(finish.slice(finish.indexOf(spin.at(-1))+1).every(o=>!o.v&&!o.w&&!o.searchLeg));
    assert(r.slice(-40).every(o=>!o.v&&!o.w&&!o.searching));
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

test('a longer approach and bend get a larger fixed budget with rolling clearance checks',async()=>{
  const short=await corner(1,'',135);
  const long=await corner(1,'',2630,1.38);
  const trail=long.slice(120).filter(o=>o.tracing);
  assert(trail.length>1000 && trail[0].trailLength>2.8);
  assert(trail[0].trailBudgetMs>short[120].trailBudgetMs+8000);
  assert(trail.every(o=>o.trailBudgetMs===trail[0].trailBudgetMs));
  assert(trail.at(-1).trailProgress>2.5);
  const end=long.find(o=>o?.searchLeg===1);
  assert(end.x>2.75 && end.y>.35);
  assert(!long.at(-1).searching && !long.at(-1).v && !long.at(-1).w);
});

test('slow rolling cannot extend the original deadline or start a search short of arrival',async()=>{
  const r=await corner(1,'slow',1620);
  const limit=120+Math.ceil(r[120].trailBudgetMs/25);
  assert(r[limit-6].tracing && r[limit-6].trailRemaining>.5);
  assert(r.slice(limit).every(o=>!o.tracing&&!o.searchLeg&&!o.v&&!o.w));
});

test('the end sweep brakes for new obstacles and needs the original wearer to resume',async()=>{
  for (const fault of ['sweepHit','sweepOther','sweepOwner']) {
    const r=await corner(1,fault,1040);
    assert(r[969].searchLeg===2 && r[969].w>0);
    assert(r.slice(971,973).every(o=>!o.w&&!o.v&&!o.target));
    if (fault==='sweepOwner') assert(r.at(-1).target && r.at(-1).v>0);
    else assert(r.slice(971).every(o=>!o.v&&!o.w&&!o.searching&&!o.target));
  }
});

test('the full turn stops on a new box and only resumes Follow for the original wearer',async()=>{
  for(const side of [-1,1]) for(const fault of ['fullOwner','fullOther']) {
    const r=await corner(side,fault,1370);
    assert(r[1309].searchLeg===4 && r[1309].w*side<-.5);
    assert(!r[1310].w && !r[1310].v);
    assert(r.slice(1311,1313).every(o=>!o.v&&!o.w&&!o.searching&&!o.target));
    if(fault==='fullOwner') assert(r.at(-1).target && r.at(-1).v>0);
    else assert(r.slice(1311).every(o=>!o.v&&!o.w&&!o.target));
  }
});
test('a full turn cannot restart after a live fault or a reversal',async()=>{
  for(const fault of ['fullHit','fullMapJump','fullPause','fullRadio','fullFreeze','fullReverse']) {
    const r=await corner(1,fault,1410);
    assert(r[1309].searchLeg===4 && r[1309].w<0,fault);
    const first=['fullRadio','fullFreeze','fullReverse'].includes(fault)?1316:1310;
    assert(r.slice(first).every(o=>!o.v&&!o.w&&!o.searchLeg),fault);
  }
});
test('a slow full turn hits a fixed deadline and never starts another turn',async()=>{
  const r=await corner(1,'fullSlow',2700);
  const spin=r.filter(o=>o?.searchLeg===4);
  assert(spin.length && spin.at(-1).searchDegrees>180 && spin.at(-1).searchDegrees<330);
  const limit=700+1250*60*layout.wheel_track_m/(2*layout.wheel_radius_m*15);
  assert(spin.length*25<=limit+25);
  assert(r.slice(-200).every(o=>!o.v&&!o.w&&!o.searchLeg));
});

test('enrollment needs a unique standing pair at tag depth on two distinct scans',async()=>{
  for (const fault of ['wrongDepth','competing','repeat','noLegs','badQuality']) {
    const r=await corner(1,fault,115);
    assert(r.slice(1).every(o=>!o.target&&!o.v&&!o.w),fault);
  }
  const r=await corner(1,'wrongFirst',115);
  assert(r.slice(1,6).every(o=>o.identity==='range mismatch'&&!o.target&&!o.v&&!o.w));
  assert.equal(r.findIndex(o=>o?.target),8);
  assert(r.slice(8).some(o=>o.v>0));
});

test('a short walk does not grant a distant or occluded approach',async()=>{
  for (const [fault,offset] of [['',2.7],['blindEntry',0]]) {
    const r=await corner(1,fault,195,offset);
    assert(r[119].trailSize>=6);
    assert(r.slice(120).every(o=>!o.tracing&&!o.searching&&!o.v&&!o.w));
    assert.match(r.at(-1).reason,/no verified approach/);
  }
});

test('one-sided scans revoke live pursuit, entry, trail and full-turn motion',async()=>{
  for(const [fault,index] of [['livePartial',80],['rear',120],['partial',152],['fullFrontOnly',1310]]) {
    const r=await corner(1,fault,index+35);
    assert(r[index-1].v||r[index-1].w,fault);
    assert(r.slice(index).every(o=>!o.tracing&&!o.v&&!o.w),fault);
    assert.match(r[index].reason,/incomplete LiDAR coverage/);
    if (fault!=='livePartial') assert.equal(r.at(-1).recoveryCause,r[index].reason);
  }
});

test('only a brief descriptor gap with subsequent proof can rejoin a bend',async()=>{
  const r=await corner(1,'descriptor',2200);
  assert.equal(r[55].identity,'no descriptor');
  assert.equal(r[55].trailSize,r[54].trailSize);
  assert(r[130].tracing);
  assert.match(r.at(-1).reason,/Search complete/);
  for(const fault of ['lastGap','longGap']) {
    const bad=await corner(1,fault,180);
    assert(bad.slice(120).every(o=>!o.tracing && !o.searchLeg));
  }
});

test('successful receipts expiring at tick boundaries do not erase the original route',async()=>{
  for(const options of [{age:69},{age:70},{hz:9},{hz:10},{hz:12}]) {
    const r=await corner(1,'',2250,0,options);
    if(options.age===70) assert.equal(r[129].remaining,25);
    assert(r[129].tracing && r[129].v>0);
    const spin=r.filter(o=>o?.searchLeg===4);
    assert(spin.at(-1)?.searchDegrees>358,JSON.stringify(options));
    assert.match(r.at(-1).reason,/Search complete/);
    assert.equal(r.at(-1).reason,r.at(-1).recoveryCause);
    for(const o of r.slice(120)) if(o.v||o.w) {
      assert(o.remaining>12 && o.remaining<=75 && o.remaining<=o.searchLeaseMs);
      assert(o.remaining+o.cameraAgeMs<=120 && o.remaining+o.scanAgeMs<=200);
    }
  }
});

test('a late frame brakes without extending the search or renewing stale motion',async()=>{
  const r=await corner(1,'skip',2000);
  assert(r[1310].w && r[1311].refreshing);
  assert(!r[1311].v && !r[1311].w && !r[1311].remaining);
  assert(r[1312].frame>r[1311].frame && r[1312].w);
  assert.match(r.at(-1).reason,/Search complete/);
  assert(r.slice(1311).every(o=>o.stamp===r[119].stamp));
});

test('brakes and hard faults remain terminal for that attempt with an accurate reason',async()=>{
  for(const [fault,why] of [['reject',/rejected/],['gridBrake',/map changed/],
      ['lateBrake',/command expired/],['freeze',/camera delayed/],['shift',/mismatch/],
      ['near',/tag too close/],['hit',/blocked/]]) {
    const r=await corner(1,fault,195);
    assert(r[151].v>0);
    const stopped=r.slice(152).findIndex(o=>o.recoveryCause);
    assert(stopped>=0 && stopped<7,fault);
    assert.match(r.at(-1).reason,why);
    assert(r.slice(152+stopped).every(o=>!o.v&&!o.w&&o.recoveryCause===r.at(-1).reason));
  }
});
