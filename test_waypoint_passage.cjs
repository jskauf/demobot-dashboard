'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const {createRouteController,createWaypointPlanner}=require('./web/map.js');
const layout=require('./geometry.json');
const {footprint}=layout, radius=Math.max(...footprint.map(p=>Math.hypot(...p)))+.055;
function fixture(gap=8) {
  // A doorway and a long, open bypass around the top of the partition.
  const width=240,step=.05;
  const g={width,height:width,step,origin:[-6,-6,0],free:new Uint8Array(width*width).fill(1),
    edges:new Uint16Array(width*width)};
  for(let i=0;i<205;i++) if(Math.abs(i-119.5)>gap) g.free[i*width+120]=0;
  const p=createWaypointPlanner();
  p.prepare(g);
  const q={pose:[-2,0,0],goals:[[2,.9]],footprint,radius,first:0,returnIndex:-1,
    allowPartial:true,obstacles:[],remembered:[]};
  return {p,g,q};
}
test('a long detour can use a straight doorway with full pivot disks at the bends',()=>{
  const {p,q}=fixture();
  const plan=p.plan(q);
  assert.equal(plan.passageEntry,1);
  assert.ok(!plan.constrained && !plan.passage);
  const entering=p.plan({...q,pose:[-.4,0,0]});
  assert.ok(entering.passage && entering.constrained);
  assert.deepEqual(plan.legs[0].at(-1),q.goals[0]);
  assert.equal(p.checkPivot({...q,pose:[0,0,0]}),false);
  let pose=q.pose;
  for(const goal of plan.legs[0]) {
    assert.ok(p.checkPivot({...q,pose}));
    assert.ok(p.checkStraight({...q,pose,goals:[goal]}));
    pose=[...goal,0];
  }
  assert.ok(p.checkPivot({...q,pose}));
  assert.ok(!p.plan({...q,allowPartial:false}).passage);
  assert.ok(fixture(4).p.plan(q).legs[0].some(pt=>pt[1]>4));
  for(const key of ['obstacles','remembered'])
    assert.ok(p.plan({...q,[key]:[[0,0]]}).legs[0].some(pt=>pt[1]>4));
});
test('a straight transit cannot pivot, follow a stale route, or cross a new hit',()=>{
  const {p,g,q}=fixture();
  const leg=p.plan({...q,pose:[-.4,0,0]}).legs[0];
  const mid={...q,pose:[0,0,0],transit:leg};
  assert.ok(p.plan(mid).constrained);
  assert.ok(!p.plan(mid).pivotOrigin);
  for(const block of [{pose:[0,0,.4]},{obstacles:[[.24,0]]},{remembered:[[.32,.08]]}])
    assert.match(p.plan({...mid,...block}).error,/checking straight passage/);
  assert.ok(p.plan(mid).constrained);
  g.free[120*g.width+123]=0;
  p.prepare(g);
  assert.match(p.plan(mid).error,/checking straight passage/);
});
test('controller validates a new scan before the next planner reply and resumes at zero yaw',()=>{
  const {p,g,q}=fixture();
  let t=10000,id=0,request;
  const c=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:r=>request=r});
  function tick(x,range=4,estop=false) {
    t+=100;
    const pose=[x,0,0];
    const points=Array.from({length:61},(_,i)=>[(i+330)%360,i===30?range:4,47]);
    c.update({clock_ms:t,ros:{online:true},drive:{armed:true,online:true,level:0,estop,
      rpm:[0,0],rpm_stamp_ms:t-12},mapping:{id:1,pose,reset:{ticket:1},wheels_online:true,
      pose_stamp_ms:t-30,pose_received_ms:t-10,odom_stamp_ms:t-30,odom_pose:pose},
      lidar:{stamp:(t-50)/1000,id:++id,period:.1,timed:true,scan_odom:pose,scan_ticket:1,points}},layout);
  }
  function answer(){
    const result=p.plan(request);
    c.acceptPlan({...result,generation:request.generation,mapId:1});
    request=null;
  }
  tick(-.4);
  c.start({goals:q.goals,level:0});
  c.setGridId(1,g);
  answer();
  const cmd=c.command();
  assert.ok(cmd[0]>0 && cmd[1]===0);
  tick(-.4,.5);
  assert.deepEqual(c.command(),[0,0]);
  let resumed;
  for(let i=0;i<6;i++) {
    tick(-.4);
    if (request) answer();
    resumed=c.command();
    if (resumed[0]>0) break;
  }
  assert.ok(resumed[0]>0 && resumed[1]===0);
  tick(-.4,4,true);
  assert.equal(c.command(),null);
});

function transferFixture(start=-.4,leg=null) {
  const {p,g,q}=fixture();
  if (leg) q.goals=[leg.at(-1)];
  let t=10000,id=0,request;
  const c=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:r=>request=r});
  function observe({rev=1,rpm=[8,8],x=start,range=4,timed=true,ms=25,dy=0,stop=''}={}) {
    t+=ms;
    const pose=[x,dy,0],odom=[x,0,0];
    const points=Array.from({length:61},(_,i)=>[(i+330)%360,i===30?range:4,47]);
    c.update({clock_ms:t,ros:{online:true},ultrasonic_stop:stop,
      drive:{armed:true,online:true,level:0,rpm,rpm_stamp_ms:t-12},
      mapping:{id:rev,reset:{ticket:1},wheels_online:true,pose,pose_stamp_ms:t-30,
        pose_received_ms:t-10,odom_stamp_ms:t-30,odom_pose:odom,wheel_stamp_ms:t-40},
      lidar:{stamp:(t-55)/1000,id:++id,period:.1,timed,scan_odom:odom,scan_ticket:1,points}},layout);
  }
  observe();
  c.start({goals:q.goals,level:0});
  c.setGridId(1,g);
  function answer(r,result=p.plan(r)) {
    c.acceptPlan({...result,generation:r.generation,mapId:r.mapId});
  }
  const plan=leg ? {legs:[leg],passage:true,constrained:true,straight:[false],pivotOrigin:null} : p.plan(request);
  answer(request,plan);
  return {c,g,plan,p,answer,request:()=>request,observe,step(opts){observe(opts);return c.command();}};
}

test('already moving through the gap can finish one brief map transfer without a brake pulse',()=>{
  const {c,g,step}=transferFixture();
  const v=c.command();
  assert.ok(v[0]>0 && v[1]===0);
  for(let n=1;n<=4;n++)
    assert.deepEqual(step({rev:2,x:-.4+n*.002}),v);
  const revised={...g,free:g.free.slice()};
  revised.free[10]=0;
  c.setGridId(2,revised);
  assert.deepEqual(step({rev:2,x:-.39}),v);
  revised.free=revised.free.slice();
  revised.free[120*g.width+120]=0;
  c.setGridId(3,revised);
  assert.deepEqual(step({rev:3,x:-.39}),[0,0]);
});

test('no blind start, new obstacle, lost feedback, excess travel, stale or second revision',()=>{
  assert.deepEqual(transferFixture().step({rev:2}),[0,0]);
  for (const opts of [{rev:3},{range:.5},{timed:false},{rpm:[0,0]},{x:-.375},{dy:.018},{ms:160},{stop:'Front'}]) {
    const {c,step}=transferFixture();
    assert.ok(c.command()[0]>0);
    assert.ok(step({rev:2})[0]>0);
    assert.deepEqual(step({rev:2,...opts}),[0,0],JSON.stringify(opts));
  }
  const {c,step}=transferFixture();
  c.command();
  for(let i=0;i<6;i++) assert.ok(step({rev:2})[0]>0);
  assert.deepEqual(step({rev:2}),[0,0]);
  assert.deepEqual(step({rev:2}),[0,0]);
});

test('ordinary steering may not skip the passage entrance on an old plan',()=>{
  const {plan,step}=transferFixture(-.6);
  assert.equal(plan.passageEntry,1);
  const [x,dy]=plan.legs[0][0];
  assert.deepEqual(step({x,dy}),[0,0]);
});

test('straight-only lane uses the whole native wall edge and retains unknown and live obstructions',()=>{
  const {p,g,q}=fixture();
  const k=126*g.width+120; // y from 30 to 35 cm
  const check={...q,pose:[-.4,0,0],goals:[[.575,0]]};
  g.free[k]=0;
  p.prepare(g);
  assert.equal(p.checkPassage(check),false);
  g.edges[k]=3<<8; // occupied from 33 cm, beyond the 31.9 cm swept side
  assert.ok(p.checkPassage(check));
  assert.equal(p.checkPassage({...check,obstacles:[[0,.31]]}),false);
  assert.equal(p.checkPassage({...check,remembered:[[0,.31]]}),false);
  g.edges[k]=1<<8;
  assert.equal(p.checkPassage(check),false);
  g.edges[k]=15<<8;
  assert.equal(p.checkPassage(check),false);
  g.edges=null;
  assert.equal(p.checkPassage(check),false);
});

// Enter on a leg approved before crossing a partition. Only the map-to-wheel
// transform moves sideways. Wheel odometry stays at the center of the gap.
function stoppedInDoorway() {
  const {p,g,q}=fixture();
  const original=p.plan({...q,pose:[-.4,0,0]});
  let t=10000,scan=0,req;
  const c=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:r=>{req=r;}});
  function observe({y=-.02,dt=100,hit=false,sonar='',moving=false,freeze=false,revision=1}={}) {
    t+=dt;
    if (!freeze) scan++;
    const odom=[0,0,0];
    const points=Array.from({length:61},(_,i)=>[(i+330)%360,hit&&i===30?.28:4,47]);
    c.update({clock_ms:t,ros:{online:true},ultrasonic_stop:sonar,
      drive:{armed:true,online:true,level:0,rpm:moving?[2,2]:[0,0],rpm_stamp_ms:t-15},
      mapping:{id:revision,reset:{ticket:1},wheels_online:true,pose:[0,y,0],pose_stamp_ms:t-25,
        pose_received_ms:t-10,odom_stamp_ms:t-25,odom_pose:odom,wheel_stamp_ms:t-40},
      lidar:{stamp:(t-60)/1000,id:scan,period:.1,timed:true,scan_odom:odom,scan_ticket:1,points}},layout);
  }
  function answer(r=req,choice=p.plan(r)){
    c.acceptPlan({...choice,generation:r.generation,mapId:r.mapId});
  }
  observe({y:0});
  c.start({goals:q.goals,level:0});
  c.setGridId(1,g);
  answer(req,original);
  const first=c.command();
  assert.ok(first[0]>0&&first[1]===0);
  observe({moving:true});
  assert.deepEqual(c.command(),[0,0]);
  assert.ok(c.status().passageCheck.waiting);
  return {p,c,g,q,observe,answer,request:()=>req};
}

test('a shifted transit brakes, checks distinct stationary readings, then advances only straight to turning space',()=>{
  const f=stoppedInDoorway();
  const old=f.request();
  for(const opts of [{moving:true},{},{freeze:true},{}]){
    f.observe(opts);
    assert.deepEqual(f.c.command(),[0,0]);
    if(opts.freeze) assert.equal(f.request(),old);
  }
  const req=f.request();
  assert.ok(req.straightRecovery && !req.transit);
  assert.ok(!f.p.checkPivot(req));
  const alt=f.p.plan(req);
  assert.ok(alt.exitOnly);
  f.answer(old);
  assert.deepEqual(f.c.command(),[0,0]);
  f.answer(req,alt);
  const cmd=f.c.command();
  assert.ok(cmd[0]>0&&cmd[1]===0,JSON.stringify(f.c.status()));
  assert.equal(f.c.status().nextGoal,0);
  assert.deepEqual(f.c.status().goals,f.q.goals);
  f.observe({hit:true});
  assert.deepEqual(f.c.command(),[0,0]);
});

test('new data at handoff vetoes a pending replacement, even after worker success',()=>{
  for (const opts of [{hit:true},{sonar:'front'},{revision:2},{y:-.06},{moving:true},{dt:475}]) {
    const f=stoppedInDoorway();
    for(let i=0;i<2;i++){f.observe();assert.deepEqual(f.c.command(),[0,0]);}
    const req=f.request();
    assert.ok(req.straightRecovery);
    f.answer();
    f.observe(opts);
    assert.deepEqual(f.c.command(),[0,0],JSON.stringify(opts));
    f.answer(req);
    assert.deepEqual(f.c.command(),[0,0]);
    f.c.stop('operator');
    f.answer(req);
    assert.equal(f.c.command(),null);
  }
});

test('repeated failed replacements cannot reset the passage progress deadline',()=>{
  const f=stoppedInDoorway();
  let count=0,prior;
  for(let i=0;i<65&&f.c.status().running;i++){
    f.observe();
    if(f.request()!==prior&&f.request().straightRecovery){
      prior=f.request(); f.answer(prior,{error:'blocked'});count++;
    }
    assert.ok(!f.c.command()?.some(Boolean));
  }
  assert.ok(count>=2 && count<12);
  assert.equal(f.c.status().running,false);
  assert.match(f.c.status().reason,/no progress/);
});

test('a verified straight exit stays fixed across fresh scans and cannot renew on duplicates',()=>{
  const f=stoppedInDoorway();
  for(let i=0;i<2;i++){f.observe();assert.deepEqual(f.c.command(),[0,0]);}
  f.answer();
  const planned=f.request();
  assert.ok(f.c.command()[0]>0);
  const target=f.c.status().legs[0][0].slice();
  for(let i=0;i<24;i++){
    f.observe({moving:true,dt:25});
    const command=f.c.command();
    assert.ok(command[0]>0 && command[1]===0);
    assert.deepEqual(f.c.status().legs[0][0],target);
  }
  assert.equal(f.request(),planned);
  for(let i=0;i<20;i++) {
    f.observe({moving:true,dt:25,freeze:true});
    f.c.command();
  }
  assert.notEqual(f.request(),planned);
  assert.deepEqual(f.c.command(),[0,0]);
});

test('small lateral correction keeps a verified moving lane without changing the pin or extending travel',()=>{
  const f=transferFixture();
  const old=f.request(), leg=f.plan.legs[0], before=f.c.command();
  const cmd=f.step({x:-.398,dy:-.008});
  assert.ok(cmd[0]>0 && cmd[0]<=before[0] && cmd[1]===0);
  const status=f.c.status(), updated=status.legs[0];
  assert.equal(status.passageCheck.reason,'verified rolling passage');
  assert.deepEqual(updated.slice(1),leg.slice(1));
  assert.deepEqual(status.goals,[leg.at(-1)]);
  assert.equal(updated[0][1],-.008);
  assert.ok(updated[0][0]<=leg[0][0]+1e-9);
  f.answer(old,{error:'obsolete worker response'});
  assert.ok(f.step({x:-.396,dy:-.008})[0]>0);
  assert.deepEqual(f.request().transit,updated);
  assert.deepEqual(f.step({x:-.394,dy:-.008,range:.3}),[0,0]);
});

test('a stale, obstructed, unconfirmed or stationary lane cannot use rolling realignment',()=>{
  for(const opts of [{rpm:[0,0]},{rpm:[8,4]},{x:-.405},{dy:-.02},{timed:false},{rev:2},
      {stop:'Front'},{ms:90},{range:.28},{ms:470},{blocked:true}]) {
    const f=transferFixture();
    f.c.command();
    if(opts.blocked) f.g.free[120*f.g.width+120]=0;
    assert.deepEqual(f.step({x:-.398,dy:-.008,...opts}),[0,0],JSON.stringify(opts));
    assert.notEqual(f.c.status().passageCheck?.reason,'verified rolling passage');
  }
});

test('successive map shifts cannot walk a rolling passage sideways',()=>{
  const f=transferFixture();
  f.c.command();
  for(let i=1;i<=4;i++) assert.ok(f.step({x:-.4+i*.002,dy:-.008*i})[0]>0);
  assert.deepEqual(f.step({x:-.39,dy:-.04}),[0,0]);
  assert.ok(f.c.status().passageCheck.waiting);
});

function approachingBend(y=0){
  const f=transferFixture(.51,[[.66,0],[2,y]]);
  let cmd=f.c.command();
  for (let i=1;i<=8;i++) {
    cmd=f.step({x:.51+i*.001});
    assert.ok(cmd[0]>0 && cmd[1]===0);
  }
  const req=f.request(), reply=f.p.plan(req);
  assert.ok(req.prepareBend && reply.ahead);
  return {...f,cmd,req,reply};
}

test('a fresh through route blends forward at the bend and only ramps up after live checks',()=>{
  const f=approachingBend();
  for(let i=1;i<14;i++){
    const cmd=f.step({x:.518+i*.001});
    assert.ok(cmd[0]>0 && cmd[1]===0);
  }
  f.answer(f.req,f.reply);
  const cmd=f.step({x:.532});
  assert.ok(cmd[0]>0 && cmd[0]<=f.cmd[0]+.026 && cmd[1]===0);
  assert.deepEqual(f.c.status().legs,[[[2,0]]]);
  assert.ok(f.step({x:.533})[0]<=cmd[0]+.026);
  assert.deepEqual(f.step({x:.534,stop:'Front'}),[0,0]);
});

test('a preview cannot bypass a late hazard, changed grid, sharp bend or stale plan',()=>{
  for(const opts of [{range:.3},{stop:'Front'},{rev:2},{ms:475},{sharp:true},{rpm:[0,0]}]){
    const f=approachingBend(opts.sharp ? .9 : 0);
    f.answer(f.req,f.reply);
    const cmd=f.step({x:.52,...opts});
    assert.equal(cmd[1],0);
    if(!opts.sharp && !opts.rpm)assert.deepEqual(cmd,[0,0],JSON.stringify(opts));
    assert.deepEqual(f.c.status().legs?.[0]?.[0],[.66,0]);
  }
  const f=approachingBend();
  for(let i=1;i<=18;i++)assert.ok(f.step({x:.518+i*.001})[0]>0);
  assert.deepEqual(f.step({x:.537}),[0,0]);
  f.c.stop('operator');
  f.answer(f.req,f.reply);
  assert.equal(f.c.command(),null);
});
