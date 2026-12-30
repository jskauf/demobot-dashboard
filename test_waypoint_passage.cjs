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

function transferFixture(start=-.4) {
  const {p,g,q}=fixture();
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
  const plan=p.plan(request);
  c.acceptPlan({...plan,generation:request.generation,mapId:1});
  return {c,g,plan,step(opts){observe(opts);return c.command();}};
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
