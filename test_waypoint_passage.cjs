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
  assert.ok(plan.passage && plan.constrained);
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
  assert.ok(!fixture(4).p.plan(q).passage);
  for(const key of ['obstacles','remembered'])
    assert.ok(!p.plan({...q,[key]:[[0,0]]}).passage);
});
test('a straight transit cannot pivot, follow a stale route, or cross a new hit',()=>{
  const {p,g,q}=fixture();
  const leg=p.plan(q).legs[0];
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
  tick(-2);
  c.start({goals:q.goals,level:0});
  c.setGridId(1,g);
  answer();
  const cmd=c.command();
  assert.ok(cmd[0]>0 && cmd[1]===0);
  tick(-2,1.5);
  assert.deepEqual(c.command(),[0,0]);
  tick(-2);
  answer();
  const resumed=c.command();
  assert.ok(resumed[0]>0 && resumed[1]===0);
  tick(-2,4,true);
  assert.equal(c.command(),null);
});
