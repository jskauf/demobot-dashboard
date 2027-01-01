'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {createRouteController,createWaypointPlanner} = require('./web/map.js');
const layout = require('./geometry.json');

// A short path into a side aisle ends much farther from the real waypoint.
// Simulate asynchronous worker replies while retaining live controller checks.
const goal=[6,0], preferred=[[4,0]], side=[[0,1.5]], other=[[0,-1.5]];
function fixture() {
  const grid={width:300,height:200,step:.04,origin:[-4,-4,0],
    free:new Uint8Array(300*200).fill(1)};
  let now=10000,id=0,request;
  const c=createRouteController({now:()=>now,wallClock:()=>now,requestPlan:q=>{request=q;}});
  function tick(ms=200,{x=0,rpm=0,hit=3,timed=true,age=50}={}) {
    now+=ms;
    const pose=[x,0,0];
    const points=Array.from({length:61},(_,i)=>[(i+330)%360,i===30?hit:3,47]);
    c.update({clock_ms:now,ros:{online:true},
      drive:{armed:true,online:true,level:0,rpm:[rpm,rpm],rpm_stamp_ms:now-12},
      mapping:{id:1,reset:{ticket:1},pose,pose_stamp_ms:now-30,pose_received_ms:now-10,
        wheels_online:true,wheel_stamp_ms:now-12,odom_pose:pose,odom_stamp_ms:now-30},
      lidar:{id:++id,period:.1,timed,scan_odom:pose,scan_ticket:1,stamp:(now-age)/1000,points}},layout);
  }
  function reply(leg) {
    assert.ok(request,'expected a new worker request');
    const {generation,mapId,pose}=request;
    request=null;
    const end=leg.at(-1),offset=Math.hypot(end[0]-goal[0],end[1]-goal[1]);
    const partial=offset ? {label:'Waypoint 1',offset,why:'no clear route'} : null;
    c.acceptPlan({generation,mapId,legs:[leg],partial,straight:[leg.length===1],
      pivotOrigin:pose.slice(0,2)});
    assert.deepEqual(c.status().goals,[goal]);
    assert.equal(c.status().nextGoal,0);
  }
  tick();
  c.start({goals:[goal],level:0});
  c.setGridId(1,grid);
  reply(preferred);
  assert.ok(c.command()[0]>0);
  return {c,tick,reply,grid};
}

function held(c) {
  assert.deepEqual(c.status().legs,[]);
  assert.deepEqual(c.command(),[0,0]);
  assert.ok(c.status().running);
}

test('a shorter partial route ending farther away cannot steal the next steering target',()=>{
  const {c,tick,reply}=fixture();
  for(let i=0;i<3;i++){tick();reply(side);held(c);}
  tick();reply(preferred);
  assert.deepEqual(c.status().legs,[preferred]);
  assert.ok(c.command()[0]>0);
  tick();reply(side);held(c);
  tick();reply([goal]);
  assert.deepEqual(c.status().legs,[[goal]]);
  assert.ok(c.command()[0]>0);
});

test('a longer route to the same partial endpoint requires confirmation too',()=>{
  const {c,tick,reply}=fixture();
  tick();reply([[0,2],[4,2],[4,0]]);
  held(c);
  tick();reply(preferred);
  assert.ok(c.command()[0]>0);
});

test('alternating sides cannot pool evidence, but a sustained clear alternate is admitted',()=>{
  const {c,tick,reply}=fixture();
  for(let i=0;i<24;i++){tick();reply(i%2?other:side);held(c);}
  for(let i=0;i<18;i++){tick();reply(side);held(c);}
  tick();reply(side);
  assert.deepEqual(c.status().legs,[side]);
  assert.notEqual(c.command()[1],0);
  tick();reply(preferred);
  assert.deepEqual(c.status().legs,[preferred]);
});

test('stale scan votes cannot authorize a persistent diversion',()=>{
  const {c,tick,reply}=fixture();
  for(let i=0;i<22;i++){tick(200,{age:320});reply(side);held(c);}
  tick();reply(side);held(c);
});

function rolling(options={}) {
  const f=fixture();
  // Keep forward motion current at the 40 Hz motor cadence. The last scan
  // arrives after the planner received its request.
  for(let i=1;i<=8;i++){
    f.tick(25,{x:i*.0025,rpm:11});
    assert.ok(f.c.command()[0]>0);
  }
  f.tick(25,{x:.0225,rpm:11,...options});
  f.reply(side);
  return f;
}

test('Slow can use a newly verified forward segment while a distant blockage is reviewed',()=>{
  const {c,grid,tick,reply}=rolling();
  const state=c.status(),leg=state.legs[0];
  assert.equal(leg.length,1);
  const [x,y]=leg[0];
  assert.equal(y,0);
  assert.ok(x>state.pose[0] && x-state.pose[0]<=1.001);
  const planner=createWaypointPlanner();
  planner.prepare(grid);
  const radius=Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055;
  const req={pose:state.pose,goals:leg,radius,footprint:layout.footprint,obstacles:[],remembered:[]};
  assert.ok(planner.arcClear(req.pose,leg[0],radius+.03,[],[]));
  assert.ok(planner.checkStraight(req));
  assert.ok(c.command()[0]>0);
  tick(175,{x:.04,rpm:11});reply(preferred);
  assert.deepEqual(c.status().legs,[preferred]);
});

test('a new mid-segment hit, missing registration or stopped wheels veto provisional travel',()=>{
  for(const options of [{hit:.66},{timed:false},{rpm:0}])held(rolling(options).c);
});

test('loss of clearance or motion after plan acceptance revokes the provisional command',()=>{
  for (const options of [{hit:.66},{rpm:0},{timed:false},{age:400}]) {
    const {c,tick}=rolling();
    assert.ok(c.command()[0]>0);
    tick(25,{x:.025,rpm:11,...options});
    const command=c.command();
    assert.ok(!command || !command.some(Boolean),JSON.stringify(options));
    tick(25,{x:.0275,rpm:11});
    const retry=c.command();
    assert.ok(!retry || !retry.some(Boolean));
  }
});
