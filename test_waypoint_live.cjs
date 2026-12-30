'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {createRouteController,createWaypointPlanner} = require('./web/map.js');
const layout = require('./geometry.json');

function fan(distance=3, angle=0) {
  return Array.from({length:61},(_,i)=>[(angle+i-30+360)%360,i===30?distance:3,47]);
}
function setup({initial=fan(),priorHits=[],voiceMove=false,goal=[1,0]}={}) {
  let t=10000,id=0,plan;
  const c=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:p=>{plan=p;}});
  const grid={width:200,height:200,step:.02,origin:[-2,-2,0],free:new Uint8Array(40000).fill(1)};
  const planner=createWaypointPlanner();
  planner.prepare(grid);
  function tick(points=fan(),{pose=[0,0,0],rpm=[0,0],scan,age=60,ms=100,rpmAge=20,poseAge=35,stamp}={}) {
    t+=ms;
    c.update({clock_ms:t,ros:{online:true},
      drive:{level:0,armed:true,online:true,rpm,rpm_stamp_ms:t-rpmAge},
      mapping:{id:1,reset:{ticket:1},wheels_online:true,pose,pose_stamp_ms:t-poseAge,pose_received_ms:t-20},
      lidar:{id:scan??++id,stamp:stamp??(t-age)/1000,points}},layout);
    return c.nearbyReturns();
  }
  function answer() {
    assert.ok(plan);
    c.acceptPlan({...planner.plan(plan),mapId:plan.mapId,generation:plan.generation});
    plan=null;
  }
  tick(initial);
  c.start({goals:[goal],level:0,priorHits,voiceMove,startPose:[0,0,0]});
  c.setGridId(1,grid);
  return {tick,c,answer,grid,request:()=>plan};
}
const isNear=hits=>hits.some(([x,y])=>Math.abs(x-.361)<1e-6 && Math.abs(y+.009)<1e-6);

test('capture a fleeting waypoint hazard between requests, even while a plan is pending',()=>{
  const f=setup();
  const old=f.request();
  assert.ok(isNear(f.tick(fan(.31))));
  assert.ok(isNear(f.tick()));
  assert.equal(f.request(),old);
  f.answer();
  assert.deepEqual(f.c.command(),[0,0]);
  assert.match(f.c.status().reason,/checking obstacle/);
  assert.ok(isNear(f.tick()));
  assert.ok(isNear(f.request().remembered));
  assert.deepEqual(f.c.command(),[0,0]);
  assert.deepEqual(f.tick(),[]);
  assert.ok(f.c.command()[0]>0);
});

test('a fresh front return still brakes immediately and its padded detour expires only after clear rays',()=>{
  const f=setup();
  f.answer();
  assert.ok(f.c.command()[0]>0);
  f.tick(fan(.31));
  assert.deepEqual(f.c.command(),[0,0]);
  assert.match(f.c.status().reason,/Obstacle ahead/);
  assert.ok(isNear(f.tick()));
  assert.ok(f.request().remembered.some(p=>p[2]>=.42));
  assert.ok(isNear(f.tick()));
  assert.deepEqual(f.tick(),[]);
});

test('repeats and stale observations cannot produce a clear lane',()=>{
  for (const options of [{rpm:[1,1]},{rpmAge:400},{age:260},{poseAge:400},{pose:[0,.05,0]}]) {
    const f=setup({initial:fan(.31)});
    assert.ok(isNear(f.tick()));
    assert.ok(isNear(f.tick()));
    assert.ok(isNear(f.tick(fan(),options)));
    assert.ok(isNear(f.tick()));
    assert.ok(isNear(f.tick()));
  }
  const f=setup({initial:fan(.31)});
  f.tick();
  for(let i=0;i<4;i++) assert.ok(isNear(f.tick(fan(),{ms:10,scan:2})));
  assert.ok(isNear(f.tick(fan(),{ms:60})));
  assert.deepEqual(f.tick(),[]);
});

test('blind or invalid beams never age out a local hit, including after the old timeout',()=>{
  for (const pts of [
    [],fan(3,40),fan(3).filter(([angle])=>angle!==0),fan(.21),
    fan().map(([a,d,q])=>[a,d,a===3?0:q]),
    fan().map(([a,d,q])=>[a,d,a===3?undefined:q]),
    fan().map(([a,d,q])=>[a,a===1?Infinity:d,q])
  ]) {
    const f=setup({initial:fan(.31)});
    for (let i=0;i<66;i++) assert.ok(isNear(f.tick(pts)));
  }
  const masked=setup({initial:fan(.31,73)});
  const [hit]=masked.c.nearbyReturns();
  assert.ok(hit);
  for(let i=0;i<66;i++) assert.deepEqual(masked.tick(fan(3,73)),[hit]);
});

test('clearing a local cell cannot clear an occupied grid, supplied prior, or voice history',()=>{
  const f=setup({initial:fan(.31),priorHits:[[.361,-.009]]});
  f.grid.free[100*200+118]=0;
  for(let i=0;i<5;i++) f.tick();
  assert.deepEqual(f.c.nearbyReturns(),[[.361,-.009]]);
  assert.equal(f.grid.free[100*200+118],0);
  const voice=setup({initial:fan(.31),voiceMove:true});
  for(let i=0;i<5;i++) assert.ok(isNear(voice.tick()));
});

test('retire distant cells after leaving the rolling window and the original reserve',()=>{
  const f=setup({initial:fan(.31)});
  f.answer();
  for(const x of [-.3,-.6,-.9,-1.2]) f.tick(fan(3,60),{pose:[x,0,0],rpm:[-6,-6]});
  assert.ok(isNear(f.request().remembered));
  f.answer();
  f.tick(fan(3,60),{pose:[-1.2,0,0],ms:5900});
  assert.deepEqual(f.request().remembered,[]);
});

test('only complementary fresh, stationary, registered sweeps close small sampling gaps',()=>{
  for (const kind of ['complementary','fixed','wide','invalid','near','moving','ticket','untimed']) {
    let t=10000,id=0;
    const c=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:()=>{}});
    function scan(points) {
      t+=100;
      const pose=[0,0,0];
      c.update({clock_ms:t,ros:{online:true},drive:{level:0,armed:true,online:true,rpm:kind==='moving'?[1,1]:[0,0],rpm_stamp_ms:t-10},
        mapping:{id:1,reset:{ticket:1},wheels_online:true,pose,odom_pose:pose,odom_stamp_ms:t-30,pose_stamp_ms:t-30,pose_received_ms:t-10},
        lidar:{id:++id,stamp:(t-50)/1000,points,period:.1,timed:kind!=='untimed',scan_odom:pose,scan_ticket:kind==='ticket'?2:1}},layout);
    }
    scan(fan());
    c.start({goals:[[1,0]],level:0,first:0});
    scan(fan(.31));
    for (let i=0;i<8;i++) {
      const gap=kind==='fixed'?0:i%3-1;
      const points=fan().filter(([a])=>Math.abs((a+180)%360-180-gap)>(kind==='wide'?3:0));
      if(kind==='invalid')points.push([4,3,0]);
      if(kind==='near')points.push([3,.2,40]);
      scan(points);
      if(i<2)assert.ok(isNear(c.nearbyReturns()));
    }
    assert.equal(isNear(c.nearbyReturns()),kind!=='complementary',kind);
  }
});

test('a tight straight slows progressively for a side return and still stops for a crossing',()=>{
  const f=setup({goal:[1.4,0]});
  f.answer();
  const normal=f.c.command()[0];
  function next(x,y) {
    const a=Math.atan2(-y-.009,x-.051)*180/Math.PI;
    f.tick([...fan(),[a,Math.hypot(x-.051,y+.009),47]],{ms:30});
    return f.c.command()[0];
  }
  const distant=next(.70,-.31), close=next(.42,-.31);
  assert(normal>distant && distant>close && close>0);
  assert.equal(next(.36,-.19),0);
});
