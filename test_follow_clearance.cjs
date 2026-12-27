'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {createRouteController,createWaypointPlanner}=require('./web/map.js');
const layout=require('./geometry.json');
function scan(angle=0, range=4) {
  return Array.from({length:49},(_,i)=>[(angle+i-24+360)%360,i===24?range:4,47]);
}
function rig(directOnly=true, geometry=layout) {
  let t=10000, id=0;
  const route=createRouteController({directOnly,now:()=>t,wallClock:()=>t,requestPlan:()=>{}});
  if (directOnly) route.beginFollowSession();
  route.setGridId(1);
  function tick(points=scan(),{ms=100,scanId,stamp,age=60,rpm=[0,0],rpmAge=40,pose=[0,0,0],poseAge=35}={}) {
    t+=ms;
    route.update({clock_ms:t,ros:{online:true},drive:{level:1,armed:true,online:true,rpm,rpm_stamp_ms:t-rpmAge},
      mapping:{pose,id:1,pose_stamp_ms:t-poseAge,pose_received_ms:t-20,wheels_online:true,reset:{ticket:1}},
      lidar:{id:scanId??++id,stamp:stamp??(t-age)/1000,points}},geometry);
    return route.nearbyReturns();
  }
  return {tick,route};
}
const blocker=()=>scan(0,.31);
const present=a=>a.some(([x,y])=>Math.abs(x-.361)<1e-6 && Math.abs(y+.009)<1e-6);

test('three independent clear revolutions retire a transient, including the 0° seam',()=>{
  const {tick}=rig();
  for(const points of [blocker(),scan(),scan()])assert.ok(present(tick(points)));
  assert.deepEqual(tick(),[]);
  assert.ok(present(tick(blocker())));
  assert.ok(present(tick()));
  assert.ok(present(tick()));
  assert.ok(present(tick(blocker())));
  assert.ok(present(tick()));
});

test('an occluder, near miss, sparse fan, weak ray or masked region cannot erase an older hit',()=>{
  for(const [name,points] of [
    ['occluder',scan(0,.22)],['range margin',scan(0,.412)],
    ['missing center',scan().filter(([a])=>a!==0)],['missing flank',scan().filter(([a])=>a>355||a<350)],
    ['other sector',scan(35)],['invalid quality',scan().map(([a,d,q])=>[a,d,a===0?0:q])],
    ['invalid range',scan(0,Infinity)],['too close to measure',scan(0,.08)],
    ['adjacent near beam',scan().map(([a,d,q])=>[a,a===5?.22:d,q])]
  ]) {
    const {tick}=rig();
    tick(blocker());
    for(let i=0;i<6;i++)assert.ok(present(tick(points)),name);
  }
  const {tick}=rig();
  const [hit]=tick(scan(73,.31));
  assert.ok(hit);
  for(let i=0;i<6;i++)assert.deepEqual(tick(scan(73)),[hit]);
});

test('a repeated scan cannot accumulate clearance or extend the lifetime of a hit',()=>{
  const {tick}=rig();
  tick(blocker());
  tick();
  for (let i=0;i<5;i++)assert.ok(present(tick(scan(),{ms:10,scanId:2})));
  assert.ok(present(tick(scan(),{ms:50})));
  assert.deepEqual(tick(),[]);
  const b=rig();
  b.tick(blocker());
  for(let i=0;i<4;i++)assert.ok(present(b.tick(scan(),{stamp:10.04})));
  assert.ok(present(b.tick(blocker(),{scanId:1,ms:500})));
  assert.deepEqual(b.tick(scan(40),{ms:5101}),[]);
});

test('clear evidence must be consecutive and registered to a fresh stationary pose',()=>{
  for(const options of [{rpm:[1,0]},{rpmAge:250},{poseAge:300},{age:240},{pose:[0,0,.08]}]) {
    const {tick}=rig();
    tick(blocker());
    tick();tick();
    assert.ok(present(tick(scan(),options)),JSON.stringify(options));
    assert.ok(present(tick()));
    assert.ok(present(tick()));
  }
  const {tick}=rig();
  tick(blocker());
  tick();tick();tick(scan(30));
  assert.ok(present(tick()));
  assert.ok(present(tick()));
  assert.deepEqual(tick(),[]);
});

test('a clear scan never erases supplied prior hits or modifies a mapped obstacle',()=>{
  const {tick,route}=rig();
  tick(blocker());
  route.start({level:1,goals:[[.8,0]],priorHits:[[.361,-.009]]});
  for(let i=0;i<5;i++)tick();
  assert.deepEqual(route.nearbyReturns(),[[.361,-.009]]);
  const planner=createWaypointPlanner(),free=new Uint8Array(200*200).fill(1);
  free[100*200+118]=0;
  planner.prepare({width:200,height:200,step:.02,origin:[-2,-2,0],free},true);
  const result=planner.plan({pose:[0,0,0],goals:[[.8,0]],footprint:layout.footprint,
    directOnly:true,tag:true,tracking:true,radius:.455,aim:0,error:0,advance:.8,allowApproach:true,
    obstacles:[],remembered:[]});
  assert.ok(!result.followStep||result.followStep.kind==='wait',JSON.stringify(result));
});

test('ordinary waypoint memory remains unchanged after three clear revolutions',()=>{
  const {tick,route}=rig(false);
  tick(blocker());
  route.start({level:1,goals:[[.8,0]]});
  assert.ok(present(route.nearbyReturns()));
  for(let i=0;i<6;i++) {
    tick();
    route.stop();
    // No new route start here. Existing waypoint memory survives ordinary updates.
    assert.ok(present(route.nearbyReturns()));
  }
});
