'use strict';
const test=require('node:test'), assert=require('node:assert/strict');
const {deflateSync}=require('node:zlib');
const {makeFloor}=require('./floor_worker.js');
const {makeRunner}=require('./follow_runner.js');
const {createWaypointPlanner,createRouteController,navigationView,projectScan,createMapDisplay}=require('./web/map.js');
const layout=require('./geometry.json');
const zero=[0,0,0];
function frame(id,distance=4,position=zero){
  const ms=10000+id*100, now=ms+70;
  return {clock_ms:now,ros:{online:true},
    drive:{level:0,armed:true,online:true,rpm:[0,0],rpm_stamp_ms:now-30},
    lidar:{id,stamp:ms/1000,points:Array.from({length:61},(_,i)=>[(i-30+360)%360,i===30?distance:4,47])},
    mapping:{id:1,reset:{ticket:5,pending:false},wheels_online:true,pose_stamp_ms:ms,
      odom_stamp_ms:ms,pose_received_ms:ms+12,pose:position,odom_pose:position}};
}
const read=d=>projectScan(d,layout,d.mapping.pose).obstacles;
test('one timed sweep stays fixed across turn ticks and follows real map corrections',()=>{
  const d=frame(10,1), at=d.mapping.pose_stamp_ms;
  Object.assign(d.lidar,{timed:true,scan_odom:[0,0,0],scan_ticket:5});
  const before=projectScan(d,layout,d.mapping.pose);
  for(const sign of [-1,1]){
    const o=[.005,.002,sign*.04];
    Object.assign(d.mapping,{pose:o,odom_pose:o,pose_stamp_ms:at+80,odom_stamp_ms:at+80});
    const after=projectScan(d,layout,o);
    assert.deepEqual(after.bodyHits,before.bodyHits);
    assert.deepEqual(after.scan,before.scan);
    assert.deepEqual(after.obstacles,before.obstacles);
    const rot=.11, c=Math.cos(rot),s=Math.sin(rot);
    d.mapping.pose=[.02+c*o[0]-s*o[1],.01+s*o[0]+c*o[1],rot+o[2]];
    const [x,y]=before.obstacles[0], [u,v]=read(d)[0];
    assert.ok(Math.hypot(u-(.02+c*x-s*y),v-(.01+s*x+c*y))<1e-9);
  }
});
test('a different reset, impossible motion or missing history falls back to raw returns',()=>{
  const d=frame(10,1,[.006,0,.04]);
  d.mapping.pose_stamp_ms+=80;
  d.mapping.odom_stamp_ms+=80;
  const raw=read(d);
  for(const bad of [{scan_odom:null},{scan_odom:[2,0,0]},{scan_ticket:6},{timed:false}]){
    Object.assign(d.lidar,{timed:true,scan_odom:[0,0,0],scan_ticket:5},bad);
    assert.deepEqual(read(d),raw);
  }
  d.lidar.timed=true;
  d.mapping.reset.pending=true;
  assert.deepEqual(read(d),raw);
});
const point=(hits,x)=>hits.some(([px,py])=>Math.abs(px-x)<.001 && Math.abs(py+.009)<.001);

test('stationary and moving returns become one shared occupancy set and clear after two real passes',()=>{
  const observe=makeFloor(layout);
  let d;
  for(let id=1;id<=11;id++){
    d=frame(id,3-id*.01,[id*.01,0,0]);
    d.mapping.floor=observe(d);
    assert.equal(point(read(d),3.051),id===11);
  }
  assert.equal(observe(d),null);
  const fresh=frame(12);
  fresh.mapping.floor=observe(fresh);
  assert.ok(point(read(fresh),3.051));
  const clear=frame(13);
  clear.mapping.floor=observe(clear);
  assert.ok(!point(read(clear),3.051));
  const browser=createMapDisplay({trackCells:false});
  for (let i=1;i<=15;i++) {
    const p=frame(i,1);
    browser.update(p,[[1,0]],layout.lidar,p.clock_ms);
    browser.draw(p.clock_ms,()=>{},()=>assert.fail('a browser produced its own obstacle'));
  }
});
test('live cells correct with the map transform and reject an old or future frame, resets and stale wheels',()=>{
  const d=frame(10);
  d.mapping.pose=[0,1,Math.PI/2];
  const f=d.mapping.floor={ticket:5,scanId:9,stampMs:d.clock_ms-120,points:[[1,0]]};
  assert.ok(Math.abs(read(d)[0][0])<1e-9);
  assert.equal(read(d)[0][1],2);
  for(const patch of [{ticket:6},{scanId:11},{stampMs:d.clock_ms-310}]){
    d.mapping.floor={...f,...patch};
    assert.deepEqual(read(d),[]);
  }
  d.mapping.floor=f;
  d.mapping.wheels_online=false;
  assert.deepEqual(read(d),[]);
});
test('authoritative cells reach the planner, guard, preview and display without a new SLAM revision',()=>{
  let t=10000, query;
  const c=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:q=>{query=q;}});
  const d=frame(1);
  t=d.clock_ms;
  d.mapping.floor={ticket:5,scanId:1,stampMs:t-70,points:[[.31,.01]]};
  const grid={width:200,height:200,step:.02,origin:[-2,-2,0],free:new Uint8Array(40000).fill(1)};
  const p=createWaypointPlanner();p.prepare(grid);
  c.update(d,layout); c.start({goals:[[1,0]],level:0}); c.setGridId(1,grid);
  assert.equal(p.checkStraight({...query,remembered:[]}),false);
  assert.equal(p.checkStraight({...query,remembered:[],obstacles:[]}),true);
  assert.deepEqual(query.obstacles,navigationView(d,read(d)).obstacles);
  const active=c.occupancy();
  assert.deepEqual(active.obstacles,[[.31,.01,0]]);
  assert.deepEqual(active.remembered,[],'no manufactured fresh observations');
  assert.equal(navigationView({...d,navigation:active},[]),active);
  c.acceptPlan({...p.plan(query),mapId:1,generation:query.generation});
  assert.deepEqual(c.command(),[0,0]);
  const next=frame(2);
  t=next.clock_ms;
  c.update(next,layout);
  assert.deepEqual(c.occupancy().obstacles,[]);
});
test('a close reading reaches the UI immediately, is remembered through a blind scan and clears with the planner',()=>{
  let t=10000;
  const c=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:()=>{}});
  for(let id=1;id<=6;id++){
    const d=frame(id,id===1?.31:4);
    t=d.clock_ms;
    if(id===2)d.lidar.points=d.lidar.points.filter(([angle])=>angle>12 && angle<348);
    c.update(d,layout);
    if(id===1){ c.start({goals:[[1,0]],level:0});c.setGridId(1); }
    const nav=c.occupancy(),v=navigationView({...d,navigation:nav},[]);
    assert.equal(point(v.obstacles,.361),id===1);
    assert.equal(point(v.remembered,.361),id<5);
    assert.equal(point(v.remembered,.361),point(c.nearbyReturns(),.361));
    for (const patch of [{ticket:2},{mapId:10},{scanId:42},{stampMs:t-999}])
      assert.equal(navigationView({...d,navigation:{...nav,...patch}},[]).remembered.length,0);
  }
});
test('Follow exposes its real retained points and the shared floor to a newly opened dashboard',async()=>{
  const step=makeRunner(),d=frame(1,.31);
  d.drive.level=1;
  d.mapping.floor={ticket:5,scanId:1,stampMs:d.clock_ms-60,points:[[1.8,-.2]]};
  const t=d.clock_ms;
  const result=await step({mono:t,enabled:true,generation:1,after:0,layout,spacing:13,height:80,
    grid:{id:1,width:200,height:200,resolution:.02,origin:[-2,-2,0],cells:deflateSync(Buffer.alloc(40000)).toString('base64')},
    radio:{epoch:'tag',now:t,online:[1,2],rows:[]},camera:{frame:1,stamp:t-50,boxes:[],reid:[]},sensors:d});
  assert.equal(result.active,true);
  assert.ok(result.occupancy);
  const shown=navigationView({...d,navigation:result.occupancy},[]);
  assert.ok(point(shown.remembered,.361));
  assert.ok(shown.obstacles.some(([x])=>x===1.8));
});

test('one skipped revolution does not empty the floor, discontinuities still reset it',()=>{
  const observe=makeFloor(layout);
  for(let id=1;id<=12;id++) observe(frame(id,1));
  const d=frame(14,1);
  d.lidar.stamp+=.00018;
  assert.ok(point(observe(d).points,1.051));
  assert.equal(observe(frame(18,1)).points.length,0);
});
