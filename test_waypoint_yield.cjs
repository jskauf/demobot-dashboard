'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {createRouteController} = require('./web/map.js');
const layout = require('./geometry.json');

const goal = [4,0];
const straight = [goal];
const crossing = {id:1,x:.62,y:-.62,vx:0,vy:1,speed:1,age:0,
  radius:.07,spread:.02,hits:6,predicted:false};

// Feed controller ticks independently of the worker response. A new scan can
// invalidate a suggested path that was still in flight when a crossing began.
function fixture(odom=[0,0,0]) {
  const grid={id:1,width:300,height:200,step:.04,origin:[-5,-4,0],
    free:new Uint8Array(300*200).fill(1)};
  let now=10000,id=0,request=null,lastScan;
  const c=createRouteController({now:()=>now,wallClock:()=>now,requestPlan:q=>{request=q;}});
  function tick({tracks=[],missing=false,ready=true,floorAge=50,ticket=1,
      repeat=false,hit=3,rpm=0,estop=false,ms=100}={}) {
    now+=ms;
    const pose=[0,0,0];
    if (!repeat) {
      const points=Array.from({length:121},(_,i)=>[(i+300)%360,i===60?hit:3,47]);
      lastScan={id:++id,stamp:(now-50)/1000,period:.1,points,timed:true,
        scan_ticket:1,scan_odom:odom};
    }
    const floor={ticket,scanId:lastScan.id,stampMs:Math.round(lastScan.stamp*1000)+50-floorAge,
      points:[],motion:{ready,tracks}};
    const mapping={id:1,reset:{ticket:1},wheels_online:true,pose,odom_pose:odom,
      pose_stamp_ms:now-25,odom_stamp_ms:now-25,pose_received_ms:now-10,
      wheel_sample_id:now,wheel_stamp_ms:now-10};
    if (!missing) mapping.floor=floor;
    c.update({clock_ms:now,ros:{online:true},mapping,lidar:lastScan,ultrasonic_stop:'',
      drive:{armed:true,online:true,level:0,estop,fault:0,rpm:[rpm,rpm],
        rpm_stamp_ms:now-10,rpm_sample_id:now}},layout);
  }
  function take() {const q=request; request=null; return q;}
  function reply(q=take(),leg=straight) {
    if (!q) return;
    assert.deepEqual(q.goals,[goal]);
    return c.acceptPlan({generation:q.generation,mapId:q.mapId,legs:[leg],
      straight:[leg.length===1],pivotOrigin:q.pose.slice(0,2),adjusted:[]});
  }
  tick();
  c.start({goals:[goal],level:0});
  c.setGridId(1,grid);
  reply();
  assert.ok(c.command()[0]>0);
  return {c,tick,take,reply};
}

function yielding(c) {
  assert.deepEqual(c.command(),[0,0]);
  const s=c.status();
  assert.ok(s.running);
  assert.equal(s.nextGoal,0);
  assert.deepEqual(s.goals,[goal]);
  assert.equal(s.yielding,true);
  assert.match(s.reason,/Yielding to moving obstacle/);
}

test('an approaching track yields before the raw LiDAR brake would fire',()=>{
  const {c,tick}=fixture();
  tick({tracks:[crossing],rpm:10});
  yielding(c);
});

test('a rotated and translated odometry frame gives the same crossing decision',()=>{
  const {c,tick}=fixture([2,3,Math.PI/2]);
  tick({tracks:[{...crossing,x:2.62,y:3.62,vx:-1,vy:0}],rpm:10});
  yielding(c);
});

test('traffic off the route and unavailable or stale evidence do not initiate a yield',()=>{
  for (const input of [
    {tracks:[{...crossing,vx:1,vy:0}]},
    {tracks:[{...crossing,vy:-1}]},
    {tracks:[{...crossing,x:3.2}]},
    {tracks:[{...crossing,x:-1}]},
    {tracks:[crossing],floorAge:350},
    {tracks:[{...crossing,age:.35,predicted:true}]},
    {tracks:[crossing],ticket:2},
    {tracks:[crossing],ready:false},
    {missing:true},
  ]) {
    const {c,tick}=fixture();
    tick({...input,rpm:10});
    assert.ok(c.command()[0]>0,JSON.stringify(input));
    assert.ok(!c.status().yielding);
  }
});

test('replayed ticks, missing worker frames and two missed detections keep the drive stopped',()=>{
  for (const missing of [false,true]) {
    const {c,tick,reply}=fixture();
    tick({tracks:[crossing],rpm:10});yielding(c);
    for(let i=0;i<3;i++){
      tick({ms:25,repeat:true});reply();yielding(c);
    }
    // With the worker running, a missed detection produces a short
    // predicted continuation. A dropped worker frame carries no evidence.
    for (const age of [.10,.20]) {
      tick({ms:age===.10?25:100,missing,
        tracks:[{...crossing,y:crossing.y+age,predicted:true,age}]});
      reply();yielding(c);
    }
    tick({tracks:[{...crossing,y:-.32}]});reply();yielding(c);
  }
});

test('repeated ticks and two valid empty track lists cannot release a crossing',()=>{
  const {c,tick,reply}=fixture();
  tick({tracks:[crossing],rpm:10});yielding(c);
  tick();reply();yielding(c);
  for(let i=0;i<3;i++){
    tick({ms:25,repeat:true});reply();yielding(c);
  }
  tick({ms:25});reply();yielding(c);
  tick({tracks:[{...crossing,y:-.32}]});reply();yielding(c);
});

test('a stale alternate cannot divert a yield, and fresh replanning resumes the original goal',()=>{
  const {c,tick,take,reply}=fixture();
  tick({ms:200,rpm:10});
  const stale=take();
  assert.ok(stale);
  tick({tracks:[crossing],rpm:9});
  yielding(c);
  const alternate=[[0,1],[4,1],goal];
  reply(stale,alternate);
  yielding(c);
  assert.notDeepEqual(c.status().legs,[alternate]);

  // An empty lane by itself cannot reactivate a plan from before the hold.
  for(let i=0;i<6;i++){
    tick();
    assert.deepEqual(c.command(),[0,0]);
  }
  let resumed=false;
  for(let i=0;i<12;i++) {
    tick();reply();
    const cmd=c.command();
    if(cmd?.[0]>0){resumed=true;break;}
    assert.deepEqual(cmd,[0,0]);
  }
  assert.ok(resumed,c.status().reason);
  assert.ok(!c.status().yielding);
  assert.deepEqual(c.status().legs,[straight]);
  assert.equal(c.status().nextGoal,0);
});

test('a missing tracker never bypasses a raw obstacle, and E-stop wins during a yield',()=>{
  const raw=fixture();
  raw.tick({missing:true,hit:.28,rpm:10});
  assert.deepEqual(raw.c.command(),[0,0]);
  const {c,tick}=fixture();
  tick({tracks:[crossing],rpm:10});yielding(c);
  tick({tracks:[crossing],estop:true});
  assert.equal(c.command(),null);
  assert.equal(c.status().running,false);
  assert.match(c.status().reason,/E-stop/);
});
