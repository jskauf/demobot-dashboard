'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {createRouteController,createWaypointPlanner}=require('./web/map.js');
const layout=require('./geometry.json');

function setup() {
  let now=10000, scan=0, pending;
  const c=createRouteController({now:()=>now,wallClock:()=>now,requestPlan:q=>pending=q});
  const p=createWaypointPlanner(), map={width:200,height:200,step:.02,origin:[-2,-2,0],
    free:new Uint8Array(40000).fill(1),unknown:new Uint8Array(40000)};
  p.prepare(map);
  function observe({x=-.115,y=.12,wheel=.008,ms=100,rpm=[0,0],hit,estop=false,armed=true,
      reset=false,same=false,old=false,sonar='',id=1,review}={}) {
    now+=ms;
    const points=Array.from({length:60},(_,i)=>[i*6,3,47]);
    if (hit) points.push(hit);
    if (!same) scan++;
    c.update({clock_ms:now,ros:{online:true},ultrasonic_stop:sonar,
      drive:{online:true,level:0,armed,estop,rpm,rpm_stamp_ms:now-15},
      lidar:{id:scan,stamp:(now-.5)/1000,points},
      mapping:{id,frame_review:review,pose:[x,y,0],odom_pose:[wheel,0,0],pose_stamp_ms:now-10,pose_received_ms:now,
        odom_stamp_ms:now-10,wheels_online:true,wheel_stamp_ms:old?9900:now-20,wheel_sample_id:scan,
        reset:{ticket:1,pending:reset}}},layout);
  }
  function answer() {
    if(!pending)return;
    const q=pending; pending=null;
    c.acceptPlan({...p.plan(q),generation:q.generation,mapId:q.mapId});
  }
  function step(o,reply=true) {observe(o); if(reply)answer();return c.command();}
  observe({x:0,y:0,wheel:0});
  c.start({level:0,goals:[[1,0],[1,.5]],loopToStart:true});
  c.setGridId(1,map);answer();c.command();answer();
  assert.ok(c.command()[0]>0);
  return {step,c,answer};
}

test('split correction pauses then replans to the same target with the original Home',()=>{
  const {step,c,answer}=setup();
  // Project the three ticks of the recorded shift into the original heading.
  for (const [x,y,wheel] of [[-.05,.058,.0026],[-.108,.124,.0053],[-.115,.12,.008]])
    assert.deepEqual(step({x,y,wheel,ms:25,rpm:[12,12]}),[0,0]);
  assert.match(c.status().reason,/checking map correction/);
  assert.deepEqual(step(),[0,0]);
  assert.deepEqual(step({same:true}),[0,0]);
  assert.deepEqual(step(),[0,0]);
  assert.deepEqual(step({},false),[0,0]);
  answer();
  assert.ok(c.command().some(Boolean));
  const state=c.status();
  assert.equal(state.nextGoal,0);
  assert.deepEqual(state.goals,[[1,0],[1,.5]]);
  assert.deepEqual(state.startPose,[0,0,0]);
});
test('fresh evidence must be consecutive and the new plan cannot bypass a live blocker',()=>{
  for(const opt of [{same:true},{old:true},{rpm:[2,2]},{sonar:'Front center'},{id:2}]) {
    const {step}=setup();
    assert.deepEqual(step(),[0,0]);
    assert.deepEqual(step(),[0,0]);
    for(let i=0;i<5;i++)assert.deepEqual(step(opt),[0,0]);
  }
  const {step}=setup();
  step();step();step();
  assert.deepEqual(step({hit:[0,.31,47]}),[0,0]);
});
test('timeout, E-stop, disarm, reset and operator stop cannot restart after a correction',()=>{
  for(const end of [{estop:true},{armed:false},{reset:true},{ms:2401},null]) {
    const {step,c}=setup();step();
    if (!end) c.stop('operator');
    assert.equal(step(end||{}),null);
    assert.equal(step(),null);
  }
});
test('a changing frame never resets the stall budget or counts as forward travel',()=>{
  const {step,c}=setup();
  for(let i=0;i<10;i++)assert.ok(step({x:0,y:0,wheel:0})?.[0]>0);
  assert.deepEqual(step({x:.09,y:0,wheel:0}),[0,0]);
  for(let i=0;i<10 && c.status().running;i++) step({x:.09,y:0,wheel:0});
  assert.match(c.status().reason,/did not advance/);
});
test('matched wheel movement without a frame change continues normally',()=>{
  const {step}=setup();
  for(let i=1;i<=20;i++)assert.ok(step({x:i*.01,y:0,wheel:i*.01,rpm:[11,11]})[0]>0);
});
test('a further shift while the new plan is pending requires a new stationary pair',()=>{
  const {step,c,answer}=setup();
  step();step();step();
  assert.deepEqual(step({x:-.19},false),[0,0]);
  answer();
  assert.deepEqual(c.command(),[0,0]);
  assert.deepEqual(step({x:-.19}),[0,0]);
  assert.ok(step({x:-.19}).some(Boolean));
});
test('a real timeout on unsettled scans never releases an old plan',()=>{
  const {step,c}=setup();
  step();
  for(let i=0;i<23;i++)assert.deepEqual(step({same:true}),[0,0]);
  assert.equal(step({same:true}),null);
  assert.match(c.status().reason,/map correction could not be verified/);
});
test('reviewed correction needs current wall proof, a settled blend and a replacement plan',()=>{
  const {step,c}=setup();
  const review={id:1,ok:false,settled:false};
  for(let i=0;i<4;i++)assert.deepEqual(step({review}),[0,0]);
  assert.match(c.status().reason,/current walls/);
  assert.deepEqual(step({review:{...review,ok:true,checked:10550}}),[0,0]);
  assert.deepEqual(step({review:{...review,ok:true,settled:true,checked:10200}}),[0,0]);
  const ready={id:1,ok:true,settled:true,checked:10750};
  assert.deepEqual(step({review:ready}),[0,0]);
  assert.ok(step({review:ready}).some(Boolean));
});
