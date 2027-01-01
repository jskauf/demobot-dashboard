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
      reset=false,same=false,old=false,sonar='',id=1,review,wall,rpmStamp}={}) {
    now+=ms;
    const points=Array.from({length:60},(_,i)=>[i*6,3,47]);
    if (hit) points.push(hit);
    if (!same) scan++;
    c.update({clock_ms:now,ros:{online:true},ultrasonic_stop:sonar,
      drive:{online:true,level:0,armed,estop,rpm,rpm_stamp_ms:rpmStamp??now-15},
      lidar:{id:scan,stamp:(now-.5)/1000,points},
      mapping:{id,frame_review:review,pose:[x,y,0],odom_pose:[wheel,0,0],pose_stamp_ms:now-10,pose_received_ms:now,
        wall_check:wall && {checked:now-20,...wall},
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

// No map-to-odom jump. A wall check must work independently of frame_review.
const parked={x:0,y:0,wheel:0};
const conflict=(epoch=1)=>({...parked,wall:{epoch,blocked:true,checked:0}});
const verified=(epoch=1)=>({...parked,wall:{epoch,blocked:false}});

test('a wall conflict brakes, waits for a fresh stationary pair and replans on the original route',()=>{
  const {step,c,answer}=setup();
  assert.deepEqual(step({...conflict(),rpm:[12,12]}),[0,0]);
  assert.match(c.status().reason,/Holding.*walls/);
  for(let i=0;i<30;i++)assert.deepEqual(step(conflict()),[0,0]);
  assert.deepEqual(step(verified()),[0,0]);
  assert.deepEqual(step({...verified(),same:true}),[0,0]);
  assert.deepEqual(step(verified()),[0,0]);
  assert.deepEqual(step(verified(),false),[0,0]);
  assert.equal(c.status().wallEpoch,undefined);
  answer();
  assert.ok(c.command()[0]>0);
  assert.equal(c.status().wallEpoch,1);
  assert.equal(c.status().nextGoal,0);
  assert.deepEqual(c.status().startPose,[0,0,0]);
  assert.deepEqual(c.status().goals,[[1,0],[1,.5]]);
  // Clear messages persist without proof once the supervisor has released.
  const clear={...parked,wall:{epoch:1,blocked:false,checked:0}};
  assert.ok(step(clear)[0]>0);
  assert.deepEqual(step({...clear,x:.10}),[0,0]);
  assert.match(c.status().reason,/checking map correction/);
  assert.equal(c.status().wallEpoch,1);
  c.stop('operator');
  c.start({level:0,goals:[[1,0]]});
  assert.equal(c.status().wallEpoch,undefined);
});
test('an already clear new epoch still retires the old plan, even when no command was in progress',()=>{
  const {step,c}=setup();
  c.stop('operator');
  c.start({level:0,goals:[[1,0]]});
  for(let i=0;i<3;i++)assert.deepEqual(step(verified(3)),[0,0]);
  assert.ok(step(verified(3))[0]>0);
  assert.equal(c.status().wallEpoch,3);
  assert.deepEqual(step(conflict(3)),[0,0]);
  assert.deepEqual(step(verified(3)),[0,0]);
  assert.deepEqual(step(verified(3)),[0,0]);
  // A later conflict invalidates even a plan that finished on this tick.
  assert.deepEqual(step(verified(4)),[0,0]);
  assert.equal(c.status().wallEpoch,3);
  assert.deepEqual(step(verified(4)),[0,0]);
  assert.deepEqual(step(verified(4)),[0,0]);
  assert.ok(step(verified(4))[0]>0);
  assert.equal(c.status().wallEpoch,4);
});
test('missing, old or invalid proof, a moving robot and a delayed grid cannot release a wall hold',()=>{
  for(const bad of [parked,...[0,10200,99999,NaN].map(checked=>({...parked,wall:{epoch:1,blocked:false,checked}})),
      {...verified(),rpm:[1,0]},{...verified(),old:true},{...verified(),sonar:'Front'},
      {...verified(),id:2},{...verified(),wall:{epoch:1,blocked:true}}]){
    const {step,c}=setup();
    step(conflict());
    for(let i=0;i<7;i++)assert.deepEqual(step(bad),[0,0]);
    assert.equal(c.status().wallEpoch,undefined);
    assert.equal(c.status().running,true);
  }
});
test('lost evidence cancels the in-flight plan and requires fresh checks and a new plan',()=>{
  const {step,c,answer}=setup();
  step(conflict());step(verified());step(verified());
  assert.deepEqual(step(parked,false),[0,0]);
  answer();
  assert.equal(c.status().wallEpoch,undefined);
  assert.deepEqual(step(verified()),[0,0]);
  assert.deepEqual(step(verified()),[0,0]);
  assert.ok(step(verified())[0]>0);
});
test('a repeated zero RPM sample or stale agreement cannot release a pending plan',()=>{
  const {step,c}=setup();
  step(conflict());
  const frozen={...verified(),rpmStamp:10290};
  for(let i=0;i<3;i++)assert.deepEqual(step(frozen),[0,0]);
  assert.deepEqual(step(verified()),[0,0]);
  assert.deepEqual(step({...parked,wall:{epoch:1,blocked:false,checked:10349}}),[0,0]);
  assert.equal(c.status().wallEpoch,undefined);
  assert.deepEqual(step(verified()),[0,0]);
  assert.deepEqual(step(verified()),[0,0]);
  assert.ok(step(verified())[0]>0);
});
test('a new wall check seen during a sensor outage remains latched on reconnect',()=>{
  const {step,c}=setup();
  assert.deepEqual(step({...conflict(),id:0}),[0,0]);
  for(let i=0;i<5;i++)assert.deepEqual(step(parked),[0,0]);
  assert.match(c.status().reason,/Holding.*walls/);
  assert.equal(c.status().wallEpoch,undefined);
});
test('wall clearance cannot bypass an expired or unsettled frame review',()=>{
  const {step,c}=setup();
  const review={id:7,ok:true,settled:true,checked:10350};
  step({...conflict(),review});
  for(let i=0;i<4;i++)assert.deepEqual(step(verified()),[0,0]);
  assert.deepEqual(step({...verified(),review}),[0,0]);
  assert.deepEqual(step({...verified(),review:{...review,checked:10780,settled:false}}),[0,0]);
  assert.equal(c.status().wallEpoch,undefined);
  const clear={...verified(),review:{...review,checked:10880}};
  assert.deepEqual(step(clear),[0,0]);
  assert.ok(step(clear)[0]>0);
  assert.equal(c.status().wallEpoch,1);
});
test('Stop, faults, reset, disarm and the wall deadline cannot be undone by a later agreement',()=>{
  for(const end of [{estop:true},{armed:false},{reset:true},null,'timeout']) {
    const {step,c}=setup();
    step(conflict());
    if(end==='timeout'){
      for(let i=0;i<79;i++)assert.deepEqual(step(conflict(1+Math.floor(i/20))),[0,0]);
      assert.equal(step(verified(4)),null);
      assert.match(c.status().reason,/walls could not be verified/);
    }else{
      step(verified());step(verified());
      if(!end)c.stop('operator');
      assert.equal(step({...verified(),...end}),null);
    }
    assert.equal(step(verified()),null);
    assert.equal(c.status().wallEpoch,undefined);
  }
});
test('a blocked voice request ends instead of waiting to move',()=>{
  const {step,c}=setup();
  c.stop('operator');
  c.start({level:0,voiceMove:true,goals:[[1,0]],startPose:[0,0,0]});
  assert.equal(step(conflict()),null);
  assert.match(c.status().reason,/Voice move stopped/);
  assert.equal(step(verified()),null);
});

test('late continuous wall confirmation can finish within the original review window',()=>{
  const {step,c,answer}=setup();
  const base={id:4,stamp:10172,ok:false,settled:false};
  assert.deepEqual(step({review:base}),[0,0]);
  for(let i=1;i<=22;i++){
    const ok=i===4 || i===5 || i===9;
    const review={...base,ok,checked:10150+100*i};
    assert.deepEqual(step({review}),[0,0]);
  }
  const proof={...base,ok:true,started:12483,checked:12460};
  for(let i=0;i<3;i++)assert.deepEqual(step({review:proof}),[0,0]);
  assert.match(c.status().reason,/stable wall match/);
  const settled={...proof,settled:true,checked:12750};
  assert.deepEqual(step({review:settled},false),[0,0]);
  assert.deepEqual(step({review:settled},false),[0,0]);
  answer();
  assert.ok(c.command().some(Boolean));
  assert.equal(c.status().nextGoal,0);
  assert.deepEqual(c.status().goals,[[1,0],[1,.5]]);
  assert.deepEqual(c.status().startPose,[0,0,0]);
});
test('review changes cannot extend the deadline and a late proof cannot restart a canceled route',()=>{
  for (const reset of [false,true]){
    const {step,c}=setup();
    let review={id:4,stamp:10175,settled:false,ok:false};
    for(let i=0;i<32;i++){
      if(reset && i===23)review={...review,id:5,stamp:12480};
      assert.deepEqual(step({review}),[0,0]);
    }
    assert.equal(step({review:{...review,ok:true,settled:true,checked:13380}}),null);
    assert.ok(!c.status().running);
    assert.equal(step({review:{...review,ok:true,settled:true,checked:13480}}),null);
  }
});
test('a late review cannot override a new obstruction, reset, E-stop, disarm or operator stop',()=>{
  for(const end of [{hit:[0,.26,47]},{reset:true},{estop:true},{armed:false},null]){
    const {step,c}=setup();
    let review={id:5,stamp:10175,ok:false,settled:false};
    for(let i=0;i<25;i++)assert.deepEqual(step({review}),[0,0]);
    review={...review,ok:true,settled:true,checked:12660};
    assert.deepEqual(step({review}),[0,0]);
    if(!end)c.stop('operator');
    const cmd=step({review,...end});
    if(end?.hit)assert.deepEqual(cmd,[0,0]);
    else {assert.equal(cmd,null);assert.equal(step({review}),null);}
  }
});
