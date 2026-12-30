'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {createPersonFollower,createWaypointPlanner,tagPersonPoint} = require('./web/map.js');
const layout = require('./geometry.json');

// Exercise the same synchronous planner and dispatch acknowledgements as the
// Pi worker. Prescribe a relative image trajectory to isolate controller steps.
// Wheel targets below are an idealized feedback model, not measured travel.
function replay(geometry=layout) {
  const planner = createWaypointPlanner();
  planner.prepare({id:1,width:400,height:400,step:.02,origin:[-4,-4,0],
    free:new Uint8Array(160000).fill(1)},true);
  let t=5000, range, pose=[0,0,0], rpm=[0,0], wheel=0;
  const f = createPersonFollower({now:()=>t,wallClock:()=>t,readRange:()=>range,
    requestPlan:q=>f.acceptPlan({...planner.plan(q),mapId:q.mapId,generation:q.generation})});
  function telemetry(hits=[]) {
    return {clock_ms:t,drive:{armed:true,online:true,level:1,rpm,rpm_stamp_ms:t-10,rpm_sample_id:++wheel},
      ros:{online:true},mapping:{id:1,reset:{ticket:1},pose,odom_pose:pose,pose_stamp_ms:t-45,
        odom_stamp_ms:t-45,pose_received_ms:t-40,wheels_online:true},
      lidar:{id:Math.floor(t/100),stamp:(Math.floor(t/100)*100-55)/1000,
        points:[...hits,...Array.from({length:50},(_,i)=>[i-25,4])]}};
  }
  f.start(telemetry(),geometry,1);
  return function step(degrees,{frame=true,meters=2.65,near=meters,hits=[],ms=25}={}) {
    t+=ms;
    const step=ms*.001*2*Math.PI*layout.wheel_radius_m/60;
    const travel=(rpm[0]+rpm[1])*.5*step;
    pose=[pose[0]+travel*Math.cos(pose[2]),pose[1]+travel*Math.sin(pose[2]),
      pose[2]+(rpm[1]-rpm[0])*step/layout.wheel_track_m];
    range={at:t-10,age:10,height:80,spacing:13,epoch:'1',near,latest:meters,meters};
    f.update(telemetry(hits),geometry,1);
    if (frame) {
      const x=.5-degrees*Math.PI/180*685/1280;
      const point=tagPersonPoint([[x-.07,0,x+.07,.99,.98]],pose,range);
      f.observe([point],t-40,t-100,[point],1);
    }
    const motion=f.command();
    assert.ok(motion,f.status().reason);
    const [v,w]=motion;
    assert.ok(v>=0 && Math.abs(w)<=.625 && v+.6*Math.abs(w)<=.520000001);
    const wheels=[(v+.6*w)*40,(v-.6*w)*40];
    rpm=wheels.map(Math.round);
    f.dispatch(v,w,t,t+120);
    return {v,w,wheels,state:f.status(),pose};
  };
}

for (const side of [-1,1]) test('40 Hz approach, turn and return blend continuously, side '+side,()=>{
  const step=replay();
  let previous, pivot=false, maxTurn=0;
  for (let ms=25;ms<=3000;ms+=25) {
    const angle=Math.max(0,27-Math.abs((ms-650)*.028-27));
    const out=step(side*angle,{frame:ms%50===25});
    assert.equal(out.state.maneuver,'track');
    assert.ok(out.v || out.w);
    if(ms>=600) {
      assert.ok(40*Math.abs(out.v-previous.v)<3,'abrupt forward step at '+ms);
      assert.ok(out.wheels.every((rpm,i)=>Math.abs(rpm-previous.wheels[i])<4),'wheel step at '+ms);
    }
    if(angle>23) {
      assert.equal(out.v,0);
      assert.ok(out.w*side<0);
      pivot=true;
    }
    maxTurn=Math.max(maxTurn,Math.abs(out.w));
    previous=out;
  }
  assert.ok(pivot);
  assert.equal(maxTurn,.625);
  assert.equal(previous.v,.52);
  assert.equal(previous.w,0);
});

test('a moving curve stops immediately for a new obstacle or close tag',()=>{
  for(const danger of [{hits:[[0,.25]]},{near:.8}]) {
    const step=replay();
    let out;
    for(let i=0;i<15;i++) out=step(6);
    assert.ok(out.v>0 && out.w<0);
    const stopped=step(6,danger);
    assert.deepEqual(stopped.wheels,[0,0]);
  }
});

test('a gradual approach tapers into a hold without creeping forward',()=>{
  const step=replay();
  const front=Math.max(...layout.footprint.map(p=>p[0]));
  let prior;
  for(let ms=25;ms<=4700;ms+=25) {
    const meters=2.7-1.65*Math.min(1,Math.max(0,(ms-650)/3900));
    const out=step(0,{meters,frame:ms%50===25});
    if(ms>650) assert.ok(40*Math.abs(out.v-prior.v)<2.5);
    if(meters<front+1) assert.equal(out.v,0);
    prior=out;
  }
  assert.equal(prior.state.reason,'Holding distance');
});

for (const extension of [0,.08]) test('tagged Follow holds 1 m from the front and resumes at 1.15 m, extension '+extension,()=>{
  const geometry={...layout,footprint:layout.footprint.map(([x,y])=>[x>0?x+extension:x,y])};
  const front=Math.max(...geometry.footprint.map(p=>p[0]));
  const step=replay(geometry);
  // Close the loop on simulated wheel travel toward a stationary wearer.
  let meters=2.6, out;
  for(let i=0;i<800;i++) {
    out=step(0,{meters,frame:i%2===0});
    meters=2.6-out.pose[0];
    if(out.state.reason==='Holding distance') break;
  }
  assert.equal(out.state.reason,'Holding distance');
  assert.ok(Math.abs(meters-front-1)<.01,meters-front);
  for (const gap of [1,1.05,1.14,1.10,1.149]) {
    for(let i=0;i<6;i++) assert.equal(step(0,{meters:front+gap}).v,0);
  }
  for(let i=0;i<6;i++) out=step(0,{meters:front+1.16});
  assert.ok(out.v>0);
  assert.deepEqual(step(0,{meters:front+1.16,near:.949}).wheels,[0,0]);
});
