'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {createWaypointPlanner,createPersonFollower,tagPersonPoint}=require('./web/map.js');
const layout=require('./geometry.json');
const mpsPerRpm=2*Math.PI*layout.wheel_radius_m/60;

// 40 Hz wheel receipt loop with a 20 Hz independent camera. The odometry
// frame remains continuous even when the map rotates or translates.
function rig() {
  const planner=createWaypointPlanner();
  planner.prepare({id:1,width:500,height:500,step:.02,origin:[-3,-5,0],
    free:new Uint8Array(250000).fill(1)},true);
  let t=5000, wheel=0, odom=[0,0,0], rpm=[0,0], radio;
  const follower=createPersonFollower({now:()=>t,wallClock:()=>t,readRange:()=>radio,
    requestPlan:q=>follower.acceptPlan({...planner.plan(q),mapId:q.mapId,generation:q.generation})});
  function telemetry(pose,hits,age) {
    return {clock_ms:t,drive:{armed:true,online:true,level:1,rpm,rpm_stamp_ms:t-10,rpm_sample_id:++wheel},
      ros:{online:true},mapping:{id:1,reset:{ticket:1},pose,odom_pose:odom,pose_stamp_ms:t-30,
        odom_stamp_ms:t-age,pose_received_ms:t-20,wheels_online:true},
      lidar:{id:t,stamp:(t-55)/1000,points:[...hits,...Array.from({length:50},(_,i)=>[i-25,4])]}};
  }
  follower.start(telemetry(odom,[],30),layout,1);
  return function tick({frame=true,angle=0,meters=1.34,radial=0,verified=true,near=meters,
                       hits=[],age=30,mapYaw=0,walkerX,walkerSpeed=0,block=t,coast=false}={}) {
    t+=25;
    const travel=.025*(rpm[0]+rpm[1])/2*mpsPerRpm;
    odom=[odom[0]+travel*Math.cos(odom[2]),odom[1]+travel*Math.sin(odom[2]),
      odom[2]+.025*mpsPerRpm*(rpm[1]-rpm[0])/layout.wheel_track_m];
    const pose=[odom[0],odom[1],odom[2]+mapYaw];
    if (walkerX!==undefined) {
      meters=walkerX-odom[0];
      radial=walkerSpeed-travel/.025;
      near=meters;
    }
    radio={at:t-10,age:10,height:80,spacing:13,epoch:'live',block,approachScale:1,
      near,latest:meters,meters,positionMeters:meters,positionMps:radial};
    follower.update(telemetry(pose,hits,age),layout,1);
    if (coast) follower.coast(t-30);
    else if (frame) {
      const x=.5-angle*685/1280;
      const point=tagPersonPoint([[x-.07,0,x+.07,.99,.98]],pose,radio);
      point.identityVerified=verified;
      point.trackId=1;
      point.exposureOffsetMs=16;
      follower.observe([point],t-30,t-90,[point],1);
    }
    const motion=follower.command();
    assert.ok(motion,follower.status().reason);
    const [v,w]=motion;
    assert.ok(v>=0 && Math.abs(w)<=.625 && v+.6*Math.abs(w)<=.520000001);
    rpm=[Math.round((v+.6*w)*40),Math.round((v-.6*w)*40)];
    follower.dispatch(v,w,t,t+120);
    return {...follower.status(),v,w,meters,rpm};
  };
}

test('wearer speed adds wheel travel to relative tag rate and follows a moving wearer without stop/start',()=>{
  const tick=rig(), walk=.08, front=Math.max(...layout.footprint.map(p=>p[0]));
  let out,walkerX=front+1.20;
  for(let i=0;i<400;i++){
    walkerX+=walk*.025;
    out=tick({walkerX,walkerSpeed:walk,frame:i%2===0});
    if(i>60) {
      assert.ok(Math.abs(out.wearerMps-walk)<.015,out.wearerMps);
      assert.ok(out.v>0 && out.w===0);
    }
  }
  assert.ok(Math.abs(out.v*40*mpsPerRpm-walk)<.015,out.v);
  assert.ok(out.meters-front>1 && out.meters-front<1.15,out.meters-front);
  for(let i=0;i<400;i++) out=tick({walkerX,frame:i%2===0});
  assert.equal(out.reason,'Holding distance');
  assert.ok(Math.abs(out.meters-front-1)<.01,out.meters-front);
});

test('only verified fresh independent radio rounds feed speed matching',()=>{
  for(const props of [{verified:false},{age:220},{block:1}]) {
    const tick=rig();
    for(let i=0;i<14;i++) assert.equal(tick(props).wearerMps,null);
  }
  const outbound=rig(),inbound=rig();
  let a,b;
  for(let i=0;i<15;i++) {
    a=outbound({radial:.12});
    b=inbound({radial:-.14});
  }
  assert.ok(a.v>b.v);
  assert.equal(outbound({near:.8}).v,0);
  assert.equal(inbound({hits:[[0,.20]]}).v,0);
});

for(const side of [-1,1]) test('lateral motion anticipates a verified crossing and stops leading on reversal, side '+side,()=>{
  const tick=rig(), baseline=rig();
  let out,slow;
  for(let i=0;i<=4;i++) {
    const angle=side*i*.009;
    out=tick({meters:1.08,angle,frame:i%2===0});
    slow=baseline({meters:1.08,angle,frame:i%2===0,verified:false});
  }
  assert.ok(side*out.steeringLead>0);
  assert.ok(Math.abs(out.target.lead+out.steeringLead)<=.20);
  assert.ok(side*out.w<0);
  assert.equal(slow.w,0);
  assert.equal(out.v,0);
  const back=tick({meters:1.08,angle:side*.01});
  assert.equal(back.steeringLead,0);
  assert.equal(back.w,0);
});

test('a map yaw correction or missing exposure cannot create a crossing lead',()=>{
  const tick=rig();
  let out;
  for(let i=0;i<10;i++) {
    out=tick({mapYaw:.01*i,angle:0,meters:1.08});
    assert.ok(Math.abs(out.steeringLead)<1e-8);
    assert.equal(out.w,0);
  }
  out=tick({coast:true,meters:1.08});
  assert.equal(out.wearerMps,null);
  assert.equal(out.wearerYawRate,null);
  assert.equal(out.steeringLead,0);
});
