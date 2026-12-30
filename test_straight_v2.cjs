'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {createPersonFollower,createWaypointPlanner,tagPersonPoint}=require('./web/map.js');
const layout=require('./geometry.json');

// Isolate the control decisions at one pose, below the stall interval.
// This unmasked beam lands ~56 cm from the axle, behind its padded tail.
// The measured hit precludes a moving turn but permits a straight lane.
function constrained({remembered=false}={}) {
  const planner=createWaypointPlanner(), pose=[0,0,0];
  planner.prepare({id:1,width:200,height:200,step:.02,origin:[-2,-2,0],
    free:new Uint8Array(40000).fill(1)},true);
  let t=10000, radio, grant, request;
  const follower=createPersonFollower({now:()=>t,wallClock:()=>t,readRange:()=>radio,
    requestPlan:q=>{
      request=q;
      const result=planner.plan(q);
      grant=result.followStep?.kind;
      follower.acceptPlan({...result,mapId:q.mapId,generation:q.generation});
    }});
  function data(rpm,front) {
    const points=Array.from({length:45},(_,i)=>[i-22,4]);
    if (!remembered || t<=10050) points.push([160,.605]);
    if (front) points.push([0,.24]);
    return {clock_ms:t,drive:{level:1,armed:true,online:true,rpm,rpm_stamp_ms:t-10},
      ros:{online:true},mapping:{id:1,reset:{ticket:1},pose,pose_stamp_ms:t-60,
        pose_received_ms:t-55,wheels_online:true},lidar:{id:t,stamp:(t-60)/1000,points}};
  }
  follower.start(data([0,0],false),layout,1);
  function tick(angle,{meters=2.7,rpm=[15,15],front=false}={}) {
    t+=50;
    radio={epoch:'test',height:80,spacing:13,at:t-35,age:35,near:meters,latest:meters,meters};
    follower.update(data(rpm,front),layout,1);
    const x=.5-angle*685/1280;
    const p=tagPersonPoint([[x-.06,.01,x+.06,.99,.9]],pose,radio);
    follower.observe([p],t-35,t-102,[p],1);
    return follower.command();
  }
  for(let i=0;i<4;i++){
    const [v,w]=tick(0,{rpm:[i*3,i*3]});
    assert.ok(v>0 && w===0);
  }
  assert.equal(grant,'forward');
  assert.ok(request.remembered.some(([x,y])=>x<0 && Math.abs(Math.hypot(x,y)-.56)<.01));
  if (remembered) assert.equal(request.obstacles.length,0);
  return {tick,status:follower.status,grant:()=>grant};
}

test('a running straight approach stays zero-yaw through small camera corrections',()=>{
  for(const side of [-1,1]) for(const remembered of [false,true]){
    const d=constrained({remembered});
    for (const angle of [.016,.032,.045,.052,.056,.06,.065,.065,.065,.065,.065]) {
      const [v,w]=d.tick(side*angle);
      assert.ok(v>0 && v<=.52,d.status().reason);
      assert.equal(w,0);
      assert.equal(d.grant(),'forward');
    }
    assert.ok(Math.abs(d.status().bearingError-side*.065)<.001);
    assert.equal(d.status().preferStraight,true);
  }
});
test('a larger error still brakes and requires measured standstill before pivoting',()=>{
  const d=constrained();
  for(const a of [.04,.065,.12,.18]) d.tick(a);
  for(const rpm of [[15,15],[2,1],[0,-1]]) {
    assert.deepEqual(d.tick(.18,{rpm}),[0,0]);
    assert.match(d.status().reason,/wheels to stop/);
  }
  assert.deepEqual(d.tick(.18,{rpm:[0,0]}),[0,0]);
  const [v,w]=d.tick(.18,{rpm:[0,0]});
  assert.equal(v,0);
  assert.ok(w<0 && w>=-.38);
  assert.equal(d.grant(),'center');
});
test('a new front obstacle immediately revokes straight motion during a small correction',()=>{
  const d=constrained();
  for(const a of [.02,.04,.05,.06,.065,.065]) assert.ok(d.tick(a)[0]>0,d.status().reason);
  assert.deepEqual(d.tick(.065,{front:true}),[0,0]);
  assert.deepEqual(d.tick(.065,{front:true}),[0,0]);
});
test('a subtle error never grants forward travel inside the holding distance',()=>{
  const d=constrained();
  for(const a of [.02,.04,.05,.06,.065,.065]) assert.ok(d.tick(a)[0]>0,d.status().reason);
  for(const rpm of [[12,12],[0,0],[0,0],[0,0]]) {
    assert.equal(d.tick(.065,{rpm,meters:1.1})[0],0);
  }
});
test('a straight correction keeps the moving hysteresis until the approach budget runs out',()=>{
  const d=constrained();
  for(const a of [.02,.04,.05,.06,.065,.065]) assert.ok(d.tick(a)[0]>0,d.status().reason);
  // The remaining budget at 1.20 m is between the 17 cm continuation
  // threshold and the 32 cm needed to start a new approach.
  for (const meters of [2.2,1.85,1.5,1.24,1.2]) {
    const [v,w]=d.tick(.065,{meters});
    assert.ok(v>0,d.status().reason);
    assert.equal(w,0);
  }
  assert.equal(d.tick(.065,{meters:1.1})[0],0);
});
