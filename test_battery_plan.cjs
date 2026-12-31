'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {createRouteController, createWaypointPlanner} = require('./web/map.js');
const layout = require('./geometry.json');
const home = [1, 0];

function fixture({level=0, voiceMove=false, directOnly=false, priorHits=[]}={}) {
  let t=10000, scan=0, q;
  const c=createRouteController({now:()=>t, wallClock:()=>t, directOnly, requestPlan:r=>{q=r;}});
  const map={width:200,height:200,step:.02,origin:[-2,-2,0],free:new Uint8Array(40000).fill(1)};
  const planner=createWaypointPlanner();
  planner.prepare(map);
  function tick({x=0, ms=100, range=3, repeat=false, drive={}, mapping={}, age=45, sonar=''}={}) {
    t+=ms;
    if (!repeat) scan++;
    const pose=[x,0,0];
    const points=Array.from({length:61},(_,i)=>[(i+330)%360,i===30?range:3,47]);
    c.update({clock_ms:t,ros:{online:true},ultrasonic_stop:sonar,
      drive:{level,armed:true,online:true,rpm:[0,0],rpm_stamp_ms:t-10,...drive},
      mapping:{id:1,reset:{ticket:7,pending:false},home:home.slice(),home_ticket:7,wheels_online:true,
        pose,pose_stamp_ms:t-15,pose_received_ms:t-10,odom_pose:pose,odom_stamp_ms:t-15,wheel_stamp_ms:t-20,...mapping},
      lidar:{id:scan,stamp:(t-age)/1000,period:.1,timed:true,scan_odom:pose,scan_ticket:7,points}},layout);
  }
  function answer(result) {
    const req=q;
    assert.ok(req);
    q=null;
    return c.acceptPlan({...(result ?? planner.plan(req)),mapId:req.mapId,generation:req.generation});
  }
  tick();
  c.start({level,goals:[[0,1]],loopToStart:!voiceMove&&!directOnly,voiceMove,startPose:[0,0,0],priorHits});
  c.setGridId(1,map);
  return {c,tick,map,answer,request:()=>q};
}

test('the handoff keeps obstacle memory, discards the loop and ignores in-flight replies',()=>{
  const {c,request,answer}=fixture({priorHits:[[-.6,0]]});
  const old=request();
  assert.equal(c.status().batteryHome,undefined);
  const target=home.slice();
  c.returnHome(target);
  target[0]=5;
  assert.equal(c.status().batteryHome,true);
  assert.equal(c.status().loopToStart,false);
  assert.equal(c.status().startPose,null);
  assert.equal(c.status().nextGoal,0);
  assert.deepEqual(c.status().goals,[home]);
  assert.equal(request().allowPartial,false);
  assert.deepEqual(request().remembered,[[-.6,0]]);
  assert.ok(request().generation>old.generation);
  c.acceptPlan({...old,legs:[[[0,1]]]});
  assert.deepEqual(c.command(),[0,0]);
  assert.ok(answer());
  assert.ok(c.command()[0]>0);
  assert.throws(()=>c.returnHome(home));
  assert.equal(c.command(),null);
});

test('only stopped Slow waypoint runs on the verified Home frame qualify',()=>{
  for (const mode of [{directOnly:true},{voiceMove:true},{level:1},{level:2}]) {
    const {c}=fixture(mode);
    assert.throws(()=>c.returnHome(home));
    assert.equal(c.status().batteryHome,undefined);
  }
  for (const sample of [{drive:{level:1}},{drive:{armed:false}},{drive:{estop:true}},{drive:{fault:true}},
    {drive:{rpm:[0,1]}},{drive:{rpm_stamp_ms:9500}},{mapping:{home:null}},{mapping:{home_ticket:6}},
    {mapping:{home:[.99,0]}},{mapping:{id:2}},{mapping:{wheels_online:false}},
    {mapping:{reset:{ticket:7,pending:true}}},{mapping:{frame_review:{id:2,ok:false}}},
    {age:460},{sonar:'Front center'}]) {
    const {c,tick}=fixture();
    tick(sample);
    assert.throws(()=>c.returnHome(home));
    assert.equal(c.command(),null);
    assert.equal(c.status().batteryHome,undefined);
  }
  const {c}=fixture();
  c.stop('operator');
  assert.throws(()=>c.returnHome(home));
  assert.equal(c.status().reason,'operator');
});

test('a partial, substitute, truncated or missing path cannot authorize any Home leg',()=>{
  for (const unsafe of [{partial:{offset:.01}},{adjusted:['substitute']},{pendingReturn:'blocked'},
    {exitOnly:true},{legs:[[[.99,0]]]},{legs:[[[NaN,0],home]]},{legs:[]},{legs:[[home],[home]]},
    {error:'no route'}]) {
    for (const replan of [false,true]) {
      const {c,tick,answer}=fixture();
      c.returnHome(home);
      if (replan) {
        answer();
        assert.ok(c.command()[0]>0);
        tick({ms:210});
      }
      answer({legs:[[home]],...unsafe});
      assert.equal(c.command(),null);
      assert.match(c.status().reason,/no complete route home/);
      assert.equal(c.status().nextGoal,0);
    }
  }
});

test('a new mapped obstacle forces a real substitute plan and aborts instead of accepting it',()=>{
  const {c,tick,answer,map,request}=fixture();
  c.returnHome(home);
  answer();
  assert.ok(c.command()[0]>0);
  const changed={...map,free:map.free.slice()};
  // The circle at Home clips this occupied cell. A slightly earlier stop
  // still fits inside the ordinary 15 cm waypoint tolerance.
  changed.free[100*changed.width+170]=0;
  tick({mapping:{id:2}});
  c.setGridId(2,changed);
  const p=createWaypointPlanner();
  p.prepare(changed);
  const substitute=p.plan(request());
  assert.equal(substitute.adjusted.length,1);
  assert.ok(Math.hypot(substitute.legs[0].at(-1)[0]-home[0],substitute.legs[0].at(-1)[1])<.15);
  answer(substitute);
  assert.equal(c.command(),null);
  assert.match(c.status().reason,/no complete route home/);
});

test('live hits, grid changes, reset and manual Stop still override the new goal',()=>{
  const {c,tick,answer,map}=fixture();
  c.returnHome(home);
  answer();
  assert.ok(c.command()[0]>0);
  tick({range:.31});
  assert.deepEqual(c.command(),[0,0]);
  tick({mapping:{id:2}});
  assert.deepEqual(c.command(),[0,0]);
  c.setGridId(2,map);
  assert.deepEqual(c.command(),[0,0]);
  for (const sample of [{drive:{estop:true}},{mapping:{home:[1,.1]}},{mapping:{home_ticket:8}},
    {mapping:{reset:{ticket:8,pending:false}}},null]) {
    const run=fixture();
    run.c.returnHome(home);
    run.answer();
    if (sample) run.tick(sample);
    else run.c.stop('operator');
    assert.equal(run.c.command(),null);
    assert.notEqual(run.c.status().reason,'Arrived home');
  }
});

test('arrival requires stationary wheels, stable odometry and a fresh complete scan',()=>{
  const {c,tick,answer,request}=fixture();
  c.returnHome(home);
  answer();
  for (const x of [.4,.8]) {
    tick({x});
    if (request()) answer();
    assert.ok(c.command()[0]>0);
  }
  for (const item of [{drive:{rpm:[1,1]}},{},{repeat:true},{repeat:true}]) {
    tick({x:.9,...item});
    if (request()) answer();
    assert.deepEqual(c.command(),[0,0]);
    assert.ok(c.status().running);
  }
  tick({x:.9});
  if (request()) answer();
  assert.equal(c.command(),null);
  const done=c.status();
  assert.equal(done.reason,'Arrived home');
  assert.equal(done.running,false);
  assert.equal(done.batteryHome,true);
  assert.equal(done.nextGoal,1);
});
