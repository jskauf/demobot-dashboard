'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {createWaypointPlanner,createPersonFollower,tagPersonPoint}=require('./web/map.js');
const layout=require('./geometry.json');
const radius=Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055;
const rear=[-.52,-.21,0,'LiDAR']; // blocks blending but leaves the lane clear
const query={directOnly:true,tracking:true,tag:true,pose:[0,0,0],footprint:layout.footprint,
  radius,aim:0,error:0,advance:.85,allowApproach:true,obstacles:[rear]};
function map(cells=[],id=1) {
  const free=new Uint8Array(40000).fill(1),unknown=new Uint16Array(40000);
  for(const [x,y,isUnknown] of cells) {
    free[y*200+x]=0;
    if(isUnknown)unknown[y*200+x]=1;
  }
  return {id,width:200,height:200,step:.02,origin:[-2,-2,0],free,unknown};
}
function plan(cells,extra={}) {
  const p=createWaypointPlanner();
  p.prepare(map(cells),true);
  return p.plan({...query,...extra});
}

test('a blocked far end permits only a verified straight prefix with full stopping reserve',()=>{
  for (const unknown of [false,true]) {
    const cells=[[152,103,unknown]];
    const reply=plan(cells),d=reply.followStep.d;
    assert.equal(reply.followStep.kind,'forward');
    assert.ok(d>=.70 && d+.13+.055+.121<1.04);
    assert.deepEqual(reply.blocker.cell,[152,103]);
    assert.equal(reply.blocker.source,unknown?'unknown':'occupied');
    assert.ok(Math.abs(reply.blocker.alongM-1.05)<1e-8 && Math.abs(reply.blocker.lateralM-.07)<1e-8);
    assert.equal(plan(cells,{advance:d}).blocker,null);
    assert.equal(plan(cells,{advance:.55}).followStep.d,.55);
    assert.ok(plan(cells,{tag:false}).error);
    assert.ok(plan(cells,{allowApproach:false}).error);
  }
});
test('a live or remembered return cannot be crossed by any shortened approach',()=>{
  for(const source of ['lidar','remembered']) {
    const probe=(x,y)=>{
      const point=[x,y,0,'LiDAR'];
      return plan([],source==='lidar'?{obstacles:[rear,point]}:{remembered:[point]});
    };
    const reply=probe(.91,.08);
    assert.equal(reply.blocker.source,source);
    assert.ok(reply.followStep.d+.13+.055+.121<.91);
    assert.ok(Math.abs(reply.blocker.distanceM-Math.hypot(.91,.08))<1e-8);
    for(const [x,y] of [[.4,0],[.25,.26],[-.17,.265]]) {
      const blocked=probe(x,y);
      assert.match(blocked.error,/Path blocked/);
      assert.equal(blocked.blocker.source,source);
    }
  }
  assert.match(plan([[119,100,true]]).error,/Path blocked/);
  assert.match(plan([[119,100]]).error,/Path blocked/);
});

function scenario(rearHit=false) {
  let t=5000,id=1,radio;
  const planner=createWaypointPlanner(), pose=[0,0,0];
  planner.prepare(map(),true);
  const f=createPersonFollower({now:()=>t,wallClock:()=>t,readRange:()=>radio,
    requestPlan:q=>f.acceptPlan({...planner.plan(q),generation:q.generation,mapId:q.mapId})});
  function packet(rpm=[0,0],rpmAge=15,hits=[],age=60) {
    const points=Array.from({length:40},(_,i)=>[i-20,4]);
    if(rearHit)points.push([160,.605]);
    points.push(...hits);
    return {clock_ms:t,drive:{rpm,level:1,armed:true,online:true,rpm_stamp_ms:t-rpmAge},
      mapping:{id,pose,pose_stamp_ms:t-age,pose_received_ms:t-20,wheels_online:true,reset:{ticket:1}},
      ros:{online:true},lidar:{points,id:t,stamp:(t-age)/1000}};
  }
  f.start(packet(),layout,id);
  function tick(angle=0,{ms=50,meters=2.65,rpm,rpmAge,cells,hits,age,missing=false}={}) {
    t+=ms;
    if(cells) planner.prepare(map(cells,++id),true);
    radio={epoch:'run',meters,latest:meters,near:meters,age:35,at:t-35,height:80,spacing:13};
    f.update(packet(rpm,rpmAge,hits,age),layout,id);
    const x=.5-angle*685/1280;
    const p=tagPersonPoint([[x-.06,.01,x+.06,.98,.9]],pose,radio);
    if (missing) f.observe([],t-35,t-102,[],0);
    else f.observe([p],t-35,t-102,[p],1);
    return f.command();
  }
  return {tick,status:f.status};
}
test('prefix application exposes the obstruction and an immediate front hit revokes motion',()=>{
  const s=scenario(true);
  const [v,w]=s.tick(0,{cells:[[152,103,true]]});
  assert.ok(v>0 && w===0);
  assert.equal(s.status().maneuver,'forward');
  assert.ok(s.status().stepMeters<.74);
  assert.deepEqual(s.status().blocker.cell,[152,103]);
  assert.deepEqual(s.tick(0,{hits:[[0,.25]]}),[0,0]);
  assert.equal(s.status().blocker.source,'lidar');
  assert.ok(Math.abs(s.status().blocker.alongM-.301)<1e-6);
});
test('a short prefix never inherits the distant goal’s coasting allowance',()=>{
  const s=scenario(true);
  assert.ok(s.tick(0,{cells:[[132,101,true]]})[0]>0);
  const state=s.status();
  assert.ok(state.stepMeters>=.17 && state.stepMeters<.45);
  assert.ok(Math.abs(state.segment[0]-state.stepMeters)<1e-8);
  assert.deepEqual(s.tick(0,{missing:true}),[0,0]);
});
test('blocker coordinates follow a rotated world grid',()=>{
  const p=createWaypointPlanner();
  p.prepare({...map([[152,103,true]]),origin:[2,-2,Math.PI/2]},true);
  const reply=p.plan({...query,pose:[0,0,Math.PI/2],obstacles:[[.21,-.52,0,'LiDAR']]});
  assert.equal(reply.followStep.kind,'forward');
  assert.ok(Math.abs(reply.blocker.x+.07)<1e-8 && Math.abs(reply.blocker.y-1.05)<1e-8);
  assert.ok(Math.abs(reply.blocker.alongM-1.05)<1e-8);
});
test('only a continuing gentle curve can use the shorter sweep, with the usual brake on new risk',()=>{
  const cells=[[100,124]];
  for(const denied of [{rpm:[18,0]},{age:200},{hits:[[0,.25]]},{cells:[[110,100,true]]}]) {
    const s=scenario();
    for(let i=0;i<4;i++) assert.ok(s.tick(-.09)[0]>0);
    const [v,w]=s.tick(-.09,{cells,rpm:[18,8]});
    assert.equal(s.status().shortCurve,true,s.status().reason);
    assert.ok(v>0 && v<=.22 && w>0 && w<=.20);
    assert.deepEqual(s.tick(-.09,{rpm:[18,8],...denied}),[0,0]);
  }
  const start=scenario();
  assert.equal(start.tick(-.09,{cells})[0],0);
  assert.equal(start.status().shortCurve,false);
});
test('only fresh zero measured after a prior brake can save the second settling cycle',()=>{
  for(const args of [{},{rpm:[1,0]},{rpmAge:171},{ms:270,rpmAge:240},{age:180},{hits:[[0,.25]]}]) {
    const s=scenario(true);
    assert.ok(s.tick()[0]>0);
    assert.deepEqual(s.tick(0,{rpm:[9,9],meters:1.10}),[0,0]);
    const out=s.tick(.09,{meters:1.10,ms:160,...args});
    if (!Object.keys(args).length) assert.ok(out[0]===0 && out[1]<0,s.status().reason);
    else assert.deepEqual(out,[0,0],JSON.stringify(args));
  }
});
