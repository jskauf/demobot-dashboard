'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {createWaypointPlanner, createPersonFollower} = require('./web/map.js');
const layout = require('./geometry.json');
function demo({wall=false,level=0}={}) {
  let t=10000, id=0, queued=[], pose=[0,0,0], revision=7;
  const planner = createWaypointPlanner();
  const follower = createPersonFollower({requestPlan:q=>queued.push(q), now:()=>t,wallClock:()=>t});
  function map() {
    const free = new Uint8Array(10000).fill(1);
    if(wall)free[50*100+64]=0;
    planner.prepare({id:revision,width:100,height:100,step:.04,origin:[-2,-2,0],free});
  }
  const input = (extra={}) => ({
    clock_ms:t, drive:{level,online:true,armed:true,rpm:[0,0],rpm_stamp_ms:t-110},
    ros:{online:true},mapping:{pose,id:revision,pose_stamp_ms:t-50,pose_received_ms:t-45,reset:{ticket:1},wheels_online:true},
    lidar:{id:++id,stamp:(t-90)/1000,points:Array.from({length:50},(_,i)=>[i-25,4])},
    ...extra
  });
  map();
  follower.start(input(),layout,revision);
  const tick=(ms=100,p=pose,extra={})=>{ t+=ms;pose=p;follower.update(input(extra),layout,revision); };
  const look=(x=2.6,y=0,other=[],age=100)=>follower.observe([{x,y,radius:.25},...other],t-40,t-age);
  const empty=()=>follower.observe([],t-40,t-100,[]);
  const raw=(x,y=0)=>follower.observe([],t-40,t-100,[{x,y,radius:.25}]);
  const answer=()=>{while(queued.length){const q=queued.shift();assert.ok(q.directOnly);follower.acceptPlan({...planner.plan(q),generation:q.generation,mapId:q.mapId});}};
  const drive=()=>{const cmd=follower.command();answer();return cmd;};
  return {follower,drive,look,empty,raw,tick,input,answer,queued,changeGrid:()=>{revision++;map();tick();}};
}
test('no motion while searching, approach stops short, waiting never reverses',()=>{
  const d=demo();
  assert.deepEqual(d.drive(),[0,0]);
  d.look(2.2);
  assert.deepEqual(d.drive(),[0,0]);
  assert.ok(Math.abs(d.follower.status().segment[0]-.7)<.001);
  d.tick();assert.ok(d.drive()[0]>0);
  d.tick();d.look(1.82);assert.deepEqual(d.drive(),[0,0]);
  d.tick();d.look(1.6);assert.deepEqual(d.drive(),[0,0]);
  assert.ok(d.follower.status().active);
});
test('replans follow a walking target under a speed limit through grid refresh',()=>{
  const d=demo();let n=0;
  for(let i=0;i<30;i++){
    if(i===14)d.changeGrid();else d.tick(100,[.008*i,0,0]);
    if(i%2===0)d.look(2+i*.012);
    const cmd=d.drive();
    assert.ok(cmd,d.follower.status().reason);
    assert.ok(cmd[0]>=0 && cmd[0]<=.52 && Math.abs(cmd[1])<=.24);
    if(cmd[0]>0)n++;
  }
  assert.ok(n>=18,n);
});
test('right and left targets pivot in the correct direction; no blind reverse',()=>{
  for(const sign of [-1,1]) {
    const d=demo();d.look(2.5,.75*sign);d.drive();d.tick();
    const cmd=d.drive();assert.equal(cmd[0],0);assert.equal(Math.sign(cmd[1]),-sign);
  }
  const d=demo();d.look(-2,0);assert.deepEqual(d.drive(),[0,0]);assert.ok(d.follower.status().paused);
});
test('block a direct approach rather than substituting a detour',()=>{
  const d=demo({wall:true});d.look();d.drive();d.tick();
  assert.deepEqual(d.drive(),[0,0]);assert.match(d.follower.status().reason,/blocked/i);assert.ok(d.follower.status().active);
});
test('crossing people and unmatched observations pause without disarming follow',()=>{
  for(const interrupt of [d=>d.look(2.5,0,[{x:2.5,y:.52,radius:.28}]),d=>d.look(3.8)]) {
    const d=straight();d.tick();interrupt(d);d.answer();
    assert.deepEqual(d.drive(),[0,0]);
    assert.ok(d.follower.status().active && d.follower.status().paused);
    assert.equal(d.follower.status().segment,null);
  }
});
test('a person too close, sensor faults and position jumps revoke the lock',()=>{
  for (const stop of [
    d=>d.tick(450), d=>d.tick(50,[0,0,0],{ultrasonic_stop:'Proximity stop'}),
    d=>d.tick(50,[.45,0,0]), d=>d.tick(50,[0,0,0],{drive:{armed:false}}),
    d=>d.tick(50,[0,0,0],{mapping:{...d.input().mapping,reset:{ticket:9}}}),

  ]) {
    const d=demo();d.look();d.drive();d.tick();assert.ok(d.drive()[0]>0);
    d.tick();stop(d);d.answer();assert.equal(d.drive(),null);d.look();d.answer();assert.equal(d.drive(),null);
  }
  const d=demo();d.look(.85);assert.deepEqual(d.drive(),[0,0]);assert.ok(d.follower.status().paused);
});
test('target continuity survives detection reordering, but never jumps to an unrelated dot',()=>{
  const d=demo();d.look(2.5,0,[{x:2.6,y:1.4,radius:.2}]);d.drive();d.tick();d.drive();
  d.tick();d.look(2.6,1.4,[{x:2.5,y:.2,radius:.25}]);assert.equal(d.follower.status().target.y,.2);
  d.tick();d.look(2.6,1.4);assert.deepEqual(d.drive(),[0,0]);
  assert.ok(d.follower.status().paused);
});
test('normal RPM cadence and asynchronous grid arrival, with zero while waiting',()=>{
  const d=demo(); d.look(); d.drive(); d.tick();
  assert.ok(d.drive()[0]>0);
  const {drive,mapping}=d.input();
  d.tick(100,[0,0,0],{drive:{...drive,rpm_stamp_ms:9550},mapping:{...mapping,id:8}});
  assert.deepEqual(d.drive(),[0,0]);
  d.changeGrid();d.look();d.drive();
  d.tick();assert.ok(d.drive()[0]>0);
  d.tick(60,[0,0,0],{drive:{...drive,rpm_stamp_ms:9200}});
  assert.equal(d.drive(),null);
});
test('within one second only a nearby pair and a new plan can restore motion',()=>{
  const d=demo();d.look();d.drive();d.tick();assert.ok(d.drive()[0]>0);
  d.follower.miss();
  for(let i=0;i<6;i++){
    d.tick();d.follower.miss();
    assert.equal(d.follower.status().segment,null);
    assert.deepEqual(d.drive(),[0,0]);
  }
  d.raw(2.7,.1);
  assert.deepEqual(d.drive(),[0,0]);
  assert.ok(d.follower.status().paused);
  d.tick(160); d.look(2.78,.09);assert.deepEqual(d.drive(),[0,0]);
  assert.equal(d.follower.status().paused,false);
  d.tick();assert.ok(d.drive()[0]>0);
});
test('healthy armed search waits without a time limit before the first track',()=>{
  const d=demo();
  for(let i=0;i<120;i++){d.tick();d.empty();assert.deepEqual(d.drive(),[0,0]);}
  assert.ok(d.follower.status().active);
  d.tick();d.look();assert.deepEqual(d.drive(),[0,0]);
  d.tick();assert.ok(d.drive()[0]>0);
});
test('after a long wait require three consecutive observations of a single person anywhere in view',()=>{
  const d=straight();d.follower.miss();
  for(let i=0;i<120;i++){d.tick();d.empty();assert.deepEqual(d.drive(),[0,0]);}
  d.tick();d.look(4,0,[{x:2.5,y:1.3,radius:.25}]);assert.deepEqual(d.drive(),[0,0]);
  d.tick();d.raw(4);assert.deepEqual(d.drive(),[0,0]);assert.ok(d.follower.status().paused);
  d.tick();d.look(4);assert.deepEqual(d.drive(),[0,0]);assert.ok(d.follower.status().paused);
  d.tick();d.look(4);assert.deepEqual(d.drive(),[0,0]);assert.equal(d.follower.status().paused,false);
  d.tick();assert.ok(d.drive()[0]>0);
});
test('misses, stale positions and repeated frames keep search armed but cannot restore motion',()=>{
  for (const miss of [d=>d.follower.miss(),d=>d.look(2.5,0,[],480),d=>d.follower.observe([],10200,10120), d=>{}]) {
    const d=demo();d.look();d.drive();d.tick();assert.ok(d.drive()[0]>0);
    for(let i=0;i<16;i++){
      d.tick();miss(d);const cmd=d.drive();
      if(i>=2)assert.deepEqual(cmd,[0,0]);
    }
    assert.ok(d.follower.status().active && d.follower.status().paused);
    d.look();d.answer();assert.deepEqual(d.drive(),[0,0]);
  }
});
function straight(x=2.6) {
  const d=demo();d.look(x);d.drive();d.tick(70);
  const [v,w]=d.drive();assert.ok(v>0);assert.equal(w,0);
  return d;
}
test('only two fresh empty frames can continue straight, at reduced speed and original timestamp',()=>{
  const d=straight(),{stamp,deadline}=d.follower.status();
  for(let i=0;i<2;i++){
    d.tick(70);d.empty();
    const [v,w]=d.drive();assert.ok(v>0 && v<=.28);assert.equal(w,0);
    assert.equal(d.follower.status().stamp,stamp);assert.equal(d.follower.status().deadline,deadline);
  }
  d.tick(70);d.empty();assert.deepEqual(d.drive(),[0,0]);assert.ok(d.follower.status().paused);
  d.tick(40);assert.deepEqual(d.drive(),[0,0]);
});
test('a single missing frame cannot extend the original deadline',()=>{
  const d=straight();d.tick(80);d.empty();assert.ok(d.drive()[0]>0);
  d.tick(235);assert.deepEqual(d.drive(),[0,0]);assert.ok(d.follower.status().paused);
});
test('no continuation from a pivot, a near approach or a pending first plan',()=>{
  const pivot=demo();pivot.look(2.5,.75);pivot.drive();pivot.tick();assert.ok(pivot.drive()[1]);
  const pending=demo();pending.look();assert.deepEqual(pending.follower.command(),[0,0]);
  for(const d of [pivot,straight(1.84),pending]){
    d.tick(70);d.empty();d.answer();assert.deepEqual(d.drive(),[0,0]);
  }
});
test('Stop, obstacle and disarm override a continuation even before its deadline',()=>{
  for(const stop of [d=>d.follower.stop(),d=>d.tick(40,undefined,{ultrasonic_stop:'Obstacle'}),
    d=>d.tick(40,undefined,{drive:{armed:false}}),
    d=>d.tick(40,undefined,{lidar:{...d.input().lidar,points:[[0,.29],...d.input().lidar.points]}})]){
    const d=straight();d.tick(70);d.empty();assert.ok(d.drive()[0]>0);
    stop(d);const m=d.drive();assert.ok(m===null || m.every(n=>n===0));
  }
});
test('recovery rejects a different person, competing candidates, replayed observations or a stop',()=>{
  for (const interrupt of [d=>d.look(4.2),d=>d.look(2.6,0,[{x:2.55,y:.3,radius:.3}]),
      d=>d.follower.stop(), d=>d.follower.observe([{x:2.5,y:0,radius:.2}],9960,9900)]) {
    const d=demo();d.look();d.drive();d.tick();assert.ok(d.drive()[0]>0);
    d.follower.miss();d.tick();d.look(2.5);d.drive();d.tick();
    interrupt(d);d.answer();
    const cmd=d.drive();assert.ok(cmd===null||cmd.every(v=>v===0));
    assert.equal(d.follower.status().segment,null);
  }
});
test('sensor health and Stop still win during reacquisition',()=>{
  for (const cancel of [
    d=>d.follower.stop('Stop'),
    d=>d.tick(100,[0,0,0],{drive:{...d.input().drive,estop:true}}),
    d=>d.tick(100,[0,0,0],{ultrasonic_stop:'Obstacle'}),
    d=>d.tick(100,[0,0,0],{mapping:{...d.input().mapping,wheels_online:false}}),
    d=>d.tick(100,[0,0,0],{lidar:{...d.input().lidar,stamp:1}}),
  ]) {
    const d=demo();d.look();d.drive();d.tick();d.drive();d.follower.miss();
    d.tick();d.look();assert.deepEqual(d.drive(),[0,0]);
    cancel(d);assert.equal(d.drive(),null);
    d.look();d.tick();d.look();assert.equal(d.drive(),null);
  }
});
test('box center controls yaw at holding distance, with a deadband and capture-yaw compensation',()=>{
  for(const [imageX,imageYaw,sign] of [[.32,0,-1],[.7,0,1],[.5,0,0],[.521,0,0],[.4,-Math.atan(.1*1280/685),0]]) {
    const d=demo();
    d.follower.observe([{x:1.55,y:0,radius:.27,imageX,imageYaw}],9960,9900);
    d.drive();d.tick();
    const cmd=d.drive();
    assert.equal(cmd[0],0);assert.equal(Math.sign(cmd[1]),sign);assert.ok(Math.abs(cmd[1])<=.24);
  }
});
test('no angular correction sneaks into straight-only approval; turns need fresh clearance',()=>{
  const d=demo();d.look(2.6,.03);d.drive();d.tick();assert.equal(d.drive()[1],0);
  d.tick();d.look(2.6,.23);assert.deepEqual(d.drive(),[0,0]);
  d.tick();assert.deepEqual(d.drive(),[0,0]);assert.match(d.follower.status().reason,/wheels/);
  d.tick();d.look(2.6,.23);assert.deepEqual(d.drive(),[0,0]);
  d.tick();assert.deepEqual(d.drive(),[0,0]);
  d.tick();d.look(2.6,.23);assert.deepEqual(d.drive(),[0,0]);d.tick();
  const cmd=d.drive();assert.equal(cmd[0],0);assert.ok(cmd[1]<0);
});
test('a blocked pivot can only advance through a clear corridor toward verified turning space',()=>{
  const planner=createWaypointPlanner(),free=new Uint8Array(200*200).fill(1);
  const cell=(x,y)=>Math.floor((y+2)/.02)*200+Math.floor((x+2)/.02);
  free[cell(-.14,-.32)]=0;
  planner.prepare({width:200,height:200,step:.02,origin:[-2,-2,0],free});
  const plan=opts=>planner.plan({directOnly:true, pose:[0,0,0], radius:.452, footprint:layout.footprint,
    aim:1,advance:.7,allowApproach:true,obstacles:[],...opts});
  assert.equal(plan({advance:.19}).followStep.kind,'wait');
  assert.match(plan({allowApproach:false}).error,/Turn blocked/);
  const q=plan({});
  assert.equal(q.followStep.kind,'advance');
  assert.ok(q.followStep.d>=.25 && q.followStep.d<=.4);
  assert.equal(q.pivotOrigin,null);
  assert.equal(q.legs[0][0][1],0);
  assert.equal(plan({pose:[q.followStep.d,0,0]}).followStep.kind,'center');
  assert.equal(plan({aim:0,advance:.21}).followStep.kind,'forward');
  for(const opts of [{obstacles:[[.4,.01,0,'LiDAR']]},{remembered:[[.4,.01,0,'LiDAR']]}])
    assert.ok(plan(opts).error);
  free[cell(.32,.04)]=0;
  assert.ok(plan({}).error);
  assert.ok(plan({aim:0}).error);
});
test('camera center stays paired with its own ankles when another detection is discarded',()=>{
  const {locatePeople,smoothPeople}=require('./web/map.js');
  const joints=[[0,0,0],[0,0,0],[.453,.38,.86],[0,0,0],[.456,.565,.9],[0,0,0]];
  const leg=[-.045,-.02,0,.02,.045].map(d=>[2,.07+d]);
  const b=[.3,0,.58,.62,.9], other=[.7,0,.9,.65,.88];
  const p=locatePeople([other,b],[null,joints],leg,[0,0,.35]);
  const q=locatePeople([b,other],[joints,null],leg,[0,0,.35]);
  const a=smoothPeople(null,p,1,1,1000,0);
  const result=smoothPeople(a,q,2,2,1180,0);
  assert.equal(result.shown.length,1);
  assert.ok(Math.abs(result.shown[0].imageX-.44)<.0001);
  assert.equal(result.shown[0].imageYaw,.35);
});
test('camera determines position even without a matching scan and ignores conflicting depth',()=>{
  const {cameraPeople}=require('./web/map.js');
  const legs=[[[0,0,0],[0,0,0],[.455,.398,.95],[.514,.398,.95],[.455,.57,.95],[.514,.57,.95]]];
  const b=[[.36,.01,.62,.64,.93]],pose=[0,0,0];
  const where=scan=>cameraPeople(b,legs,scan,pose)[0];
  const base=where([]);
  assert.ok(base.x>1.9 && base.x<2.3);
  const leg=x=>[-.045,-.02,0,.02,.045].map(d=>[x,.066+d]);
  assert.deepEqual(where(leg(3.1)),base);
  const hint=where(leg(2));
  assert.ok(hint.x<base.x && base.x-hint.x<.1);
  assert.equal(cameraPeople(b,[null],leg(2),pose).length,0);
});
test('Medium pivots use full tracking turn gain',()=>{
  const d=demo({level:1});d.look(2.5,.75);d.drive();d.tick();
  assert.deepEqual(d.drive(),[0,-.38]);
});
test('ordinary range changes retain straight clearance and a new LiDAR obstacle holds zero',()=>{
  const d=straight(2.05);
  d.tick(100);d.look(2.18);assert.ok(d.drive()[0]>0);
  d.tick(80,undefined,{lidar:{...d.input().lidar,points:[[0,.29],...d.input().lidar.points]}});
  assert.deepEqual(d.drive(),[0,0]);assert.ok(d.follower.status().active);
});
test('Medium combines steering with approach, stays within wheel budget and brakes on a fresh side hit',()=>{
  const d=demo({level:1});
  d.look(2.55,.42);d.drive();d.tick();
  const [v,w]=d.drive();
  assert.ok(v>0 && w<0 && v+Math.abs(w)<=1);
  d.tick(70);d.empty();assert.deepEqual(d.drive(),[0,0]);
  const a=demo({level:1});
  a.look(2.55,.42);a.drive();a.tick();assert.ok(a.drive()[0]>0);
  a.tick(60,undefined,{lidar:{...a.input().lidar,points:[[63,.32],...a.input().lidar.points]}});
  assert.deepEqual(a.drive(),[0,0]);
});
test('no blended steering grant across unknown, occupied, live or remembered returns inside sweep',()=>{
  const planner=createWaypointPlanner(),free=new Uint8Array(200*200).fill(1);
  planner.prepare({width:200,height:200,step:.02,origin:[-2,-2,0],free},true);
  const plan=extra=>planner.plan({directOnly:true,tracking:true,pose:[0,0,0],radius:.452,footprint:layout.footprint,
      aim:-1,advance:.8,allowApproach:true,obstacles:[],...extra}).followStep?.kind;
  assert.equal(plan({}),'track');
  for(const k of ['obstacles','remembered'])assert.notEqual(plan({[k]:[[0,.60,0,'LiDAR']]}),'track');
  free[130*200+100]=0;
  assert.notEqual(plan({}),'track');
});
test('a clear updated grid is used on arrival, without waiting another telemetry interval',()=>{
  const d=demo({level:1});d.look();d.drive();d.tick();assert.ok(d.drive()[0]>0);
  d.tick(70,undefined,{mapping:{...d.input().mapping,id:8}});
  assert.deepEqual(d.drive(),[0,0]);
  d.follower.setGrid(8);d.answer();assert.ok(d.drive()[0]>0);
});
test('incomplete LiDAR drops plan, ignores old camera and duplicate scans, and cannot outlive Stop',()=>{
 const d=straight();d.tick(100,undefined,{lidar:{id:7,stamp:10,points:[]}});
 assert.deepEqual(d.drive(),[0,0]);assert.equal(d.follower.status().segment,null);
 assert.match(d.follower.status().reason,/LiDAR/);
 const scan=d.input().lidar;
 for(let i=0;i<3;i++){
   d.tick(70,undefined,{lidar:scan});d.look();assert.deepEqual(d.drive(),[0,0]);
   assert.match(d.follower.status().reason,/checking sensors/);
 }
 d.follower.stop('Stop');
 for(let i=0;i<5;i++){d.tick();d.look();assert.equal(d.drive(),null);}
});
test('persistent incomplete scans terminate Follow even with fresh target reports',()=>{
 const d=straight();
 for(let i=0;i<14;i++){
   d.tick(100,undefined,{lidar:{...d.input().lidar,points:[]}});d.look();
   const cmd=d.drive();assert.ok(cmd===null || cmd.every(n=>!n));
 }
 assert.equal(d.follower.status().active,false);
});
test('a sensor hold cannot bypass a fresh obstacle, hard fault or map reset',()=>{
 for(const fault of [d=>({drive:{...d.input().drive,estop:true}}),d=>({ros:{online:false}}),
     d=>({mapping:{...d.input().mapping,reset:{ticket:2}}}),d=>({ultrasonic_stop:'Obstacle'}),null]){
   const d=straight();
   d.tick(70,undefined,{lidar:{...d.input().lidar,points:[]}});assert.deepEqual(d.drive(),[0,0]);
   for(let i=0;i<7;i++){
     const scan=d.input().lidar;
     d.tick(100,undefined,fault?fault(d):{lidar:{...scan,points:[[0,.29],...scan.points]}});
     d.look();const cmd=d.drive();assert.ok(cmd===null||cmd.every(v=>!v));
   }
   if (fault) assert.equal(d.follower.status().active,false);
 }
});
