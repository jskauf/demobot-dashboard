'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {createWaypointPlanner,createRouteController} = require('./web/map.js');
const layout = require('./geometry.json');
const radius = Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055;

// Exercise the synchronous planner used by Follow, including new grid ids.
function scenario(cells=[]) {
  let t=10000, id=0, delayed=false, request, reply;
  const planner=createWaypointPlanner();
  const intent={tracking:true,tag:true,error:.065,aim:1,advance:.8,allowApproach:true};
  const route=createRouteController({directOnly:true,now:()=>t,wallClock:()=>t,requestPlan:q=>{
    request={...q,...intent};
    reply={...planner.plan(request),generation:q.generation,mapId:q.mapId};
    if (!delayed) route.acceptPlan(reply);
  }});
  function grid(blocks) {
    const free=new Uint8Array(40000).fill(1);
    for(const [x,y] of blocks) free[Math.floor((y+2)/.02)*200+Math.floor((x+2)/.02)]=0;
    planner.prepare({id:++id,width:200,height:200,step:.02,origin:[-2,-2,0],free},true);
    route.setGridId(id);
  }
  function tick({pose=[0,0,0],odom=pose,rpm=[0,0],hits=[],ms=50,wheel=t,stamp,scanAge=40}={}) {
    t+=ms;
    route.update({clock_ms:t,drive:{level:1,online:true,armed:true,rpm,rpm_stamp_ms:t-10,rpm_sample_id:wheel},
      ros:{online:true},mapping:{id,pose,odom_pose:odom,odom_stamp_ms:stamp??t-20,
        pose_stamp_ms:t-20,pose_received_ms:t-10,wheels_online:true,reset:{ticket:1}},
      lidar:{id:t,stamp:(t-scanAge)/1000,points:[...hits,...Array.from({length:40},(_,i)=>[i-20,4])] }},layout);
  }
  function command() {
    const cmd=route.command(intent);
    if (cmd) route.followOutput(...cmd);
    return cmd;
  }
  const start=()=>route.start({level:1,goals:[[.8,0]]});
  route.beginFollowSession();
  grid(cells);
  tick();
  return {tick,start,command,grid,intent,route,request:()=>request,reply:()=>reply,
    delay:value=>{delayed=value;}};
}

test('a mapped rear point outside a short arc permits bounded continuous steering',()=>{
  const d=scenario([[-.61,.01]]);
  d.intent.aim=0;d.start();
  assert.equal(d.reply().followStep.limited,true);
  assert.ok(d.command()[0]>0);
  for(const direction of [1,-1]) {
    d.intent.aim=direction;
    d.tick();
    const [v,w]=d.command();
    assert.ok(v>0 && v<=.32 && w*direction<0 && Math.abs(w)<=.38);
    assert.ok(v+.6*Math.abs(w)<=.52);
  }
  d.grid([[-.61,.01],[.21,.01]]);
  d.tick();
  assert.deepEqual(d.command(),[0,0]);
});
test('small pivot checks the actual footprint and revokes old grants on fresh returns',()=>{
  const d=scenario([[.41,.01]]);
  d.intent.advance=0;d.intent.allowApproach=false;
  d.start();
  assert.equal(d.reply().followStep.kind,'center');
  assert.equal(d.reply().followStep.limited,true);
  const [v,w]=d.command();
  assert.equal(v,0);assert.ok(w<0 && w>=-.38);
  d.tick({hits:[[40,.32]]});
  assert.deepEqual(d.command(),[0,0]);
  assert.match(d.route.status().reason,/blocked/);
});
test('a stale asynchronous narrow grant cannot move on a new pose or scan',()=>{
  const d=scenario([[-.61,.01]]);
  d.delay(true);d.start();
  const old=d.reply();
  d.tick({hits:[[0,.29]]});
  d.route.acceptPlan(old);
  assert.deepEqual(d.command(),[0,0]);
  assert.notEqual(d.reply().generation,old.generation);
  d.route.acceptPlan(old);
  assert.deepEqual(d.command(),[0,0]);
});
test('new occupancy waits for its own observation before planning',()=>{
  const d=scenario();
  d.start();assert.ok(d.command()[0]>0);
  const old=d.request();
  d.grid([]);
  assert.equal(d.request(),old);
  assert.deepEqual(d.command(),[0,0]);
  d.tick({pose:[.02,0,0],hits:[[0,.25]]});
  assert.equal(d.request().mapId,2);
  assert.deepEqual(d.request().pose,[.02,0,0]);
  assert.deepEqual(d.command(),[0,0]);
});
test('narrow sweeps require fresh LiDAR and bounded measured wheel speed',()=>{
  for (const change of [{scanAge:250},{rpm:[17,-17]},{rpm:[26,20]}]) {
    const d=scenario([[-.61,.01]]);
    d.start();assert.ok(d.command()[0]>0);
    d.tick(change);assert.deepEqual(d.command(),[0,0]);
    d.tick();assert.ok(d.command()[0]>0);
  }
});
test('a rear corner swept during rotation and unknown cells both prevent an arc',()=>{
  const p=createWaypointPlanner();
  for(const unknown of [false,true]){
    const grid={width:200,height:200,origin:[-2,-2,0],step:.02,
      free:new Uint8Array(40000).fill(1),unknown:new Uint16Array(40000)};
    // Rear left corner (-.384,.10), rotated clockwise through 24°.
    const index=112*200+84;
    grid.free[index]=0;
    if (unknown) grid.unknown[index]=1;
    p.prepare(grid,true);
    const result=p.plan({pose:[0,0,0],footprint:layout.footprint,directOnly:true,tag:true,
      radius,tracking:true,error:-.065,aim:-1,advance:0,allowApproach:false,obstacles:[]});
    assert.match(result.error,/Turn blocked/);
  }
});
test('an occluded hazard survives a target miss but expires on the ordinary timer',()=>{
  const d=scenario();
  d.tick({hits:[[40,.32]]});d.start();
  assert.deepEqual(d.command(),[0,0]);
  d.route.stop('Waiting for person');
  d.tick();d.start();
  assert.ok(d.request().remembered.length);
  assert.deepEqual(d.command(),[0,0]);
  d.route.stop('Holding distance');
  d.tick({ms:6001});d.start();
  assert.equal(d.request().remembered.length,0);
  assert.ok(d.command()[0]>0);
});
test('live or remembered hits inside the stopping reserve deny the curved grant',()=>{
  const p=createWaypointPlanner();
  p.prepare({width:200,height:200,origin:[-2,-2,0],step:.02,free:new Uint8Array(40000).fill(1)},true);
  for(const source of ['obstacles','remembered']) {
    const plan=p.plan({pose:[0,0,0],footprint:layout.footprint,directOnly:true,tag:true,
      radius,tracking:true,error:.065,aim:1,allowApproach:true,advance:.7,obstacles:[],
      [source]:[[0,radius+.125,0,'LiDAR']]});
    assert.notEqual(plan.followStep?.kind,'track');
  }
});
test('repeated one-command segments cannot reset the stall watchdog',()=>{
  const d=scenario();
  d.intent.aim=0;
  for(let i=0;i<40;i++){
    d.start();
    if(!d.command()) break;
    d.tick();
    d.route.stop('Waiting for person');
    d.tick({ms:250});
  }
  assert.match(d.route.status().reason,/did not advance/);
  d.route.beginFollowSession();
  d.grid([]);d.tick();d.start();
  assert.ok(d.command()[0]>0);
});
test('map jitter, stale odometry or stationary wheel evidence cannot clear a stall',()=>{
  for(const source of ['jitter','stale','stopped','wrong-direction']) {
    const d=scenario();
    d.intent.aim=0;
    d.start();
    for(let i=0;i<35;i++){
      d.tick({pose:[i%2*.026,0,0],odom:[source==='jitter'?0:i*.01,0,0],
        stamp:source==='stale'?10000:undefined,
        rpm:source==='stopped'?[0,0]:source==='wrong-direction'?[-10,-10]:[10,10]});
      if(!d.command()) break;
    }
    assert.match(d.route.status().reason,/did not advance/,source);
  }
});
test('asynchronous wheel and odometry evidence corroborate both motion modes',()=>{
  for(const turning of [false,true]){
    const d=scenario();
    d.intent.aim=turning?1:0;
    if(turning)d.intent.advance=0;
    d.start();
    for(let i=0;i<48;i++){
      const point=n=>turning?[0,0,n*.012]:[n*.006,0,0];
      const k=2*Math.floor(i/2);
      d.tick({pose:point(i),odom:point(k),stamp:10080+k*50,
        rpm:turning?[-5,5]:[10,10],wheel:10100+Math.floor(i/5)});
      const cmd=d.command();
      assert.ok(cmd && cmd.some(Boolean),d.route.status().reason);
    }
  }
});
