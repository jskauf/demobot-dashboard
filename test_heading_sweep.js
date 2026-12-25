'use strict';

const {test} = require('node:test');
const assert = require('node:assert/strict');
const {createRouteController,createWaypointPlanner} = require('./web/map.js');
const layout = require('./geometry.json');
const goal = [.7969064,.0473755];
const left = [.167339,.406001,0,'LiDAR'];
const base = {pose:[0,0,0],goals:[goal],first:0,returnIndex:-1,footprint:layout.footprint,
  radius:.451807258,obstacles:[left],remembered:[],allowCorrection:true};
function grid(id=1,block,heading=0) {
  const width=160, height=160, step=.02, free=new Uint8Array(width*height).fill(1);
  const c=Math.cos(heading),s=Math.sin(heading);
  const origin=[-1.6*c+1.6*s,-1.6*s-1.6*c,heading];
  if(block)free[Math.floor(80+(block[1]*c-block[0]*s)/step)*width+
    Math.floor(80+(block[0]*c+block[1]*s)/step)]=0;
  return {id,width,height,step,origin,free};
}
function fixture({level=0,live=1,loaded=1,goalPoint=goal}={}) {
  const planner=createWaypointPlanner();
  let clock=10000, req, idx=0;
  const agent=createRouteController({requestPlan:r=>{req=r;},now:()=>clock,wallClock:()=>clock});
  function observe({yaw=0,delta=0,revision=live,hit,estop=false,stamp=0,wheel=0,rpm=[11,12],pose}={}) {
    clock+=delta;
    const points=Array.from({length:32},(_,i)=>[i*2,3]);
    points.push([285.66,.431]);
    if (hit) points.push(hit);
    const p=pose || [0,0,yaw];
    agent.update({clock_ms:clock,ros:{online:true},drive:{online:true,armed:true,rpm,level,estop},
      lidar:{id:++idx,points,stamp:clock/1000},mapping:{id:revision,pose:p,wheels_online:true,
        wheel_stamp_ms:clock-wheel,odom_stamp_ms:clock-stamp,odom_pose:p,
        pose_stamp_ms:clock-stamp,pose_received_ms:clock}},layout);
  }
  function respond() {
    const r=planner.plan(req);
    agent.acceptPlan({...r,mapId:req.mapId,generation:req.generation});
    return r;
  }
  function setMap(id,block) {
    const g=grid(id,block);
    planner.prepare(g);agent.setGridId(id,g);
  }
  observe();setMap(loaded);
  agent.start({level,goals:[goalPoint],loopToStart:false});
  return {observe,setMap,respond,agent};
}
test('3.4 degree correction clears the measured side return without granting a full turn',()=>{
  for (const sign of [-1,1]) {
    const p=createWaypointPlanner();p.prepare(grid());
    const r={...base,goals:[[goal[0],goal[1]*sign]],obstacles:[[left[0],left[1]*sign]]};
    assert.equal(p.checkCorrection(r),true);
    const reply=p.plan(r);
    assert.equal(reply.correction,true);assert.equal(reply.pivotOrigin,null);
    assert.equal(p.plan({...r,exitRequired:true}).correction,undefined);
    assert.equal(p.plan({...r,allowCorrection:false}).legs[0].length,2);
  }
  const f=fixture();assert.equal(f.respond().correction,true);
  assert.deepEqual(f.agent.command(),[0,-.19]);assert.equal(f.agent.status().check,'verified small turn');
  f.observe({delta:50,yaw:.035});
  assert.deepEqual(f.agent.command(),[.3,0]);
});
test('a rear swing, blocked lane, extra radius, or remembered point invalidates the sweep',()=>{
  const p=createWaypointPlanner();p.prepare(grid());
  for (const hazard of [[-.394,-.267],[.50,.21],[.17,-.40,.12],[.81,.32]]) {
    assert.equal(p.checkCorrection({...base,obstacles:[left,hazard]}),false,String(hazard));
    assert.equal(p.checkCorrection({...base,remembered:[hazard]}),false,String(hazard));
  }
  assert.equal(p.checkCorrection({...base,goals:[[.80,.08]]}),false);
  assert.equal(p.checkCorrection({...base,footprint:[...layout.footprint].reverse()}),false);
});
test('sweep blocks uncertain rear corner, cell edges and off-map space even on a rotated map',()=>{
  for (const yaw of [0,.27,-.63]) {
    const p=createWaypointPlanner();p.prepare(grid(1,null,yaw));
    assert.equal(p.checkCorrection(base),true);
    const g=grid(2,[-.394,-.267],yaw);
    g.unknown=new Uint16Array(g.free.length).fill(1);g.detail=2;
    p.prepare(g);assert.equal(p.checkCorrection(base),false);
  }
  const p=createWaypointPlanner();p.prepare(grid());
  assert.equal(p.checkCorrection({...base,pose:[-1.3,0,0]}),false);
});
test('a fresh decision is mandatory for each turn tick and every newly loaded map',()=>{
  for(const extra of [{hit:[0,.27]},{yaw:-.02},{wheel:830},{stamp:320},{revision:2},
    {delta:360},{rpm:[9,-9]}]){
    const f=fixture();f.respond();assert.deepEqual(f.agent.command(),[0,-.19]);
    f.observe({delta:50,...extra});assert.deepEqual(f.agent.command(),[0,0],JSON.stringify(extra));
  }
  const f=fixture();f.respond();f.observe({estop:true}); assert.equal(f.agent.command(),null);
  const g=fixture();g.respond();g.setMap(2,[-.394,-.267]);g.observe({revision:2});
  assert.deepEqual(g.agent.command(),[0,0]);
});
test('old grid cannot commit an unstarted straight exit during a small turn',()=>{
  const f=fixture({loaded:1,live:2});
  assert.equal(f.respond().legs[0].length,2);
  assert.deepEqual(f.agent.command(),[0,0]);
  f.setMap(2);
  assert.equal(f.respond().correction,true);
  assert.deepEqual(f.agent.command(),[0,-.19]);
});
test('larger corrections and faster routes keep the constrained straight exit',()=>{
  for (const cfg of [{level:1},{level:2},{goalPoint:[.74,.065]}]) {
    const f=fixture(cfg);
    assert.equal(f.respond().legs[0].length,2);
    const [v,w]=f.agent.command();assert(v>0);assert.equal(w,0);
  }
});
