'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {createWaypointPlanner,createRouteController} = require('./web/map.js');
const layout=require('./geometry.json');
const radius=Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055;
const start=[0,0,0], goal=[2,0];
function setup(blocks=[],wall=false) {
  const planner=createWaypointPlanner(), width=200, step=.04;
  const grid={width,height:width,step,origin:[-4,-4,0],free:new Uint8Array(width*width).fill(1)};
  for(const [x,y] of blocks) grid.free[Math.floor((y+4)/step)*width+Math.floor((x+4)/step)]=0;
  if(wall) for(let j=0;j<width;j++) grid.free[j*width+125]=0;
  planner.prepare(grid);
  const q={first:0,returnIndex:-1,pose:start,goals:[goal],footprint:layout.footprint,radius,
      obstacles:[],remembered:[],allowPartial:true};
  return {planner,grid,q};
}

test('a blocked later leg cannot veto the current waypoint',()=>{
  const {planner,q}=setup([goal]);
  const p=planner.plan({...q,goals:[[.9,0],goal]});
  assert.deepEqual(p.legs,[[[.9,0]]]);
  assert.equal(p.partial,undefined);
  assert.match(p.pendingReturn,/Waypoint 2 blocked/);
});

test('blocked home gets a reachable clear disk without replacing the original target',()=>{
  const {planner,q}=setup([goal]);
  q.returnIndex=0;
  assert.match(planner.plan({...q,allowPartial:false}).error,/mapped obstacle/);
  const p=planner.plan(q), at=p.legs[0].at(-1);
  assert.ok(p.partial.offset>=radius && p.partial.offset<.64);
  assert.ok(at[0]>1);
  assert.deepEqual(q.goals,[goal]);
  assert.equal(planner.plan({...q,pose:[...at,0],goals:[at]}).partial,undefined);
  assert.ok(planner.plan({...q,obstacles:[[.1,0]]}).error);
  assert.ok(planner.plan({...q,exitRequired:true}).error);
});

test('choose a reachable stop on this side of a wall, even for a free but disconnected endpoint',()=>{
  const {planner,q}=setup([],true);
  const p=planner.plan(q);
  assert.ok(p.partial);
  for(const point of p.legs[0]) assert(point[0]<1-radius);
  assert.ok(p.legs[0].at(-1)[0]>.35);
});

test('the planner cannot use unknown floor or an observed obstruction as a stopping spot',()=>{
  const {planner,grid,q}=setup();
  for(let i=0;i<grid.free.length;i++) if (i%grid.width>=135)grid.free[i]=0;
  grid.unknown=Uint8Array.from(grid.free,x=>1-x);
  planner.prepare(grid);
  const obstacle=[.95,0,0,'Observed'];
  const p=planner.plan({...q,obstacles:[obstacle]});
  assert.ok(p.partial);
  const [x,y]=p.legs[0].at(-1);
  assert.ok(x<1.4-radius);
  assert.ok(Math.hypot(x-obstacle[0],y)>radius);
});

function runtime() {
  let ms=10000, req, id=0;
  const {planner,grid}=setup(Array.from({length:31},(_,i)=>[2,(i-15)*.04+.01]));
  const ctrl=createRouteController({requestPlan:q=>{req=q;},now:()=>ms,wallClock:()=>ms});
  function tick(x,active=false) {
    ms+=250;
    ctrl.update({clock_ms:ms,drive:{online:true,level:0,armed:true,rpm:active?[7,7]:[0,0],rpm_stamp_ms:ms-20},
      ros:{online:true},mapping:{id:1,pose:[x,0,0],odom_pose:[x,0,0],wheel_sample_id:id,odom_stamp_ms:ms-20,
      pose_stamp_ms:ms-20,pose_received_ms:ms-10,wheels_online:true},lidar:{id:++id,stamp:(ms-80)/1000,
      points:Array.from({length:40},(_,i)=>[i-20,4,47])}},layout);
    if (req) {
      assert.equal(req.allowPartial,true);
      ctrl.acceptPlan({...planner.plan(req), generation:req.generation,mapId:req.mapId});
      req=null;
    }
    return ctrl.command();
  }
  ctrl.setGridId(1,grid);
  ctrl.start({goals:[goal],level:0});
  assert.ok(tick(0)[0]>0);
  const end=ctrl.status().legs[0].at(-1)[0];
  for(let i=1;i<=3;i++) tick(end*i/4,true);
  return {ctrl,tick,end,planner,grid};
}
test('a partial stop never counts as arrival and retries the original when it opens',()=>{
  const {ctrl,tick,end,planner,grid}=runtime();
  assert.deepEqual(tick(end),[0,0]);
  assert.match(ctrl.status().reason,/short/);
  assert.equal(ctrl.status().nextGoal,0);
  grid.free.fill(1);
  planner.prepare(grid);
  assert.ok(tick(end)[0]>0);
  assert.deepEqual(ctrl.status().legs[0].at(-1),goal);
  assert.equal(ctrl.status().running,true);
});
test('a persistently blocked target ends explicitly short after stationary replans',()=>{
  const {ctrl,tick,end}=runtime();
  for(let i=0;i<16 && ctrl.status().running;i++) tick(end);
  assert.equal(ctrl.status().running,false);
  assert.equal(ctrl.status().nextGoal,0);
  assert.match(ctrl.status().reason,/blocked · stopped .* short/);
});
